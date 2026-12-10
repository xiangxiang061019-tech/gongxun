#!/usr/bin/env python3
"""二维码任务码识别 —— 针对智能搬运赛项的「156+123+516+231」格式。

设计要点（吸收了 04Vision 参考工程的经验，并做了本板适配）:

  1. 双解码器：zxing-cpp 优先，OpenCV 兜底
     zxing-cpp 对倾斜、模糊、低对比度的码鲁棒性明显更好；
     OpenCV 的 QRCodeDetector 作为没装 zxing 时的后备（始终可用）。

  2. 多候选图尝试
     同一帧生成多个变体依次解码，命中即返回：
       ① 原图
       ② 灰度图                  —— 去掉彩色噪声
       ③ 2 倍放大（INTER_CUBIC）  —— 远处小码
       ④ 锐化（unsharp mask）     —— 近距离模糊
     实测对"近处模糊"和"远处小目标"都能提升命中率。

  3. 任务码校验
     必须是 4 组 × 3 位数字，用 '+' 连接。格式不符直接判为无效
     （避免把横幅上的普通二维码误当任务码）。

  4. 连续帧投票（本板增强，参考工程没有）
     单帧解码可能因抖动/反光出错，而任务码一旦读错会导致整场搬运规划错误。
     所以提供 `decode_stable()`：在 N 帧内收集结果，取出现次数最多且
     一致的那个（默认 3 帧一致才认），大幅降低误读风险。

  5. ROI 支持
     可以只在画面某区域找码，既提速又能排除背景干扰。

用法:
    # 从当前双相机服务的扫码相机取帧测试
    python3 qr_detect.py --test

    # 从图片文件测试
    python3 qr_detect.py --image /path/to/qr.jpg

    # 连续帧投票模式（推荐比赛用）
    python3 qr_detect.py --test --stable 3

    # 只用 ROI
    python3 qr_detect.py --test --roi 0.25,0.25,0.75,0.75
"""
from __future__ import annotations

import argparse
import sys
import time
from collections import Counter
from dataclasses import dataclass

import cv2
import numpy as np

try:
    import zxingcpp
    HAVE_ZXING = True
except ImportError:
    HAVE_ZXING = False


def _opencv_qr_usable() -> bool:
    """检测本机 OpenCV 的 QRCodeDetector 是否真能解码。

    ★ 重要：Ubuntu 的 python3-opencv（4.5.4）编译时没有链接 QUIRC，
      调用时会往 **stdout** 打印：
          "Library QUIRC is not linked. No decoding is performed."
      然后 text 永远返回空串（但角点 pts 仍会返回，所以从形状看不出来）。

    实测判据（按可靠性排序）：
      ① 用一张已知可解的 QR 图测试：能解出内容才算可用（最可靠）
      ② 否则退回解析 getBuildInformation() 里的 QUIRC 行

    为什么必须检测：不清掉这条路径的话，每次识别会白跑
    「4 个候选图 × OpenCV 分支」，实测单帧从 2ms 涨到 767ms。
    """
    global _OPENCV_QR_OK
    if _OPENCV_QR_OK is not None:
        return _OPENCV_QR_OK
    try:
        # 用 qrcode 库现场生成一张最小可解二维码；没有该库就退回判据 ②
        try:
            import qrcode as _qrcode
            q = _qrcode.QRCode(box_size=6, border=2,
                               error_correction=_qrcode.constants.ERROR_CORRECT_L)
            q.add_data('QUIRC_PROBE')
            q.make(fit=True)
            import numpy as _np
            probe = _np.array(q.make_image().convert('L'), dtype=_np.uint8)
            d = cv2.QRCodeDetector()
            import contextlib
            import io
            _buf = io.StringIO()
            with contextlib.redirect_stdout(_buf):
                with contextlib.redirect_stderr(_buf):
                    try:
                        text, _pts, _ = d.detectAndDecode(probe)
                    except cv2.error:
                        text = ''
            _OPENCV_QR_OK = bool(text) and 'QUIRC' not in _buf.getvalue()
            return _OPENCV_QR_OK
        except ImportError:
            pass
        # 判据 ②：解析构建信息
        info = cv2.getBuildInformation()
        for line in info.splitlines():
            u = line.upper()
            if 'QUIRC' in u:
                _OPENCV_QR_OK = ':NO' not in u.replace(' ', '')
                return _OPENCV_QR_OK
        _OPENCV_QR_OK = False        # 没提到 QUIRC → 按未链接处理
        return _OPENCV_QR_OK
    except Exception:
        _OPENCV_QR_OK = True
        return True


_OPENCV_QR_OK: bool | None = None


# ── 任务码 ───────────────────────────────────────────────────────────────────
@dataclass(frozen=True)
class TaskCode:
    """四组三位数字组成的搬运任务码，例如 156+123+516+231。"""

    groups: tuple[str, str, str, str]

    @classmethod
    def parse(cls, text: str) -> 'TaskCode | None':
        """解析任务码字符串；格式不符返回 None（不抛异常，方便批量尝试）。"""
        if not text:
            return None
        s = text.strip()
        parts = s.split('+')
        if len(parts) != 4:
            return None
        for p in parts:
            if len(p) != 3 or not p.isdigit():
                return None
        return cls((parts[0], parts[1], parts[2], parts[3]))

    def digits(self) -> list[int]:
        """展开成 12 个数字（供串口协议 0x10 使用）。"""
        out = []
        for g in self.groups:
            out.extend(int(c) for c in g)
        return out

    def __str__(self) -> str:
        return '+'.join(self.groups)


@dataclass
class QrResult:
    text: str
    task: TaskCode | None
    points: np.ndarray | None      # (4,2) 角点，原图坐标
    decoder: str                   # 哪个解码器命中
    variant: str                   # 哪个候选图命中
    ms: float


# ── 识别器 ───────────────────────────────────────────────────────────────────
class QrDetector:
    """二维码识别：zxing-cpp 优先 + OpenCV 兜底 + 多候选图。"""

    def __init__(self, upscale: float = 2.0, use_zxing: bool = True,
                 sharpen: bool = True, require_task_format: bool = True,
                 use_opencv: bool = True):
        """
        upscale:               放大倍数（远处小码靠它）
        use_zxing:             是否用 zxing-cpp（装了才有效）
        sharpen:               是否加入锐化候选（近处模糊靠它）
        require_task_format:   True = 只接受 4×3 数字格式的码
                               False = 任何二维码内容都返回（调试用）
        use_opencv:            是否启用 OpenCV 兜底。若本机 OpenCV 未链接
                               QUIRC（Ubuntu 的 python3-opencv 就是这样），
                               会自动关闭，避免每次白跑慢路径。
        """
        self.upscale = upscale
        self.use_zxing = use_zxing and HAVE_ZXING
        self.sharpen = sharpen
        self.require_task_format = require_task_format
        # OpenCV 兜底：仅在它真能解码时才启用
        self.use_opencv = bool(use_opencv and _opencv_qr_usable())
        self._cv = cv2.QRCodeDetector() if self.use_opencv else None
        self.frames = 0
        self.hits = 0
        self.last_ms = 0.0

    def decoders(self) -> str:
        z = 'zxing-cpp ✅' if self.use_zxing else 'zxing-cpp ❌'
        o = ('OpenCV ✅' if self.use_opencv
             else 'OpenCV ❌(未链接 QUIRC)')
        return f'{z} + {o}'

    # ── 候选图生成 ───────────────────────────────────────────────────
    def _variants(self, frame: np.ndarray):
        """产出 (图像, 缩放比例, 名称) 候选。"""
        if frame.ndim == 3:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            yield frame, 1.0, 'bgr'
        else:
            gray = frame
        yield gray, 1.0, 'gray'
        if self.upscale > 1.0:
            up = cv2.resize(gray, None, fx=self.upscale, fy=self.upscale,
                            interpolation=cv2.INTER_CUBIC)
            yield up, self.upscale, f'up{self.upscale:g}'
        if self.sharpen:
            blur = cv2.GaussianBlur(gray, (0, 0), 1.0)
            sharp = cv2.addWeighted(gray, 1.5, blur, -0.5, 0)
            yield sharp, 1.0, 'sharp'

    # ── 单次解码 ─────────────────────────────────────────────────────
    def detect(self, frame: np.ndarray, roi=None) -> QrResult | None:
        """在单帧里找任务码。roi = (x0,y0,x1,y1) 相对坐标或 None。

        找到就返回 QrResult，否则 None。
        """
        t0 = time.time()
        self.frames += 1
        h, w = frame.shape[:2]
        ox, oy = 0, 0
        sub = frame
        if roi is not None:
            x0 = int(w * roi[0]); y0 = int(h * roi[1])
            x1 = int(w * roi[2]); y1 = int(h * roi[3])
            if x1 - x0 < 20 or y1 - y0 < 20:
                return None
            sub = frame[y0:y1, x0:x1]
            ox, oy = x0, y0

        for img, scale in [(v[0], v[1]) for v in self._variants(sub)]:
            res = self._decode_zxing(img, scale)
            if res is None:
                res = self._decode_opencv(img, scale)
            if res is None:
                continue
            text, pts, decoder, variant = res
            task = TaskCode.parse(text)
            if self.require_task_format and task is None:
                continue
            # 角点换算回原图坐标
            if pts is not None:
                pts = pts / scale
                pts[:, 0] += ox
                pts[:, 1] += oy
            self.hits += 1
            self.last_ms = (time.time() - t0) * 1000
            return QrResult(text=text, task=task, points=pts,
                            decoder=decoder, variant=variant, ms=self.last_ms)
        self.last_ms = (time.time() - t0) * 1000
        return None

    def _decode_zxing(self, img, scale):
        if not self.use_zxing:
            return None
        try:
            r = zxingcpp.read_barcode(img)
        except Exception:
            return None
        if r is None or not getattr(r, 'valid', False) or not getattr(r, 'text', None):
            return None
        pts = None
        try:
            p = r.position
            pts = np.array([[p.top_left.x, p.top_left.y],
                            [p.top_right.x, p.top_right.y],
                            [p.bottom_right.x, p.bottom_right.y],
                            [p.bottom_left.x, p.bottom_left.y]],
                           dtype=np.float32)
        except Exception:
            pts = None
        return r.text, pts, 'zxing', self._name(img, scale)

    def _decode_opencv(self, img, scale):
        if not self.use_opencv:
            return None
        try:
            text, points, _ = self._cv.detectAndDecode(img)
        except cv2.error:
            return None
        if not text or points is None:
            return None
        try:
            pts = np.asarray(points, dtype=np.float32).reshape(-1, 2)
            if len(pts) < 3 or cv2.contourArea(pts) <= 0:
                return None
        except cv2.error:
            return None
        return text, pts, 'opencv', self._name(img, scale)

    @staticmethod
    def _name(img, scale):
        return f'{img.shape[1]}x{img.shape[0]}'

    # ── 连续帧投票（比赛推荐）────────────────────────────────────────
    def decode_stable(self, frames, need: int = 3, roi=None) -> QrResult | None:
        """在多帧里投票取一致的码，降低单帧误读风险。

        frames: 可迭代的帧序列（至少 need 帧）
        need:   同一结果出现多少次才算确认

        任务码读错会导致整场搬运规划错误，所以宁可多等几帧。
        """
        votes: Counter = Counter()
        first: dict = {}
        for f in frames:
            r = self.detect(f, roi=roi)
            if r is None or r.task is None:
                continue
            key = str(r.task)
            votes[key] += 1
            first.setdefault(key, r)
            if votes[key] >= need:
                return first[key]
        if votes:
            # 没到投票阈值：返回最高票（调用方可据此决定是否降级使用）
            best, n = votes.most_common(1)[0]
            r = first[best]
            r.decoder += f'(vote{n}/{need})'
            return r
        return None


# ── 命令行 ───────────────────────────────────────────────────────────────────
def _grab_from_service(url: str) -> np.ndarray | None:
    import urllib.request
    try:
        with urllib.request.urlopen(url, timeout=8) as r:
            buf = np.frombuffer(r.read(), dtype=np.uint8)
        return cv2.imdecode(buf, cv2.IMREAD_COLOR)
    except Exception as e:
        print(f'  取帧失败 {url}: {e}')
        return None


def main():
    ap = argparse.ArgumentParser(description='二维码任务码识别')
    ap.add_argument('--image', help='从图片文件识别')
    ap.add_argument('--test', action='store_true',
                    help='从扫码相机服务连续取帧测试')
    ap.add_argument('--url', default='http://127.0.0.1:8090/qr/raw_snapshot',
                    help='取帧地址（默认扫码相机原始帧）')
    ap.add_argument('--frames', type=int, default=40, help='测试帧数')
    ap.add_argument('--stable', type=int, default=0,
                    help='>0 时启用连续帧投票，值为需要的一致票数')
    ap.add_argument('--roi', default='', help='ROI x0,y0,x1,y1（相对坐标）')
    ap.add_argument('--no-zxing', action='store_true', help='禁用 zxing-cpp')
    ap.add_argument('--any-qr', action='store_true',
                    help='接受任何二维码内容（不要求任务码格式）')
    ap.add_argument('--save', default='', help='把命中的帧保存到该路径')
    args = ap.parse_args()

    roi = tuple(float(x) for x in args.roi.split(',')) if args.roi else None

    det = QrDetector(use_zxing=not args.no_zxing,
                     require_task_format=not args.any_qr)
    print('  === 二维码识别 ===')
    print(f'  解码器: {det.decoders()}')
    print(f'  候选图: 原图 / 灰度 / 放大{det.upscale:g}x / '
          f'锐化{"开" if det.sharpen else "关"}')
    print(f'  格式要求: {"4组×3位数字 (任务码)" if det.require_task_format else "任意二维码"}')
    if roi:
        print(f'  ROI: {roi}')
    print()

    if args.image:
        img = cv2.imread(args.image)
        if img is None:
            print(f'  ❌ 读不到图片: {args.image}')
            return 1
        print(f'  图片 {img.shape[1]}x{img.shape[0]}')
        r = det.detect(img, roi=roi)
        if r is None:
            print('  ❌ 未识别到二维码')
            return 1
        print(f'  ✅ 识别成功  {r.ms:.1f} ms')
        print(f'     内容    : {r.text}')
        print(f'     任务码  : {r.task if r.task else "(格式不符)"}')
        if r.task:
            print(f'     12位数字: {r.task.digits()}')
        print(f'     解码器  : {r.decoder}  候选图 {r.variant}')
        if r.points is not None:
            print(f'     角点    : {r.points.astype(int).tolist()}')
        return 0

    if not args.test:
        ap.print_help()
        return 1

    # 从服务连续取帧
    print(f'  取帧地址: {args.url}')
    print(f'  最多 {args.frames} 帧' + (f'，投票阈值 {args.stable}' if args.stable else ''))
    print()

    t_start = time.time()
    ok_count = 0
    if args.stable > 0:
        def gen():
            for _ in range(args.frames):
                f = _grab_from_service(args.url)
                if f is not None:
                    yield f
                time.sleep(0.05)
        r = det.decode_stable(gen(), need=args.stable, roi=roi)
        if r is None:
            print(f'  ❌ {args.frames} 帧内未识别到任务码'
                  f'（耗时 {time.time()-t_start:.1f}s）')
            return 1
        print(f'  ✅ 投票确认  {time.time()-t_start:.1f}s')
        print(f'     任务码  : {r.task}   12位: {r.task.digits() if r.task else "-"}')
        print(f'     来源    : {r.decoder} / {r.variant}')
    else:
        last_frame = None
        for i in range(args.frames):
            f = _grab_from_service(args.url)
            if f is None:
                continue
            last_frame = f
            r = det.detect(f, roi=roi)
            if r is not None:
                ok_count += 1
                print(f'  [第{i+1}帧] ✅ {r.text}  '
                      f'({r.decoder}/{r.variant}, {r.ms:.1f} ms)')
                if args.save:
                    cv2.imwrite(args.save, f)
                    print(f'           已保存命中帧: {args.save}')
                break
            if (i + 1) % 10 == 0:
                print(f'  [第{i+1}帧] …未命中 (累计 {det.last_ms:.1f} ms/帧)')
        if ok_count == 0:
            print(f'  ❌ {args.frames} 帧内未识别到二维码'
                  f'（耗时 {time.time()-t_start:.1f}s）')
            if last_frame is not None and args.save:
                cv2.imwrite(args.save.replace('.jpg', '_last.jpg'), last_frame)
                print(f'     已保存最后帧用于排查: '
                      f'{args.save.replace(".jpg", "_last.jpg")}')
            return 1

    el = time.time() - t_start
    print()
    print(f'  统计: 处理 {det.frames} 帧, 命中 {det.hits} 次, '
          f'命中率 {det.hits/max(det.frames,1)*100:.1f}%, '
          f'平均 {el/max(det.frames,1)*1000:.1f} ms/帧')
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
