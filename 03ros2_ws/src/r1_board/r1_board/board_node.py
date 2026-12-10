#!/usr/bin/env python3
"""r1_board —— HDMI 任务码看板节点（ROS 2 移植版）。

★ 设计原则：**渲染逻辑一行不改，只换数据来源**
    屏幕上的排版、逐位着色、12mm 合规、锁存语义，全部来自已经过
    18 状态穷举验收的 `src/qr_board_v4.py`。重写它们等于把已验证的
    东西重新引入风险 —— 而命题对「字体高度不小于 12mm」是硬性判分项，
    一次回归就可能丢分。所以这里用「模块加载 + 替换数据源」的方式：
      · `qr_board_v4.py` 提供 Seg/Row/plan/build_rows/code_row_segs/
        screen_geometry/mm_per_px/load_stat/load_latch/save_latch 与 Board；
      · 把它的 `QrScanWorker`（会去抢 /dev/video11 的后台线程）替换成
        本文件的 `RosQrWorker`（纯订阅 `r1_interfaces/TaskCode`）。
    这样 Board 的 poll_result() 逻辑完全不变，只是 snapshot() 的内容
    从「HTTP/相机」变成了「topic」。

★ 为什么这在 ROS 2 下是净收益
    改造前看板必须自己拿扫码相机，于是和推流服务争抢 `/dev/video11`
    （独占设备），靠「推流在跑就让出相机、改读 HTTP」的双模切换来绕。
    现在相机由 camera_node 独占、识别由 qr_node 负责，看板纯消费 ——
    争抢问题从架构上消失，QrScanWorker 那一整套让位/重试逻辑可以退休。

★ 线程模型
    GTK 的 main loop 必须在主线程；rclpy 的 executor 放到后台线程。
    两者只通过 `RosQrWorker` 里的一把锁交换数据，不交叉调用。
"""
from __future__ import annotations

import argparse
import os
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.signals import SignalHandlerOptions

from r1_interfaces.msg import TaskCode, TaskProgress

# 板端既有渲染实现，按文件路径加载（不依赖 PYTHONPATH）
_BOARD_SRC = os.environ.get('R1_BOARD_SRC',
                            '/home/youyeetoo/src/qr_board_v4.py')


def _load_legacy_board(path: str = _BOARD_SRC):
    """按文件路径加载 qr_board_v4.py，返回模块对象。"""
    import importlib.util
    name = 'r1_legacy_board'
    if name in sys.modules:
        return sys.modules[name]
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise ImportError(f'无法加载看板渲染模块: {path}')
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    return mod


class RosQrWorker:
    """替换 qr_board_v4.QrScanWorker 的纯订阅版本。

    只实现 Board 需要的三个方法：start() / stop() / snapshot()。
    snapshot() 返回的 dict 形状必须与旧 worker 逐字段一致 ——
    Board.poll_result() 与 build_rows() 直接消费它，形状错了屏幕就错。
    """

    def __init__(self, args):
        self.args = args
        self._lk = threading.Lock()
        self._data = {}
        self._status = '等待二维码节点'
        self._mode = 'ros'
        self._dev = 'topic'
        self._err = ''
        self._started = False

    def start(self):
        self._started = True

    def stop(self):
        self._started = False

    def snapshot(self):
        with self._lk:
            return {'mode': self._mode, 'dev': self._dev, 'err': self._err,
                    'status': self._status, 'data': dict(self._data)}

    # ── 由 ROS 回调线程调用 ─────────────────────────────────────────
    def update_from_task(self, msg: TaskCode):
        data = {
            'task': msg.text,
            'confirmed': bool(msg.confirmed),
            'latched': bool(msg.latched),
            'scans': int(msg.scans),
            'hits': int(msg.hits),
            'ms': float(msg.decode_ms),
            'decoder': msg.decoder or '',
            'enabled': True,
            'error': '',
            'source': 'ros',
            'age_s': float(msg.age_s) if msg.age_s >= 0 else None,
        }
        with self._lk:
            self._data = data
            self._err = ''
            if msg.text:
                self._status = (f"ros 任务码 {msg.text}"
                                f"{'（锁存）' if msg.latched else ''}")
            else:
                self._status = (f'ros 无码 scans={msg.scans} '
                                f'hits={msg.hits}')


class BoardNode(Node):
    def __init__(self, worker: RosQrWorker, stat_file: str):
        super().__init__('r1_board')
        self.declare_parameter('task_topic', '/r1/task_code')
        self.declare_parameter('progress_topic', '/r1/task_progress')
        self.declare_parameter('stat_file', stat_file)

        p = self.get_parameter
        self.worker = worker
        self.stat_file = str(p('stat_file').value)

        self.create_subscription(TaskCode, str(p('task_topic').value),
                                 self._on_task, 10)
        # 完成情况（抓取/放置正确次数）由控制端写入；本节点落盘，
        # 让看板沿用既有的 stat 文件读取路径（`--set-stat` 也仍然有效）。
        self.create_subscription(TaskProgress, str(p('progress_topic').value),
                                 self._on_progress, 10)

        self.get_logger().info(
            f'看板数据源：订阅 {p("task_topic").value} / '
            f'{p("progress_topic").value}，完成情况落盘 {self.stat_file}')

    def _on_task(self, msg: TaskCode):
        self.worker.update_from_task(msg)

    def _on_progress(self, msg: TaskProgress):
        # 只在有变化时写盘，避免每秒重写文件
        import json
        d = {'grab_ok': int(msg.grab_ok), 'place_ok': int(msg.place_ok)}
        if msg.grab_total:
            d['grab_total'] = int(msg.grab_total)
        if msg.place_total:
            d['place_total'] = int(msg.place_total)
        try:
            with open(self.stat_file, 'r', encoding='utf-8') as fh:
                if json.load(fh) == d:
                    return
        except (OSError, ValueError):
            pass
        try:
            tmp = self.stat_file + '.tmp'
            with open(tmp, 'w', encoding='utf-8') as fh:
                json.dump(d, fh)
            os.replace(tmp, self.stat_file)
        except OSError as e:
            self.get_logger().warn(f'完成情况落盘失败 {self.stat_file}: {e}')


def _build_args(argv=None):
    """只预解析两个本文件要用的参数。

    完整参数解析交给 `qr_board_v4.main()` —— 它自带 argparse，参数形状
    与旧版逐字一致。这里再写一套必然会漂移（旧版加参数而这里忘了加，
    就会 AttributeError）。两者默认值相同，因此预解析与正式解析一致。
    """
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument('--stat-file', default='/dev/shm/r1_task_stat.json')
    ap.add_argument('--target', default='hdmi')
    ns, _rest = ap.parse_known_args(argv)
    return ns


def _is_oneshot(argv) -> bool:
    """这些模式不需要 ROS、不需要 GTK 窗口，直接交给旧版 main()。"""
    keys = ('--report', '--geometry-only', '--selftest', '--set-stat')
    return any(a == k or a.startswith(k + '=') for a in (argv or [])
               for k in keys)


def _call_legacy_main(qb, argv):
    """调用旧版 main()。

    旧版签名是 `def main():` —— 自己从 sys.argv 解析，不接受参数。
    所以这里临时替换 sys.argv[1:]，调完恢复。直接改 argparse 那套
    等于把已验证的参数解析逻辑复制一遍，容易漂移。
    """
    saved = sys.argv
    sys.argv = [saved[0]] + list(argv)
    try:
        return qb.main()
    finally:
        sys.argv = saved


def _install_quit_handlers(qb):
    """让 SIGTERM / SIGINT 能真正退出 GTK 主循环。

    ★ 为什么必须自己装：`rclpy.init()` 默认接管 SIGTERM/SIGINT，其处理
      只调用 `rclpy.shutdown()`。但本进程的阻塞点是 C 里的 `Gtk.main()`，
      它不会因为 rclpy 关掉就返回 → 进程收到 SIGTERM 后依然活着（实测
      `systemctl stop` / `kill` 都杀不掉，只能 SIGKILL）。
      所以改用 `SignalHandlerOptions.NO` 关掉 rclpy 的接管，自己装一个
      把 `Gtk.main_quit()` 投递到 GLib 主循环的处理器。
      Python 信号处理器只在字节码边界执行，而 GTK 循环里定期有 Python
      定时器回调（Board 的轮询），因此能及时被投递。
    """
    import signal

    from gi.repository import GLib

    def _quit(_signum, _frame):
        GLib.idle_add(qb.Gtk.main_quit)

    for sig in (signal.SIGTERM, signal.SIGINT):
        try:
            signal.signal(sig, _quit)
        except (ValueError, OSError):
            pass


def main(argv=None):
    argv = list(sys.argv[1:] if argv is None else argv)
    qb = _load_legacy_board()

    if _is_oneshot(argv):
        return _call_legacy_main(qb, argv)

    pre = _build_args(argv)

    # ★ 关键：在旧版 main() 构造 Board 之前，把模块里的 QrScanWorker
    #   换成纯订阅版。Board.__init__ 会 `QrScanWorker(args)` 并 start()，
    #   于是它拿到的是我们的 worker —— Board 其余逻辑一行不改。
    worker = RosQrWorker(None)
    qb.QrScanWorker = lambda _args: worker

    # ★ 不要 rclpy 接管信号（原因见 _install_quit_handlers 的说明）
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    _install_quit_handlers(qb)
    node = BoardNode(worker, pre.stat_file)
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True,
                                   name='ros-spin')
    spin_thread.start()

    try:
        rc = _call_legacy_main(qb, argv)
    except KeyboardInterrupt:
        rc = 0
    finally:
        # ★ 退出顺序必须严格：先让 spin() 返回并 join，再销毁节点。
        #   否则 destroy_node()/rclpy.shutdown() 会在后台线程仍处于
        #   executor.spin() 内部时执行，rclpy 的 C++ 层会
        #   `terminate called without an active exception` → SIGABRT
        #   （systemd 会把它记成异常退出，且可能产生 core dump）。
        try:
            worker.stop()
        except Exception:
            pass
        try:
            executor.shutdown()          # 让 spin() 从内部返回
        except Exception:
            pass
        try:
            spin_thread.join(timeout=3.0)
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
    return rc


if __name__ == '__main__':
    sys.exit(main() or 0)
