# -*- coding: utf-8 -*-
"""无窗口 smoke 测试：Tk withdraw 后逐页 mount / on_theme / teardown，并验证
后台线程→UI 投递、定时器/订阅不泄漏、断线重连状态机、串口租约、关窗时序。

用法（在 上位机/ 目录下，Windows 需要有桌面会话；不会打开真实窗口）：
    python tools/smoke_ui.py
    python tools/smoke_ui.py --verbose

退出码 0 = 全部通过；1 = 有失败项。
"""
import argparse
import os
import sys
import threading
import time
import tkinter as tk
import traceback

HERE = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.normpath(os.path.join(HERE, '..', 'src'))
for _p in (SRC, os.path.join(SRC, 'vendor')):
    if os.path.isdir(_p) and _p not in sys.path:
        sys.path.insert(0, _p)

IMPORT_ERROR = None
try:
    import ui_theme as T
    from core import registry, serial_lease
    from core.page import in_main_thread
    from shell import Shell
except Exception:            # pragma: no cover - 环境缺 tkinter 时给出可读原因
    IMPORT_ERROR = traceback.format_exc()

PASS, FAIL = [], []


def check(name, fn):
    try:
        fn()
    except Exception:
        FAIL.append(name)
        print('FAIL %s' % name)
        traceback.print_exc()
    else:
        PASS.append(name)
        print('ok   %s' % name)


class Pump:
    def __init__(self, root):
        self.root = root
        self.dead = False

    def __call__(self, seconds=0.15):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self.dead:
                return
            try:
                if not self.root.winfo_exists():
                    self.dead = True
                    return
                self.root.update()
            except tk.TclError:
                self.dead = True
                return
            time.sleep(0.005)

    def until(self, pred, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if pred():
                return True
            self(0.02)
        return bool(pred())


def main(argv=None):
    ap = argparse.ArgumentParser(description='无窗口 smoke 测试')
    ap.add_argument('--verbose', action='store_true')
    args = ap.parse_args(argv)
    if IMPORT_ERROR:
        print('导入失败，没法跑 smoke：\n%s' % IMPORT_ERROR)
        return 2

    T.dpi_aware()
    root = tk.Tk()
    root.withdraw()
    T.set_palette('dark')
    T.apply_theme(root)
    shell = Shell(root, force_mock=True, auto_connect=False)
    pump = Pump(root)
    pump(0.3)

    # ── 1) 所有一级页面挂载成功 ────────────────────────────────────────────
    def _pages_mounted():
        metas = registry.main_pages()
        assert metas, '注册表没有一级页面'
        missing = [m.key for m in metas if m.key not in shell.pages]
        assert not missing, '页面没挂上：%r' % (missing,)
    check('main pages mounted', _pages_mounted)

    # ── 2) 主题重建两次：定时器/订阅不泄漏 ─────────────────────────────────
    def _theme_no_leak():
        pages = list(shell.pages.values())
        before = {id(p): len(p._timers) for p in pages}
        subs_before = shell.events.subscribers('log')
        for _round in range(2):
            for page in pages:
                page.on_theme()
                pump(0.05)
        after = {id(p): len(p._timers) for p in pages}
        subs_after = shell.events.subscribers('log')
        assert subs_after == subs_before, (
            'EventBus log 订阅泄漏：%d → %d' % (subs_before, subs_after))
        for page in pages:
            if page.key in ('log', 'qr', 'overview', 'arm'):
                assert after[id(page)] <= max(before[id(page)], 2), (
                    '页面 %s 定时器泄漏：%d → %d'
                    % (page.key, before[id(page)], after[id(page)]))
    check('theme rebuild: no timer/subscription leak', _theme_no_leak)

    # ── 3) teardown → mount 往返：清理干净且能重新挂载 ─────────────────────
    def _teardown_mount():
        for page in list(shell.pages.values()):
            frame = page.frame
            page.teardown()
            pump(0.05)
            assert len(page._timers) == 0, '页面 %s teardown 后还有定时器' % page.key
            page.mount(frame, shell.ctx)
            pump(0.05)
    check('teardown -> mount round-trip', _teardown_mount)

    # ── 4) 懒加载机械臂页（group=device），验证主题重建保留状态 ────────────
    dev = shell.pages.get('devices')
    arm = None

    def _mount_arm():
        nonlocal arm
        assert dev is not None, '没有 devices 页面'
        dev._select('dev.arm')
        pump(0.2)
        arm = dev._built.get('dev.arm')
        assert arm is not None, '机械臂页没挂上'
        assert arm.log_txt is not None
    check('device subpage dev.arm mount', _mount_arm)

    def _arm_theme_keep():
        assert arm is not None
        arm.axis_var.set(1)
        arm.target_var.set('12.34')
        arm._append_log('theme-keep-marker')
        pump(0.05)
        arm.on_theme()
        pump(0.2)
        assert int(arm.axis_var.get()) == 1, '主题重建后轴选择丢了'
        assert arm.target_var.get() == '12.34', '主题重建后输入框内容丢了'
        assert 'theme-keep-marker' in arm.log_txt.get('1.0', 'end'), \
            '主题重建后日志内容丢了'
        assert len(arm._timers) == 1, '机械臂页定时器数量异常：%d' % len(arm._timers)
    check('arm page theme keeps state', _arm_theme_keep)

    # ── 5) 后台线程写日志：只投递，不直接碰 Tk（P0-1）──────────────────────
    def _bg_log_threadsafe():
        assert arm is not None
        result = {}

        def worker():
            result['inside_main'] = in_main_thread()
            arm._append_log('SMOKE-BG-LOG')
            # 直接调用 UI 必须在后台线程被投递/拒绝，而不是在这里执行
            arm._ui(arm._append_log, 'SMOKE-BG-UI')

        th = threading.Thread(target=worker, name='smoke-bg')
        th.start()
        th.join(2.0)
        assert result.get('inside_main') is False, '测试线程不是后台线程'
        pump(0.3)
        text = arm.log_txt.get('1.0', 'end')
        assert 'SMOKE-BG-LOG' in text, '后台线程日志没有投递到主线程'
        assert 'SMOKE-BG-UI' in text, '后台 _ui 回调没有投递到主线程'
    check('background thread log via call_soon', _bg_log_threadsafe)

    # ── 6) 断线 → 退避重连状态机（不打开真实串口，用假 worker）────────────
    def _reconnect_state_machine():
        assert arm is not None

        class FakeWorker:
            def __init__(self):
                self.port = 'COM_SMOKE'
                self.frames = 0
                self.bad = 0
                self.last_rx = 0.0
                self.rate_hz = 0.0
                self.stopped = False

            def stop(self):
                self.stopped = True

            def alive(self):
                return not self.stopped

            def next_seq(self):
                return 0

            def send(self, data):
                return True

        backoffs = []
        saved_worker = arm._worker
        saved_open = arm._open_worker
        arm._worker = FakeWorker()
        arm._port = 'COM_SMOKE'
        arm._want_conn = True
        arm._reconnect_tries = 0
        try:
            arm._handle_worker_closed('smoke-unplug')
            assert arm._reconnect_after is not None, '断线后没有排重连定时器'
            assert '已断线' in arm.lbl_link.cget('text'), arm.lbl_link.cget('text')
            arm._cancel_reconnect()
            for tries in (1, 2, 3, 4, 9):
                arm._reconnect_tries = tries
                backoffs.append(arm._backoff_ms())
            assert backoffs == [1000, 2000, 4000, 8000, 8000], backoffs
            # 模拟一次成功重连：_open_worker 换成假工厂
            arm._open_worker = lambda port, baud=None: (FakeWorker(), '')
            serial_lease.reset()
            arm._reconnect_tries = 1
            arm._want_conn = True
            arm._try_reconnect()
            assert arm._worker is not None and arm._worker.alive(), '模拟重连没成功'
            assert arm._reconnect_tries == 0, '重连成功后失败计数没清零'
            assert '已重连' in arm.lbl_link.cget('text'), arm.lbl_link.cget('text')
        finally:
            arm._open_worker = saved_open
            arm._cancel_reconnect()
            arm._want_conn = False
            w, arm._worker = arm._worker, saved_worker
            if w is not None:
                w.stop()
            serial_lease.release_by_owner(arm)
            arm._port = ''
            arm.lbl_link.configure(text='未连接')
    check('serial disconnect -> backoff reconnect', _reconnect_state_machine)

    # ── 7) 串口租约互斥（P1-2）────────────────────────────────────────────
    def _serial_lease():
        serial_lease.reset()
        owner_a, owner_b = object(), object()
        ok, why = serial_lease.acquire('COM7', owner_a, 'A页')
        assert ok and why == ''
        ok2, occupant = serial_lease.acquire('com7 ', owner_b, 'B页')
        assert not ok2 and occupant == 'A页', (ok2, occupant)
        ok3, _ = serial_lease.acquire('COM7', owner_a, 'A页')
        assert ok3, '同一 owner 重复申请应幂等成功'
        serial_lease.release('COM7', owner_b)
        assert not serial_lease.is_free('COM7', owner_b), 'B 不能释放别人的租约'
        serial_lease.release('COM7', owner_a)
        assert serial_lease.is_free('COM7'), '释放后应可用'
        serial_lease.reset()
    check('serial lease mutual exclusion', _serial_lease)

    # ── 8) mock 连接 + 状态轮询 + 主题切换（带连接）──────────────────────
    def _mock_connect():
        shell.host_var.set('127.0.0.1')
        shell.mock_var.set(True)
        shell.connect()
        ok = pump.until(lambda: shell.link.connected, 6.0)
        assert ok, 'mock 连接超时'
        # 连接回调也是投递回主线程执行的：等它跑完再检查 cfg
        ok = pump.until(lambda: shell.ctx.cfg is shell.cfg
                        and shell.cfg.get('host') == '127.0.0.1', 3.0)
        assert shell.ctx.cfg is shell.cfg, 'Ctx.cfg 不是同一份 dict（P1-3）'
        assert shell.cfg['host'] == '127.0.0.1', shell.cfg.get('host')
        ok = pump.until(lambda: bool(shell.ctx.state), 4.0)
        assert ok, '状态轮询没拿到数据'
        for key in ('connection', 'params', 'calibration', 'detection', 'workflow'):
            assert key in shell.ctx.state.get('data', {}), 'state 缺 %s' % key
    check('mock connect + cfg sync + state poll', _mock_connect)

    def _theme_with_connection():
        shell.set_theme('light')
        pump(0.6)
        shell.set_theme('dark')
        pump(0.6)
        assert registry.main_pages()
    check('theme switch while connected', _theme_with_connection)

    # ── 9) 其余设备子页逐个 mount / teardown（旧页面适配层）───────────────
    def _device_subpages():
        metas = registry.device_pages()
        assert metas, '没有设备子页'
        for meta in metas:
            dev._select(meta.key)
            pump(0.15)
            page_obj = dev._built.get(meta.key)
            assert page_obj is not None, '设备子页 %s 挂载失败' % meta.key
            page_obj.on_theme()
            pump(0.05)
        for meta in metas:
            page_obj = dev._built.get(meta.key)
            if page_obj is not None:
                page_obj.teardown()
                pump(0.05)
        assert set(dev._built) >= {m.key for m in metas}, (
            '设备子页 teardown 后登记异常：%r' % (sorted(dev._built),))
        assert all(m.key in dev._page_frames for m in metas)
    check('device subpages mount/theme/teardown', _device_subpages)

    # ── 10) 关窗：closing → 后台 disconnect → 3s 内 destroy（P0-6）────────
    def _shutdown():
        # 关窗前确认旧页面（legacy App）的 after 轮询已全部取消，不该留 tick/poll
        stale = []
        try:
            for aid in root.tk.call('after', 'info'):
                try:
                    script = str(root.tk.call('after', 'info', aid))
                except Exception:
                    continue
                if script.endswith('tick') or script.endswith('poll'):
                    stale.append(script)
        except Exception:
            pass
        assert not stale, '关窗前仍有旧页面 after 轮询没取消：%r' % (stale,)
        t0 = time.monotonic()
        shell.shutdown()
        ok = pump.until(lambda: shell._destroyed, 6.0)
        elapsed = time.monotonic() - t0
        assert ok, '关窗没有完成 destroy'
        assert elapsed < 4.0, '关窗耗时 %.2fs（应 < 4s）' % elapsed
        assert shell.link.closing.is_set(), 'link.closing 没有置位'
    check('shutdown cancels in-flight + fast destroy', _shutdown)

    # 11) link 断线降级 + cancel_all 单元检查（P1-5 / P0-6，不碰网络）
    def _link_health_units():
        from core.link import BoardLink
        link = BoardLink(force_mock=True, on_event=lambda *a: None)
        link.mock_mode = False
        link.connected = True
        link._rebuild_tunnel_once = lambda: False     # 不真的起 ssh
        link._note_request_failure()
        link._note_request_failure()
        assert link.fail_count == 2 and not link.degraded, (
            link.fail_count, link.degraded)
        link._note_request_failure()
        assert link.degraded and link.fail_count == 3, (link.fail_count, link.degraded)
        th1 = link._rebuild_thread
        assert th1 is not None and th1.is_alive(), '连续 3 次失败后应启动后台重建线程'
        link._note_request_failure()          # 再失败不应重复起线程
        assert link._rebuild_thread is th1, '重建线程被重复创建'
        link._note_request_success()
        assert not link.degraded and link.fail_count == 0
        th1.join(2.0)                         # _note_request_success 会置 stop 让线程退出
        # cancel_all：关窗取消在飞任务，之后 submit 直接返回 None
        fut = link.submit(lambda: 1)
        assert fut is not None
        link.cancel_all()
        assert link.closing.is_set()
        assert link.submit(lambda: 1) is None
        link.shutdown()
    check('link degraded detection + cancel_all', _link_health_units)

    print('\n%d passed, %d failed' % (len(PASS), len(FAIL)))
    if FAIL:
        print('失败项：%r' % (FAIL,))
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
