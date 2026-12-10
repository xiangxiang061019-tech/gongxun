# -*- coding: utf-8 -*-
"""统一工业调试上位机 · V3 入口。

只做三件事：把 src/（和 vendor/）放进 sys.path、创建 Tk 根窗口、把主窗口交给
shell.Shell 跑起来。页面全部在 src/pages/ 里由 @page 注册，改功能不用动这里。
"""
import argparse
import os
import sys
import tkinter as tk

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
if BASE_DIR not in sys.path:
    sys.path.insert(0, BASE_DIR)
VENDOR_DIR = os.path.join(BASE_DIR, 'vendor')
if os.path.isdir(VENDOR_DIR) and VENDOR_DIR not in sys.path:
    sys.path.insert(0, VENDOR_DIR)

import ui_theme as T  # noqa: E402


def _parse_args(argv=None):
    ap = argparse.ArgumentParser(description='统一工业调试上位机 V3')
    ap.add_argument('--mock', action='store_true', help='用模拟板端启动（不连真板）')
    ap.add_argument('--host', default='', help='板子 IP（默认取上次设置）')
    ap.add_argument('--serial-port', default='',
                    help='底盘串口，例如 /dev/ttyS7；也可用 UPPER_SERIAL_PORT')
    ap.add_argument('--serial-baud', default='',
                    help='底盘串口波特率，默认 460800')
    ap.add_argument('--no-auto-connect', action='store_true', help='启动时不自动连接')
    ap.add_argument('--selftest', action='store_true', help='只跑离线自检，不开窗口')
    return ap.parse_args(argv)


def run_selftest():
    """离线自检：模块能导入、页面注册齐全、mock 板端能握手/取状态/调动作。"""
    from core import registry
    from core.link import BoardLink
    import core.link as link_mod

    metas = registry.discover()
    keys = [m.key for m in metas]
    assert 'overview' in keys, '缺总览页（pages/overview.py）'
    assert 'vision' in keys, '缺视觉页（pages/vision.py）'
    assert 'qr' in keys, '缺二维码页（pages/qr.py）'
    assert 'devices' in keys, '缺设备页（pages/devices.py）'
    assert 'log' in keys, '缺日志页（pages/log.py）'
    device_keys = [m.key for m in registry.device_pages()]
    assert device_keys, '设备页里没有任何子页（pages/devices.py 的 @page group=device）'
    assert len([m for m in metas if m.group == 'main']) >= 4, '一级 tab 不足 4 个'

    # 串口依赖：设备页里的底盘 / OPS9 两个旧页面必须能拿到 pyserial。
    # 它们是运行期按文件路径加载的，vendor 不在 sys.path 时只会在点“连接”那
    # 一刻才弹「缺少 pyserial」，所以放到自检里提前暴露。
    import traceback
    try:
        import serial
        import serial.tools.list_ports
        # 界面上的端口下拉框就是靠这一次枚举；顺带验证 Windows 侧的
        # list_ports_windows（依赖 ctypes.wintypes）确实可用。
        _ports = serial.tools.list_ports.comports()
        assert isinstance(_ports, list)
    except Exception:
        print('[selftest] pyserial import failed', file=sys.stderr)
        traceback.print_exc()
        _mp = getattr(sys, '_MEIPASS', '')
        _v = os.path.join(_mp, 'vendor') if _mp else ''
        print('[selftest] _MEIPASS=%r vendor_exists=%s'
              % (_mp, os.path.isdir(_v) if _v else 'n/a'), file=sys.stderr)
        if _v and os.path.isdir(_v):
            print('[selftest] vendor list=%r' % sorted(os.listdir(_v))[:12],
                  file=sys.stderr)
        print('[selftest] sys.path=%r' % sys.path, file=sys.stderr)
        raise
    import legacy
    for _name in ('rk_upper_gui', 'ops9_pc_page'):
        _mod = legacy.load_legacy(_name)
        assert getattr(_mod, 'serial', None) is not None, (
            '缺少 pyserial：%s 导入 serial 失败（vendor 不在 sys.path）' % _name)

    from navigation.navigation_window import ReferenceNavigationWindow
    from navigation.navigation_transfer import SharedReferenceTransport
    from reference_planner.gui import PathPlannerApp
    assert issubclass(ReferenceNavigationWindow, PathPlannerApp)
    assert callable(SharedReferenceTransport.send_route_start)

    link = BoardLink(force_mock=True)
    link.connect()
    assert link.proto == link_mod.PROTOCOL, 'mock 协议号不对'
    state = link.refresh_state()
    data = state.get('data') or {}
    for name in ('connection', 'params', 'calibration', 'detection', 'workflow'):
        assert name in data, 'state.data 缺 %s' % name
    assert data['detection']['kept'] == 6, 'mock 识别结果应为 6'
    assert len(data['params']) >= 10, 'mock 参数太少'
    assert data['workflow']['steps'], 'mock 流程步骤为空'
    link.set_param('param2', 24.0)
    link.refresh_state()
    p = link.get_param('param2')
    assert abs(float(p['value']) - 24.0) < 1e-6, 'mock 改参数没生效'
    link.discard_params(['param2'])
    link.refresh_state()
    assert abs(float(link.get_param('param2')['value']) - 22.0) < 1e-6, 'mock 丢弃参数没复原'
    res = link.calib('auto', apply=0)
    picked = res.get('picked')
    # 板端（和 mock_data.json 快照）回的是选中明细列表，旧 mock 回的是数量
    picked_n = len(picked) if isinstance(picked, (list, tuple)) else picked
    assert picked_n == 6, 'mock 一键标定结果不对：%r' % (picked,)
    probe = link.probe()
    kept = probe.get('kept')
    kept_n = (len(kept) if isinstance(kept, (list, tuple))
              else (probe.get('count') if probe.get('count') is not None else kept))
    assert kept_n == 6, 'mock 重新检测结果不对：%r' % (probe,)
    jpeg, meta = link.preview(0, 0.25)
    assert jpeg and len(jpeg) > 1000, 'mock 预览图太小'
    link.shutdown()
    print('selftest ok: %d 个页面（一级 %d / 设备子页 %d）、pyserial 可用、'
          'mock 握手/状态/参数/标定/预览 全通过'
          % (len(metas), len([m for m in metas if m.group == 'main']),
             len(device_keys)))


def main(argv=None):
    args = _parse_args(argv)
    if args.serial_port:
        os.environ['UPPER_SERIAL_PORT'] = args.serial_port
    if args.serial_baud:
        os.environ['UPPER_SERIAL_BAUD'] = args.serial_baud
    if args.selftest:
        run_selftest()
        return 0

    T.dpi_aware()
    root = tk.Tk()
    from shell import Shell, load_prefs
    theme = load_prefs().get('theme', 'dark')
    T.set_palette(theme)
    T.apply_theme(root)
    shell = Shell(root, force_mock=args.mock,
                  auto_connect=(False if args.no_auto_connect else None))
    if args.host:
        shell.host_var.set(args.host)
        shell.cfg['host'] = args.host
        if args.mock:
            shell.mock_var.set(True)
    shell.run()
    return 0


if __name__ == '__main__':
    sys.exit(main())
