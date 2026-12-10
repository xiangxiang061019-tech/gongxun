# -*- coding: utf-8 -*-
"""串口租约：同一物理串口在同一进程里只允许一个页面/功能占用。

背景（P1-2）：机械臂页、底盘页、OPS9 页都可能打开本机 COM 口；以前只有
legacy.install_serial_guard 在“旧页面互斥”这一层做了检查，机械臂页不受约束，
两页同时打开同一个 COM 会互相抢字节流。

约定：
    ok, occupant = acquire(port, owner=self, label='机械臂')
    if not ok:  # occupant 是占用者标签，给用户看
        ...
    release(port, owner=self)        # 正常关闭
    release_by_owner(owner)          # 页面 teardown 兜底

owner 用对象身份（`is`）比较，页面传 self、legacy 传旧 App 实例即可；端口比较
前先 normalize_port（大小写/非字母数字去掉，"COM3 " 与 "com3" 视为同一个）。
"""
import threading

_lock = threading.Lock()
_leases = {}      # key -> {'owner': object, 'label': str}


def normalize_port(port):
    """端口名归一化：'COM3 ' / 'com3' / 'COM03' 里前两个视为同一串口。"""
    return ''.join(ch for ch in str(port or '').upper() if ch.isalnum())


def acquire(port, owner, label=''):
    """申请串口租约。

    返回 (ok, occupant_label)：
    - ok=True  ：租约归 owner（重复申请幂等，label 会刷新）；
    - ok=False ：被别的 owner 占用，occupant_label 是占用者标签（可能为空串）。
    """
    key = normalize_port(port)
    if not key:
        return True, ''            # 没填端口：交给调用方报“请先选串口”
    with _lock:
        cur = _leases.get(key)
        if cur is not None and cur.get('owner') is not owner:
            return False, cur.get('label') or ''
        _leases[key] = {'owner': owner, 'label': str(label or '')}
        return True, ''


def release(port, owner):
    """释放 owner 对某端口的租约（端口为空时按 owner 全释放）。"""
    key = normalize_port(port)
    with _lock:
        if key:
            cur = _leases.get(key)
            if cur is not None and cur.get('owner') is owner:
                _leases.pop(key, None)
            return
        for k in [k for k, v in _leases.items() if v.get('owner') is owner]:
            _leases.pop(k, None)


def release_by_owner(owner):
    """释放 owner 名下所有串口（页面 teardown / 旧 App shutdown 兜底）。"""
    if owner is None:
        return 0
    with _lock:
        keys = [k for k, v in _leases.items() if v.get('owner') is owner]
        for k in keys:
            _leases.pop(k, None)
        return len(keys)


def occupant(port):
    """返回当前占用者标签；没人占用返回空串。"""
    key = normalize_port(port)
    with _lock:
        cur = _leases.get(key)
        return (cur or {}).get('label') or ''


def is_free(port, owner=None):
    """端口对 owner 是否可用（自己已经占着也算可用）。"""
    key = normalize_port(port)
    if not key:
        return True
    with _lock:
        cur = _leases.get(key)
        return cur is None or (owner is not None and cur.get('owner') is owner)


def snapshot():
    """调试/自测用：当前租约快照 {端口: 标签}。"""
    with _lock:
        return {k: v.get('label') or '' for k, v in _leases.items()}


def reset():
    """自测用：清空所有租约。"""
    with _lock:
        _leases.clear()
