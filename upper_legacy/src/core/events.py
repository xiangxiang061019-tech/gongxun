# -*- coding: utf-8 -*-
"""EventBus：state / conn / log 三类事件。

- state：shell 每秒轮询 /api/v3/state 后广播的聚合数据（dict）
- conn ：连接生命周期变化（dict：connected/host/version/error/mock）
- log  ：一行日志（dict：level/text/ts/where）

订阅者都是 Tk 主线程里的页面；emit 只在主线程调用（link 的后台回调由 shell
统一 post 到主线程）。仍在锁内做拷贝，避免订阅/退订时改列表导致遍历报错。

owner 约定（页面生命周期）：页面订阅时传 owner=self，页面 teardown 时调用
events.off_owner(self) 一次性退订自己所有订阅，避免主题重建/页面销毁后
回调打到已销毁的控件上。
"""
import threading
import traceback

TOPICS = ('state', 'conn', 'log')


class EventBus:
    def __init__(self):
        # topic -> [(callback, owner), ...]；owner 可为 None（无名订阅）
        self._subs = {t: [] for t in TOPICS}
        self._lock = threading.Lock()

    # ── 订阅 ────────────────────────────────────────────────────────────────
    def on(self, topic, cb, owner=None):
        """订阅，返回取消函数。

        owner 用来批量退订：页面传 self，teardown 时 events.off_owner(self)。
        """
        if topic not in self._subs:
            raise KeyError('未知事件类型：%s（只支持 %s）' % (topic, '/'.join(TOPICS)))
        with self._lock:
            self._subs[topic].append((cb, owner))

        def _off():
            self.off(topic, cb)
        return _off

    def off(self, topic, cb):
        with self._lock:
            entries = self._subs.get(topic, [])
            for idx, (fn, _owner) in enumerate(entries):
                # 绑定方法是临时对象，不能用 is 比较，用 ==（同实例同函数相等）
                if fn is cb or fn == cb:
                    del entries[idx]
                    break

    def off_owner(self, owner):
        """退订 owner 名下所有 topic 的订阅（页面 teardown 用）。"""
        if owner is None:
            return 0
        removed = 0
        with self._lock:
            for entries in self._subs.values():
                keep = []
                for fn, sub_owner in entries:
                    if sub_owner is owner:
                        removed += 1
                    else:
                        keep.append((fn, sub_owner))
                entries[:] = keep
        return removed

    # ── 广播 ────────────────────────────────────────────────────────────────
    def emit(self, topic, payload):
        with self._lock:
            subs = [fn for fn, _owner in self._subs.get(topic, ())]
        for cb in subs:
            try:
                cb(payload)
            except Exception:
                # 一个页面渲染炸掉不能拖垮其它页面和轮询
                traceback.print_exc()

    def log(self, level, text, where=''):
        """日志事件：订阅者签名统一为 cb(level, text, where='')。"""
        with self._lock:
            subs = [fn for fn, _owner in self._subs.get('log', ())]
        for cb in subs:
            try:
                cb(str(level), str(text), where)
            except Exception:
                # 一个页面渲染炸掉不能拖垮其它页面和轮询
                traceback.print_exc()

    # ── 便捷方法 ────────────────────────────────────────────────────────────
    def state(self, state):
        self.emit('state', state)

    def conn(self, payload):
        self.emit('conn', payload)

    def subscribers(self, topic):
        with self._lock:
            return len(self._subs.get(topic, ()))

    def owners(self, topic=None):
        """调试用：返回某 topic（缺省全部）当前有主订阅的 owner id 列表。"""
        with self._lock:
            topics = [topic] if topic in self._subs else list(self._subs)
            return {id(owner) for t in topics
                    for _fn, owner in self._subs.get(t, ()) if owner is not None}
