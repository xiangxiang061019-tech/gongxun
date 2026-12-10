#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""四步流程：从别的 feature 的 state 推导「现在走到哪、下一步做什么」。

★ 本模块不自己管业务状态：每一步的 done 都直接来自其它模块的 state，
  这样流程永远和页面上的数字一致（不会出现「连接卡片显示在线、流程却说
  没连上」这种两套账）。
"""
from __future__ import annotations

from ..framework import Feature

#: 步骤定义：(id, 中文名)。顺序就是比赛流程顺序。
STEPS = (
    ('connect', '连接板子'),
    ('calibrate', '标定颜色'),
    ('verify', '验证识别'),
    ('ready', '就绪'),
)

#: 每一步没完成时给前端的下一步建议：(action, label, hint, feature, 方法)
NEXT_HINT = {
    'connect': ('connection_status', '重新连接',
                '检查板子 IP / 网线 / r1-camera 服务，再刷新连接状态。',
                'connection', 'status'),
    'calibrate': ('calib_auto', '一键六色标定',
                  '把六件料摆到台面中央，点「一键六色标定」；'
                  '也可以在下面逐色采集。',
                  'calib', 'auto'),
    'verify': ('calib_rect', '框选补漏',
               '有颜色认不出就用「框选学习」把那一件框住；'
               '六件都认出了就完成。',
               'calib', 'rect'),
    'ready': ('none', '可以开始', '识别正常，可以直接比赛。', '', ''),
}


class WorkflowFeature(Feature):
    name = 'workflow'
    label = '流程'
    order = 60
    # 流程是从这三段状态推导出来的，缺一段就不显示（避免给出错误结论）。
    requires = ('connection', 'calibration', 'detection')

    def setup(self, app):
        app.route('GET', 'state', self.h_state)

    # ── 推导 ───────────────────────────────────────────────────────
    def _derive(self):
        conn = self.dep('connection').state()
        calib = self.dep('calibration').state()
        det = self.dep('detection').state()

        online = bool(conn.get('online'))
        fps = float(conn.get('fps') or 0.0)
        process_ms = float(conn.get('process_ms') or 0.0)
        topic = conn.get('topic') or '相机流'
        applied = bool(calib.get('applied'))
        applied_ago = calib.get('applied_ago') or ''
        override_count = int(conn.get('override_count') or 0)
        kept = int(det.get('kept') or 0)
        expected = int(det.get('expected') or 0)
        missing_name = det.get('missing_name') or []

        if online:
            connect_detail = '%s · %.1f fps · %.1f ms/帧' % (topic, fps, process_ms)
        else:
            connect_detail = '板端未连接'

        if applied:
            calibrate_detail = '已应用 · %s' % (applied_ago or '')
            if override_count:
                calibrate_detail += '（有 %d 个在线覆盖值）' % override_count
        elif calib.get('sample_total'):
            calibrate_detail = '样例 %d 条，还没学习/应用' % int(calib['sample_total'])
        elif not calib.get('available'):
            calibrate_detail = calib.get('reason') or '标定不可用'
        else:
            calibrate_detail = '还没标定'

        if kept >= expected and expected:
            verify_detail = '认出 %d/%d 件' % (kept, expected)
            if missing_name:
                verify_detail += '，缺：' + '、'.join(missing_name)
        elif kept:
            verify_detail = '认出 %d/%d 件' % (kept, expected)
            if missing_name:
                verify_detail += '，缺：' + '、'.join(missing_name)
        else:
            verify_detail = '画面里还没有认出的物料'

        done = {
            'connect': online,
            'calibrate': applied,
            'verify': bool(expected) and kept >= expected,
        }
        done['ready'] = bool(done['connect'] and done['calibrate']
                             and done['verify'] and fps >= 15.0)
        if done['ready']:
            ready_detail = '可以上场比赛'
        elif done['verify']:
            ready_detail = '识别没问题，但相机帧率 %.1f fps 偏低（建议 ≥15）' % fps
        else:
            ready_detail = '把六件料摆到台面中央，认满为止'

        details = {
            'connect': connect_detail,
            'calibrate': calibrate_detail,
            'verify': verify_detail,
            'ready': ready_detail,
        }
        steps = [{'id': sid, 'label': label, 'done': bool(done[sid]),
                  'detail': details[sid]} for sid, label in STEPS]
        current = next((sid for sid, _label in STEPS if not done[sid]), 'ready')
        action, label, hint, feature, method = NEXT_HINT[current]
        nxt = {
            'action': action,
            'label': label,
            'hint': hint,
            'step': current,
        }
        if feature and method:
            nxt['feature'] = feature
            nxt['path'] = '/api/v3/%s/%s' % (feature, method)
        else:
            nxt['path'] = ''
        return {
            'steps': steps,
            'step': current,
            'next': nxt,
            'expected': expected,
        }

    def state(self):
        return self._derive()

    def flow(self):
        return self._derive()

    def h_state(self, query):
        return self._derive()

    # ── 静态声明 ───────────────────────────────────────────────────
    def manifest_extra(self):
        return {'steps': [{'id': sid, 'label': label} for sid, label in STEPS]}
