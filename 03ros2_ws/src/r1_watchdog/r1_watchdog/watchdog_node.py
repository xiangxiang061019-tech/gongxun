#!/usr/bin/env python3
"""r1_watchdog —— 相机链路健康守护节点（ROS 2 版）。

★ 与改造前 `src/watch_cams.py` 的关系：职责相同，判据来源换了。

  改造前守护直接 `urllib` 打 `http://127.0.0.1:8090/stats`，靠帧号/HTTP 存活
  判断 dualstream 是否「进程没崩但功能已死」，再 `systemctl restart dualstream`。
  那套探测在 ROS 2 下是多余的 —— `camera_node` 已经每帧自增 `CameraStatus.frames`、
  自己判定 `stalled`、自己按 `restat_interval` 重新解析 by-path 并重开设备。
  所以本节点的价值收敛为三件事：

    1. **判定链路整体死亡**：订阅不到 `CameraStatus`（camera_node 挂了 / DDS 断了），
       这是 camera_node 自己报不出来的 —— 它死了就没人发消息。
    2. **判定设备长期不可用**：`error` 非空、或 `stalled` 持续超过阈值。
       camera_node 会重试，但重试一直失败时它只会刷日志，不会升级成可观测的故障。
    3. **给出统一诊断出口**：发布 `diagnostic_msgs/DiagnosticArray`，让 `rqt_runtime_monitor`
       或上位机直接看到红/黄/绿，而不是去翻 journal。

★ 硬约束（沿用改造前守护，勿改）
    **绝不主动 `systemctl start` 任何服务。** 板子开机不自启推流/相机是用户的硬要求
    （m01918 第③条），推流只在人工/上位机命令下启动。本节点默认 `auto_recover=false`，
    只诊断不动手；即便打开 `auto_recover`，也**只 restart 已处于 active 的单元**，
    绝不 start 一个 inactive 的单元。

★ 为什么不用 `systemctl is-active` 做主判据
    在 ROS 2 下 camera_node 可能是 `ros2 run` 前台跑的（开发时），没有 systemd 单元。
    用 topic 存活判断对两种启动方式都成立；systemd 只在「要不要动手恢复」时才需要。
"""
from __future__ import annotations

import os
import subprocess
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from r1_interfaces.msg import CameraStatus


# ── 诊断等级 ──────────────────────────────────────────────────────────
OK = DiagnosticStatus.OK        # 0
WARN = DiagnosticStatus.WARN    # 1
ERROR = DiagnosticStatus.ERROR  # 2
STALE = DiagnosticStatus.STALE  # 3


def _sh(cmd: str, timeout: float = 10.0) -> subprocess.CompletedProcess:
    return subprocess.run(cmd, shell=True, capture_output=True, text=True,
                          timeout=timeout)


def unit_active(unit: str) -> bool:
    """单元是否 active。单元不存在时 systemctl 返回非 0，这里视为不 active。"""
    try:
        r = _sh(f'systemctl is-active {unit}')
    except Exception:
        return False
    return r.stdout.strip() == 'active'


def unit_exists(unit: str) -> bool:
    try:
        r = _sh(f'systemctl list-unit-files {unit} --no-legend')
    except Exception:
        return False
    return bool(r.stdout.strip())


class WatchdogNode(Node):

    def __init__(self):
        super().__init__('r1_watchdog')

        # ── 参数 ─────────────────────────────────────────────────────
        self.declare_parameter('camera_names', ['main', 'qr'])
        self.declare_parameter('status_topic', '/r1/camera/{name}/status')
        self.declare_parameter('status_timeout_s', 6.0)   # 多久收不到状态算链路死
        self.declare_parameter('stall_limit_s', 15.0)     # stalled 持续多久升级为 ERROR
        self.declare_parameter('error_limit_s', 20.0)     # error 持续多久升级为 ERROR
        self.declare_parameter('tick_hz', 1.0)
        self.declare_parameter('auto_recover', False)     # 默认只诊断，不动手
        self.declare_parameter('recover_unit', 'r1-camera.service')
        self.declare_parameter('recover_cooldown_s', 60.0)
        self.declare_parameter('recover_max_strikes', 3)

        p = self.get_parameter
        self.names = list(p('camera_names').value)
        self.status_topic = str(p('status_topic').value)
        self.status_timeout = float(p('status_timeout_s').value)
        self.stall_limit = float(p('stall_limit_s').value)
        self.error_limit = float(p('error_limit_s').value)
        self.auto_recover = bool(p('auto_recover').value)
        self.recover_unit = str(p('recover_unit').value)
        self.cooldown = float(p('recover_cooldown_s').value)
        self.max_strikes = int(p('recover_max_strikes').value)

        # ── 每路状态簿 ────────────────────────────────────────────────
        # last_rx: 最近一次收到状态消息的 monotonic 时刻（None=从未收到）
        # stall_since / error_since: 异常首次出现的时刻，用于「持续多久」升级
        self.book = {
            n: {'last_rx': None, 'msg': None,
                'stall_since': None, 'error_since': None}
            for n in self.names
        }

        # ── 恢复簿 ────────────────────────────────────────────────────
        self.last_recover = 0.0
        self.strikes = 0
        self.gave_up = False

        # ── 订阅 ─────────────────────────────────────────────────────
        # 相机状态是「低频但要求可靠」的：用 reliable，避免监控漏消息。
        qos = QoSProfile(depth=10,
                         reliability=ReliabilityPolicy.RELIABLE,
                         history=HistoryPolicy.KEEP_LAST)
        self.subs = []
        for n in self.names:
            topic = self.status_topic.format(name=n)
            self.subs.append(self.create_subscription(
                CameraStatus, topic,
                lambda m, _n=n: self._on_status(_n, m), qos))

        self.pub_diag = self.create_publisher(DiagnosticArray,
                                              '/diagnostics', 10)

        self.create_timer(1.0 / max(float(p('tick_hz').value), 0.2),
                          self._tick)

        self.get_logger().info(
            f'守护启动：监控 {self.names}，状态超时 {self.status_timeout:.0f}s，'
            f'停滞升级 {self.stall_limit:.0f}s，错误升级 {self.error_limit:.0f}s，'
            f'自动恢复={"开" if self.auto_recover else "关（只诊断）"}'
            f'（绝不主动 start 未运行的单元）')

    # ── 回调 ─────────────────────────────────────────────────────────
    def _on_status(self, name: str, msg: CameraStatus):
        b = self.book[name]
        b['last_rx'] = time.monotonic()
        b['msg'] = msg

    # ── 判定 ─────────────────────────────────────────────────────────
    def _judge(self, name: str, now: float):
        """返回 (level, message, kv)。纯判定，无副作用（便于单测）。"""
        b = self.book[name]
        kv = [KeyValue(key='name', value=name)]

        if b['last_rx'] is None:
            return (ERROR,
                    f'{self.status_timeout:.0f}s 内未收到任何状态消息'
                    f'（camera_node 可能未启动或已崩溃）', kv)

        age = now - b['last_rx']
        kv.append(KeyValue(key='status_age_s', value=f'{age:.1f}'))
        if age > self.status_timeout:
            return (ERROR,
                    f'状态消息已 {age:.0f}s 未更新（超过 {self.status_timeout:.0f}s）',
                    kv)

        msg = b['msg']
        if msg is None:
            return (ERROR, '状态消息为空', kv)

        kv += [
            KeyValue(key='device', value=msg.device or ''),
            KeyValue(key='resolution', value=msg.resolution or ''),
            KeyValue(key='frames', value=str(msg.frames)),
            KeyValue(key='actual_fps', value=f'{msg.actual_fps:.1f}'),
        ]

        # ① 硬错误：设备解析失败 / 打开失败
        if msg.error:
            if b['error_since'] is None:
                b['error_since'] = now
            dur = now - b['error_since']
            kv.append(KeyValue(key='error', value=msg.error))
            kv.append(KeyValue(key='error_for_s', value=f'{dur:.0f}'))
            if dur >= self.error_limit:
                return (ERROR,
                        f'持续 {dur:.0f}s 报错：{msg.error}', kv)
            return (WARN, f'报错 {dur:.0f}s：{msg.error}', kv)
        b['error_since'] = None

        # ② 帧停滞
        if msg.stalled:
            if b['stall_since'] is None:
                b['stall_since'] = now
            dur = now - b['stall_since']
            kv.append(KeyValue(key='stalled_for_s', value=f'{dur:.0f}'))
            if dur >= self.stall_limit:
                return (ERROR,
                        f'帧停滞已 {dur:.0f}s（frames={msg.frames}，'
                        f'fps={msg.actual_fps:.1f}）', kv)
            return (WARN, f'帧停滞 {dur:.0f}s', kv)
        b['stall_since'] = None

        # ③ 从未出帧（相机开了但一帧都没拿到）
        if not msg.has_frame:
            return (WARN, '尚未出过任何一帧', kv)

        return (OK,
                f'{msg.device} {msg.resolution} {msg.actual_fps:.1f}fps '
                f'frames={msg.frames}', kv)

    # ── 主循环 ───────────────────────────────────────────────────────
    def _tick(self):
        now = time.monotonic()
        arr = DiagnosticArray()
        arr.header.stamp = self.get_clock().now().to_msg()

        worst = OK
        for name in self.names:
            try:
                level, text, kv = self._judge(name, now)
            except Exception as e:  # 判定本身出错不能拖垮守护
                level, text, kv = (ERROR, f'判定异常：{e!r}', [])

            st = DiagnosticStatus()
            st.level = level
            st.name = f'r1_camera: {name}'
            st.hardware_id = 'r1/rockchip-rk3588'
            st.message = text
            st.values = kv
            arr.status.append(st)
            worst = max(worst, level)

        arr.header.frame_id = 'r1/watchdog'
        self.pub_diag.publish(arr)

        if worst >= ERROR:
            self._maybe_recover(now, arr)

    def _maybe_recover(self, now: float, arr: DiagnosticArray):
        """诊断出 ERROR 时，按参数决定是否重启相机单元。

        ★ 三重护栏：
          1. 默认 auto_recover=false → 直接返回，只诊断。
          2. 单元必须**当前 active** 才 restart —— 绝不 start 未运行的单元
             （用户的「开机不自启」要求）。
          3. 冷却时间 + 连续无效次数上限，防止无限重启刷日志。
        """
        if not self.auto_recover or self.gave_up:
            return
        if not unit_exists(self.recover_unit):
            return
        if not unit_active(self.recover_unit):
            # 单元没在跑 —— 这不是我们能擅自拉起的，只记录一次
            self.get_logger().warning(
                f'检测到相机异常，但 {self.recover_unit} 未运行；'
                f'按约定不主动启动（需人工或上位机下发命令）')
            return
        if now - self.last_recover < self.cooldown:
            return

        self.last_recover = now
        self.strikes += 1
        if self.strikes > self.max_strikes:
            self.gave_up = True
            self.get_logger().error(
                f'连续 {self.strikes - 1} 次重启仍未恢复，停止自动恢复，'
                f'等待人工处理')
            return

        detail = '; '.join(f'{s.name}={s.message}' for s in arr.status
                           if s.level >= ERROR)
        self.get_logger().warning(
            f'第 {self.strikes} 次自动恢复：重启 {self.recover_unit}（{detail}）')
        try:
            r = _sh(f'systemctl restart {self.recover_unit}', timeout=30.0)
            if r.returncode != 0:
                self.get_logger().error(
                    f'重启失败（rc={r.returncode}）：{r.stderr.strip()}')
        except Exception as e:
            self.get_logger().error(f'重启异常：{e!r}')

        # 重启后清掉异常计时，给新进程一个干净窗口
        for b in self.book.values():
            b['stall_since'] = None
            b['error_since'] = None
            b['last_rx'] = None
            b['msg'] = None


def main(argv=None):
    rclpy.init(args=argv)
    node = WatchdogNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
