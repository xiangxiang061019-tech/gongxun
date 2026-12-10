"""Offline upper tests: no Tk installation, GUI window, or serial hardware."""

import importlib.util
import sys
import time
import unittest
from collections import deque
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch


MODULE_PATH = Path(__file__).resolve().parents[1] / "rk_upper_gui.py"
spec = importlib.util.spec_from_file_location("rk_upper_under_test", MODULE_PATH)
rk = importlib.util.module_from_spec(spec)
with patch.dict(sys.modules, {"tkinter": None}):
    spec.loader.exec_module(rk)


class Value:
    def __init__(self, value):
        self.value = value

    def get(self):
        return self.value

    def set(self, value):
        self.value = value


class SerialSink:
    def __init__(self):
        self.frames = []
        self.is_open = True

    def write(self, frame):
        self.frames.append(bytes(frame))

    def flush(self):
        pass

    def close(self):
        self.is_open = False


def status(state=rk.NAV_IDLE, seq=0, flags=None, pose_flags=3):
    payload = bytearray(rk.STATUS_PAYLOAD_SIZE)
    if flags is None:
        flags = rk.FLAG_LINK_ALIVE | rk.FLAG_MOTOR_READY | rk.FLAG_OPS_VALID
    payload[12:14] = flags.to_bytes(2, "little")
    payload[14:16] = seq.to_bytes(2, "little")
    payload[38:42] = (-250).to_bytes(4, "little", signed=True)
    payload[42:46] = (450).to_bytes(4, "little", signed=True)
    payload[46] = state
    payload[47] = pose_flags
    return rk.parse_status(payload)


def app_fixture():
    app = rk.App.__new__(rk.App)
    app.ser = SerialSink()
    app.active = True
    app.closed = False
    app.after_id = app.focus_after_id = None
    app.estop_state = False
    app.enable_var = Value(True)
    app.teleop_var = Value(False)
    app.var_vx, app.var_vy, app.var_yaw = Value(0), Value(0), Value(0)
    app.target_x_var, app.target_y_var = Value("1000"), Value("-2000")
    app.goal_id = 41
    app.goal = None
    app.goal_first_seq = None
    app.goal_start_time = 0.0
    app.goal_acknowledged = False
    app.seq = 100
    app.tx_count = app.rx_count = 0
    app.kin_variant = None      # 默认跟随固件 CHASSIS_KIN_VARIANT_DEFAULT
    app.pressed_keys = set()
    app._updating_manual = False
    app.last_status = status()
    app.last_rx_time = time.monotonic()
    app.last_tx_time = app.last_plot_time = 0
    app.flag_chips = {rk.FLAG_LINK_ALIVE: Mock()}
    app.history = deque(maxlen=10)
    app.root = Mock()
    app.window = Mock()
    app.log = Mock()
    app.draw_bars = Mock()
    app.draw_plot = Mock()
    for name in ("target_button", "cancel_target_button", "target_hint_label", "preview_label",
                 "pose_label", "nav_label", "counters_label", "stats_label", "estop_button",
                 "connect_button", "port_combo", "link_chip"):
        setattr(app, name, Mock())
    return app


def decoded(frame):
    result = rk.FrameParser().feed(frame)
    assert len(result) == 1
    return result[0]


class UpperTests(unittest.TestCase):
    def test_protocol_without_tk(self):
        self.assertIsNone(rk.tk)
        rk.run_selftest()

    def test_target_heartbeat_uses_one_id_until_arrival(self):
        app = app_fixture()
        app.start_target()
        app.send_command()
        first_type, first = decoded(app.ser.frames[0])
        second_type, second = decoded(app.ser.frames[1])
        self.assertEqual((first_type, second_type), (rk.MSG_CMD_TARGET, rk.MSG_CMD_TARGET))
        self.assertEqual(first, second)
        self.assertEqual(int.from_bytes(first[0:4], "little", signed=True), 1000)
        self.assertEqual(int.from_bytes(first[4:8], "little", signed=True), -2000)
        self.assertEqual(int.from_bytes(first[8:12], "little"), 42)

        # The previous goal's status is queued ahead of our command acknowledgement.
        app.on_status(status(rk.NAV_ARRIVED, seq=99))
        self.assertIsNotNone(app.goal)
        app.on_status(status(rk.NAV_ARRIVED, seq=101))
        self.assertIsNone(app.goal)
        app.send_command()
        msg_type, payload = decoded(app.ser.frames[-1])
        self.assertEqual(msg_type, rk.MSG_CMD_VELOCITY)
        self.assertEqual(payload[:12], bytes(12))
        self.assertEqual((app.var_vx.get(), app.var_vy.get(), app.var_yaw.get()), (0, 0, 0))
        app.start_target()
        self.assertEqual(app.goal[0], 43)

    def test_old_status_and_enable_require_explicit_start(self):
        app = app_fixture()
        for size in (28, 38):
            app.last_status = rk.parse_status(bytes(size))
            app.start_target()
            self.assertIsNone(app.goal)
        app.last_status = status()
        app.enable_var.set(False)
        app.start_target()
        self.assertIsNone(app.goal)
        self.assertEqual(app.ser.frames, [])

    def test_cancel_suspension_and_disable_send_zero_velocity(self):
        for action in (lambda a: a.cancel_target(), lambda a: a.zero_all(),
                       lambda a: a.suspend_controls(),
                       lambda a: (a.enable_var.set(False), a.on_enable_changed())):
            with self.subTest(action=action):
                app = app_fixture()
                app.start_target()
                action(app)
                self.assertIsNone(app.goal)
                msg_type, payload = decoded(app.ser.frames[-1])
                self.assertEqual(msg_type, rk.MSG_CMD_VELOCITY)
                self.assertEqual(payload[:12], bytes(12))

    def test_fault_or_pose_loss_never_reactivates_the_goal(self):
        for state in (rk.NAV_CANCELLED, rk.NAV_POSE_LOST, rk.NAV_TIMEOUT, rk.NAV_INVALID):
            with self.subTest(state=state):
                app = app_fixture()
                app.start_target()
                app.on_status(status(state, seq=100))
                self.assertIsNone(app.goal)
                app.send_command()
                self.assertEqual(decoded(app.ser.frames[-1])[0], rk.MSG_CMD_VELOCITY)
        app = app_fixture()
        app.start_target()
        app.on_status(status(rk.NAV_ACTIVE, seq=100, pose_flags=0))
        self.assertIsNone(app.goal)
        self.assertFalse(app.enable_var.get())
        self.assertEqual(decoded(app.ser.frames[-1])[1][:12], bytes(12))

    def test_stale_status_cancels_before_another_target_frame(self):
        app = app_fixture()
        app.start_target()
        app.last_rx_time = time.monotonic() - rk.STATUS_TIMEOUT_S - 1
        app.send_command()
        self.assertIsNone(app.goal)
        self.assertEqual(decoded(app.ser.frames[-1])[0], rk.MSG_CMD_VELOCITY)

    def test_sequence_wrap_acknowledges_target(self):
        app = app_fixture()
        app.seq = 65534
        app.start_target()
        app.send_command()
        app.send_command()
        self.assertEqual(app.seq, 1)
        app.on_status(status(rk.NAV_ARRIVED, seq=0))
        self.assertIsNone(app.goal)

    def test_estop_and_shutdown_cancel_with_stop_flags(self):
        app = app_fixture()
        app.start_target()
        app.toggle_estop()
        self.assertIsNone(app.goal)
        self.assertFalse(app.enable_var.get())
        msg_type, payload = decoded(app.ser.frames[-1])
        self.assertEqual(msg_type, rk.MSG_CMD_VELOCITY)
        self.assertEqual(payload, bytes(12) + b"\x02\x00\x00\x00")

        app = app_fixture()
        sink = app.ser
        app.start_target()
        app.shutdown()
        self.assertTrue(app.closed)
        self.assertIsNone(app.goal)
        self.assertIsNone(app.ser)
        self.assertFalse(sink.is_open)
        self.assertEqual(decoded(sink.frames[-1])[1], bytes(12) + b"\x02\x00\x00\x00")

    def test_serial_write_failure_does_not_recurse_on_disconnect(self):
        app = app_fixture()
        app.start_target()
        sink = app.ser
        sink.write = Mock(side_effect=OSError("disconnected"))
        app.send_command()
        self.assertIsNone(app.ser)
        self.assertIsNone(app.goal)
        self.assertFalse(app.enable_var.get())
        self.assertFalse(sink.is_open)
        self.assertEqual(sink.write.call_count, 2)

    def test_focus_loss_and_manual_takeover_cancel_target(self):
        app = app_fixture()
        app.start_target()
        app.root.focus_get.return_value = None
        app._release_if_outside()
        self.assertIsNone(app.goal)
        self.assertFalse(app.enable_var.get())

        app = app_fixture()
        app.start_target()
        app.teleop_var.set(True)
        app.root.focus_get.return_value = None
        widget = type("FakeWidget", (), {})
        fake_tk = SimpleNamespace(Entry=widget, Text=widget, Scale=widget)
        fake_ttk = SimpleNamespace(Entry=widget, Combobox=widget, Scale=widget)
        with patch.object(rk, "tk", fake_tk), patch.object(rk, "ttk", fake_ttk):
            app.on_key_press(SimpleNamespace(keysym="w"))
        self.assertIsNone(app.goal)
        self.assertEqual(decoded(app.ser.frames[-1])[1][:12], bytes(12))
        app.apply_teleop()
        self.assertEqual(app.var_vx.get(), rk.KEY_SPEED_MM_S)

        app = app_fixture()
        app.start_target()
        app.var_vx.set(100)
        app.on_manual_changed()
        self.assertIsNone(app.goal)
        self.assertEqual(app.var_vx.get(), 0)

    def test_coordinate_bounds_match_firmware(self):
        for x_mm, y_mm in ((1000001, 0), (-1000001, 0), (0, 1000001), (0, -1000001)):
            with self.subTest(x=x_mm, y=y_mm):
                app = app_fixture()
                app.target_x_var.set(str(x_mm))
                app.target_y_var.set(str(y_mm))
                alert = Mock()
                with patch.object(rk, "messagebox", alert):
                    app.start_target()
                alert.showerror.assert_called_once()
                self.assertIn("1000000", alert.showerror.call_args.args[1])
                self.assertIsNone(app.goal)
                self.assertEqual(app.goal_id, 41)
                self.assertEqual(app.ser.frames, [])
        for x_mm, y_mm in ((1000000, -1000000), (-1000000, 1000000)):
            with self.subTest(x=x_mm, y=y_mm):
                app = app_fixture()
                app.target_x_var.set(str(x_mm))
                app.target_y_var.set(str(y_mm))
                app.start_target()
                self.assertEqual(app.goal[1:], (x_mm, y_mm))
                self.assertEqual(decoded(app.ser.frames[-1])[0], rk.MSG_CMD_TARGET)

    def test_delayed_ack_before_deadline_preserves_heartbeat(self):
        app = app_fixture()
        # The first target may be sent before the firmware reports link alive.
        app.last_status = status(flags=rk.FLAG_MOTOR_READY | rk.FLAG_OPS_VALID)
        app.start_target()
        started = app.goal_start_time
        with patch.object(rk.time, "monotonic", return_value=started + 0.8):
            app.on_status(status(rk.NAV_IDLE, seq=99))
            app.send_command()
        self.assertFalse(app.goal_acknowledged)
        self.assertEqual(decoded(app.ser.frames[-1])[0], rk.MSG_CMD_TARGET)
        with patch.object(rk.time, "monotonic", return_value=started + 0.9):
            app.on_status(status(rk.NAV_ACTIVE, seq=100))
        self.assertTrue(app.goal_acknowledged)
        with patch.object(rk.time, "monotonic", return_value=started + 1.5):
            app.send_command()
        self.assertIsNotNone(app.goal)
        self.assertEqual(decoded(app.ser.frames[-1])[0], rk.MSG_CMD_TARGET)

    def test_unacknowledged_goal_times_out_and_disables(self):
        app = app_fixture()
        app.start_target()
        started = app.goal_start_time
        with patch.object(rk.time, "monotonic", return_value=started + 0.999):
            app.on_status(status(rk.NAV_IDLE, seq=99))
            app.send_command()
        self.assertIsNotNone(app.goal)
        with patch.object(rk.time, "monotonic", return_value=started + 1.0):
            app.send_command()
        self.assertIsNone(app.goal)
        self.assertFalse(app.enable_var.get())
        self.assertEqual(decoded(app.ser.frames[-1]), (rk.MSG_CMD_VELOCITY, bytes(16)))

        # Receiving a late acknowledgement must not bypass the one second limit.
        app = app_fixture()
        app.start_target()
        with patch.object(rk.time, "monotonic", return_value=app.goal_start_time + 1.1):
            app.on_status(status(rk.NAV_ACTIVE, seq=100))
        self.assertIsNone(app.goal)
        self.assertFalse(app.enable_var.get())
        self.assertEqual(decoded(app.ser.frames[-1]), (rk.MSG_CMD_VELOCITY, bytes(16)))


    def test_kin_variant_override_uses_magic_byte(self):
        # 默认：保留字节全 0，固件按 CHASSIS_KIN_VARIANT_DEFAULT 计算
        _, payload = decoded(rk.build_velocity_frame(1, 10, 0, 0, True, False))
        self.assertEqual(payload[13:16], bytes(3))
        # 指定变体：payload[13]=变体，payload[14]=0xA5 魔法字，payload[15] 仍为 0
        _, payload = decoded(rk.build_velocity_frame(1, 10, 0, 0, True, False, 4))
        self.assertEqual(payload[13], 4)
        self.assertEqual(payload[14], rk.KIN_VARIANT_MAGIC)
        self.assertEqual(payload[15], 0)
        # 高 4 位被截断，只保留 0..15
        _, payload = decoded(rk.build_velocity_frame(1, 10, 0, 0, True, False, 0x1E))
        self.assertEqual(payload[13], 0x0E)


if __name__ == "__main__":
    unittest.main()
