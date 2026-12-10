"""Waypoint regressions with fake widgets/serial; no windows or COM ports."""
import math
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
import rk_upper_gui as gui


class Value:
    def __init__(self, value=False):
        self.value = value

    def get(self):
        return self.value

    def set(self, value):
        self.value = value


class Widget:
    def configure(self, **kwargs):
        pass


class FakeSerial:
    is_open = True

    def __init__(self):
        self.frames = []
        self.pending = b""

    @property
    def in_waiting(self):
        return len(self.pending)

    def read(self, size):
        data, self.pending = self.pending[:size], self.pending[size:]
        return data

    def write(self, frame):
        self.frames.append(frame)
        return len(frame)

    def flush(self):
        pass

    def close(self):
        self.is_open = False


def make_app():
    app = gui.App.__new__(gui.App)
    app.rk = gui.RkSerial(FakeSerial(), sequence=10)
    app.active = True
    app.closed = False
    app.estop_state = False
    app.distance_running = False
    app.wp_running = True
    app.wp_target = (1000.0, 0.0)
    app.wp_target_yaw = 180000
    app.wp_goal_id = 1
    app.wp_goal_seq = 10
    app.wp_goal_active = False
    app.wp_retry = 0
    app.wp_start_ms = time.monotonic()
    app.wp_point_start_ms = app.wp_start_ms
    app.wp_index = 0
    app.wp_points = [(2250.0, 1150.0, 180.0)]
    app.wp_results = []
    app.wp_single_var = Value(False)
    app.wp_label = Widget()
    app.btn_wp_run = Widget()
    app.btn_exec = Widget()
    app.estop_button = Widget()
    app.enable_var = Value(True)
    app.var_vx = Value(100)
    app.var_vy = Value(0)
    app.var_yaw = Value(0)
    app.pressed_keys = set()
    app.logs = []
    app.log = app.logs.append
    app.zero_all = lambda: None
    return app


class SerialSessionRegression(unittest.TestCase):
    def test_disconnect_cancels_target_and_reconnect_discards_partial_status(self):
        app = make_app()
        first = app.ser
        app.connect_button = app.port_combo = app.link_chip = Widget()
        app.flag_chips = {gui.FLAG_LINK_ALIVE: Widget()}
        app.rk.parser.feed(b"\xa5\x5a\x01")
        with patch.object(gui.T, "chip_paint"):
            app.send_command()
            app.disconnect(quiet=True)
        self.assertFalse(first.is_open)
        self.assertFalse(app.wp_running)
        self.assertEqual(first.frames[-1][3], gui.MSG_CMD_VELOCITY)
        self.assertEqual(first.frames[-1][20], gui.CMD_FLAG_ESTOP)

        second = FakeSerial()
        with patch("rk.rk_serial.serial.Serial", return_value=second):
            app.rk.open("COM12", 460800)
        self.assertEqual(len(app.rk.parser.buf), 0)
        app.send_command()
        self.assertEqual(len(second.frames), 1)
        self.assertEqual(second.frames[0][3], gui.MSG_CMD_VELOCITY)
        self.assertEqual(second.frames[0][8:21], bytes(13))
        self.assertEqual(int.from_bytes(second.frames[0][4:6], "little"), 12)

    def test_partial_write_does_not_reuse_sequence(self):
        first = FakeSerial()
        link = gui.RkSerial(first, sequence=65535)
        with patch.object(first, "write", return_value=1):
            with self.assertRaises(OSError):
                link.send(gui.build_velocity_frame, 0, 0, 0, True, False)
        self.assertEqual(link.tx_count, 0)
        self.assertEqual(link.send(gui.build_velocity_frame, 0, 0, 0, False, True), 0)


class WaypointRegression(unittest.TestCase):
    def test_fixed_heading_field_axes_match_confirmed_motion(self):
        app = make_app()
        app.wp_calib = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        self.assertEqual(app._wp_field_to_ops(100, 0), (0.0, -100.0))
        self.assertEqual(app._wp_field_to_ops(0, -100), (-100.0, 0.0))

    def test_qr_target_uses_correct_lateral_sign(self):
        app = make_app()
        app.wp_calib = (0.0, 0.0, 0.0, 150.0, 2250.0, 0.0)
        self.assertEqual(app._wp_field_to_ops(275, 1200), (-1050.0, -125.0))

    def test_field_basis_matches_lower_body_coordinate_convention(self):
        for heading in (0, 45, 90, 180, 270):
            theta = math.radians(heading)
            for yaw in (0, 45, 90, -90, 180):
                with self.subTest(heading=heading, yaw=yaw):
                    app = make_app()
                    app.wp_calib = (37.0, -19.0, yaw, 150.0, 2250.0, theta)
                    sine, cosine = math.sin(math.radians(yaw)), math.cos(math.radians(yaw))
                    # A 100 mm forward leg must keep the previous forward map.
                    x, y = app._wp_field_to_ops(150 + 100 * math.cos(theta),
                                                2250 + 100 * math.sin(theta))
                    self.assertAlmostEqual(x, 37 + 100 * sine)
                    self.assertAlmostEqual(y, -19 - 100 * cosine)
                    # Positive lateral has the same sign as the lower body +Y.
                    x, y = app._wp_field_to_ops(150 - 50 * math.sin(theta),
                                                2250 + 50 * math.cos(theta))
                    self.assertAlmostEqual(x, 37 + 50 * cosine)
                    self.assertAlmostEqual(y, -19 + 50 * sine)
                    # Combined forward and lateral displacement is still linear.
                    x, y = app._wp_field_to_ops(150 + 100 * math.cos(theta) - 50 * math.sin(theta),
                                                2250 + 100 * math.sin(theta) + 50 * math.cos(theta))
                    self.assertAlmostEqual(x, 37 + 100 * sine + 50 * cosine)
                    self.assertAlmostEqual(y, -19 - 100 * cosine + 50 * sine)

    def test_default_route_uses_center_anchor_and_full_heading_points(self):
        self.assertEqual(gui.DEFAULT_WP_START, (150, 150, 0))
        self.assertEqual(gui.FIELD_BODY_LATERAL_SIGN, 1)
        points = [tuple(map(float, line.split(','))) for line in gui.DEFAULT_WP_POINTS.splitlines()]
        self.assertEqual(points[-1][:2], (150.0, 150.0))
        self.assertTrue(all(len(point) == 3 for point in points))
        self.assertTrue(all(150 <= x <= 2250 and 150 <= y <= 2250 for x,y,h in points))

    def test_field_transform_uses_degrees_as_degrees(self):
        for yaw in (0.0, 90.0, -90.0, 180.0, 45.0):
            with self.subTest(yaw=yaw):
                app = make_app()
                app.wp_calib = (0.0, 0.0, yaw, 2250.0, 150.0, math.pi / 2)
                x, y = app._wp_field_to_ops(2250, 1150)
                self.assertAlmostEqual(x, 1000 * math.sin(math.radians(yaw)))
                self.assertAlmostEqual(y, -1000 * math.cos(math.radians(yaw)))
                self.assertEqual(app._wp_field_heading_to_yaw(180), round((yaw + 90) * 1000))

    def test_emergency_frame_overrides_waypoint_and_distance(self):
        for distance in (False, True):
            with self.subTest(distance=distance):
                app = make_app()
                app.estop_state = True
                app.distance_running = distance
                app.send_command()
                frame = app.ser.frames[-1]
                self.assertEqual(frame[3], gui.MSG_CMD_VELOCITY)
                self.assertEqual(frame[20], gui.CMD_FLAG_ESTOP)
                self.assertEqual(frame[8:20], bytes(12))

    def test_emergency_button_cancels_motion(self):
        app = make_app()
        app.distance_running = True
        with patch.object(gui.T, "style_danger_button"):
            app.toggle_estop()
        self.assertTrue(app.estop_state)
        self.assertFalse(app.wp_running)
        self.assertFalse(app.distance_running)
        self.assertFalse(app.enable_var.get())
        self.assertTrue(app.ser.frames)
        for frame in app.ser.frames:
            self.assertEqual(frame[3], gui.MSG_CMD_VELOCITY)
            self.assertEqual(frame[20], gui.CMD_FLAG_ESTOP)

    def test_emergency_rejects_new_waypoints(self):
        app = make_app()
        app.wp_running = False
        app.estop_state = True
        app.execute_waypoints()
        app.execute_distance()
        self.assertFalse(app.ser.frames)

    def test_timeout_stops_even_when_navigation_stays_moving(self):
        app = make_app()
        app.wp_point_start_ms -= 46
        app.update_waypoint_panel({"nav_state": 1, "x_mm": 0, "y_mm": 0, "last_seq": 10})
        self.assertFalse(app.wp_running)
        self.assertFalse(app.enable_var.get())
        frame = app.ser.frames[-1]
        self.assertEqual(frame[3], gui.MSG_CMD_VELOCITY)
        self.assertEqual(frame[20], 0)

    def test_timeout_tick_works_without_status_frames(self):
        app = make_app()
        app.wp_point_start_ms -= 46
        app.read_serial = lambda: None
        app.apply_teleop = lambda: None
        app.update_link_chip = lambda now: None
        app.update_local_counters = lambda: None
        app.last_tx_time = time.monotonic()
        app._tick_once()
        self.assertFalse(app.wp_running)
        self.assertEqual(app.ser.frames[-1][20], 0)

    def test_old_arrived_does_not_acknowledge_new_goal(self):
        app = make_app()
        app.update_waypoint_panel({"nav_state": 2, "x_mm": 1000, "y_mm": 0,
                                   "yaw_mdeg": 180000, "last_seq": 9})
        self.assertEqual(app.wp_index, 0)

    def test_arrival_requires_heading_and_position(self):
        app = make_app()
        app._wp_goto_current = lambda: None
        app.update_waypoint_panel({"nav_state": 1, "x_mm": 1000, "y_mm": 0,
                                   "yaw_mdeg": 0, "last_seq": 10})
        app.update_waypoint_panel({"nav_state": 2, "x_mm": 1000, "y_mm": 0,
                                   "yaw_mdeg": 0, "last_seq": 10})
        self.assertEqual(app.wp_index, 0)
        app.wp_goal_active = True
        app.update_waypoint_panel({"nav_state": 2, "x_mm": 0, "y_mm": 0,
                                   "yaw_mdeg": 180000, "last_seq": 10})
        self.assertEqual(app.wp_index, 0)
        app.update_waypoint_panel({"nav_state": 2, "x_mm": 1000, "y_mm": 0,
                                   "yaw_mdeg": -180000, "last_seq": 10})
        self.assertEqual(app.wp_index, 1)
        self.assertEqual(len(app.wp_results), 1)

    def test_acknowledged_old_arrived_does_not_skip_nearby_goal(self):
        app = make_app()
        app.wp_target = (20.0, 0.0)
        app.wp_target_yaw = 0
        app.update_waypoint_panel({"nav_state": 2, "x_mm": 0, "y_mm": 0,
                                   "yaw_mdeg": 0, "last_seq": 10})
        self.assertEqual(app.wp_index, 0)
        self.assertFalse(app.wp_results)

    def test_old_active_cannot_confirm_new_goal(self):
        app = make_app()
        app.update_waypoint_panel({"nav_state": 1, "x_mm": 1000, "y_mm": 0,
                                   "yaw_mdeg": 180000, "last_seq": 9})
        self.assertFalse(app.wp_goal_active)
        app.update_waypoint_panel({"nav_state": 2, "x_mm": 1000, "y_mm": 0,
                                   "yaw_mdeg": 180000, "last_seq": 10})
        self.assertEqual(app.wp_index, 0)

    def test_goal_acknowledgement_handles_sequence_wrap(self):
        app = make_app()
        app.wp_goal_seq = 65535
        self.assertFalse(app._wp_status_acknowledged({"last_seq": 65534}))
        self.assertTrue(app._wp_status_acknowledged({"last_seq": 65535}))
        self.assertTrue(app._wp_status_acknowledged({"last_seq": 0}))

    def test_goal_sequence_is_recorded_before_first_send(self):
        app = make_app()
        app.wp_calib = (0.0, 0.0, 0.0, 2250.0, 150.0, math.pi / 2)
        app._wp_goto_current()
        self.assertEqual(app.wp_goal_seq, 10)
        frame = app.ser.frames[-1]
        self.assertEqual(int.from_bytes(frame[4:6], "little"), 10)
        self.assertEqual(frame[3], gui.MSG_CMD_TARGET)
        self.assertEqual(frame[20], 5)


class DistanceRegression(unittest.TestCase):
    def start_move(self):
        app = make_app()
        app.wp_running = False
        app.var_dist_x = Value(500)
        app.var_dist_y = Value(0)
        app.var_dist_yaw = Value(0)
        app.var_dist_speed = Value(100)
        app.dist_label = Widget()
        app.last_rx_time = time.monotonic()
        app.last_status = {
            "flags": (gui.FLAG_REL_SUPPORTED | gui.FLAG_RELATIVE |
                      gui.FLAG_MOTOR_READY | gui.FLAG_SAFE_STOPPED),
            "nav_goal_id16": 9, "nav_state": 2, "last_seq": 9,
            "ops_flags": 3, "x_mm": 0, "y_mm": 0, "yaw_mdeg": 0,
        }
        app.execute_distance()
        self.assertTrue(app.distance_running)
        self.assertEqual(len(app.ser.frames), 1)
        return app

    def test_startup_failure_has_its_own_message(self):
        app = self.start_move()
        app.distance_running = False
        app.last_rx_time = 0
        app.last_status = {"flags": 0, "safety_flags": gui.SAFETY_FLAG_STARTUP}
        app.execute_distance()
        self.assertEqual(app.logs[-1], gui.STARTUP_ERROR_TEXT)
        self.assertEqual(len(app.ser.frames), 1)

    def test_whole_move_is_sent_once_then_kept_alive(self):
        app = self.start_move()
        app.send_command()
        app.send_command()
        request, *keepalives = app.ser.frames
        self.assertEqual(request[3], gui.MSG_CMD_REL_MOVE)
        self.assertEqual(int.from_bytes(request[4:6], "little"), app.distance_seq)
        self.assertEqual(int.from_bytes(request[8:12], "little", signed=True), 500)
        for frame in keepalives:
            self.assertEqual(frame[3], gui.MSG_CMD_VELOCITY)
            self.assertEqual(frame[8:20], bytes(12))
            self.assertEqual(frame[20], gui.CMD_FLAG_ENABLE)

    def test_only_current_stopped_result_completes_distance(self):
        app = self.start_move()
        old = app.last_status
        seq = app.distance_seq
        app.update_distance_panel(dict(old, last_seq=seq + 1))
        app.update_distance_panel(dict(old, nav_goal_id16=seq))
        self.assertTrue(app.distance_running)
        self.assertFalse(app.distance_acknowledged)

        active = dict(old, nav_goal_id16=seq, last_seq=seq + 1, nav_state=1,
                      flags=old["flags"] & ~gui.FLAG_SAFE_STOPPED)
        app.update_distance_panel(active)
        self.assertTrue(app.distance_acknowledged)
        app.update_distance_panel(dict(active, nav_state=2))
        self.assertTrue(app.distance_running)
        app.update_distance_panel(dict(active, nav_state=2, flags=old["flags"]))
        self.assertFalse(app.distance_running)
        app.send_command()
        self.assertEqual(app.ser.frames[-1][20], 0)

    def test_tick_stops_on_missing_status_or_missing_ack(self):
        for missing in ("status", "ack"):
            with self.subTest(missing=missing):
                app = self.start_move()
                now = app.distance_start_ms + 2.0
                app.last_rx_time = now if missing == "ack" else app.distance_start_ms
                app.read_serial = lambda: None
                app.apply_teleop = lambda: None
                app.update_link_chip = lambda _: None
                app.update_local_counters = lambda: None
                app.last_tx_time = now
                with patch.object(gui.time, "monotonic", return_value=now):
                    app._tick_once()
                self.assertFalse(app.distance_running)
                self.assertEqual(len(app.ser.frames), 2)
                stop = app.ser.frames[-1]
                self.assertEqual(stop[3], gui.MSG_CMD_VELOCITY)
                self.assertEqual(stop[8:21], bytes(13))

    def test_fault_detail_matches_request_and_next_status(self):
        def frame(kind, seq, payload):
            body = (bytes((gui.PROTOCOL_VERSION, kind)) + seq.to_bytes(2, "little")
                    + len(payload).to_bytes(2, "little") + payload)
            return b"\xa5\x5a" + body + gui.crc16_ccitt(body).to_bytes(2, "little")

        for case in ("matched", "old firmware", "wrong request", "wrong status seq", "invalid reason"):
            with self.subTest(case=case):
                app = self.start_move()
                app.rx_count = 1
                app.rx_bytes = 0
                app.first_byte_time = 0.0
                app.warned_no_frame = False
                app.raw_label = Widget()
                app.on_status = app.update_distance_panel
                seq = app.distance_seq
                status = bytearray(95)
                flags = gui.FLAG_RELATIVE | gui.FLAG_REL_DEVIATION
                status[12:14] = flags.to_bytes(2, "little")
                status[14:16] = seq.to_bytes(2, "little")
                status[46] = 6
                status[93:95] = seq.to_bytes(2, "little")
                if case != "old firmware":
                    req_seq = seq - 1 if case == "wrong request" else seq
                    reason = 0 if case == "invalid reason" else 5
                    detail = gui.REL_FAULT_PAYLOAD.pack(req_seq, 1, reason, 180, -21, 43)
                    diagnostic = frame(gui.MSG_REL_FAULT, 65535, detail)
                    app.ser.pending = diagnostic[:11]
                    app.read_serial()
                    app.ser.pending = diagnostic[11:]
                    app.read_serial()
                    self.assertTrue(app.distance_running)
                app.ser.pending = frame(gui.MSG_CHASSIS_STATUS,
                                        1 if case == "wrong status seq" else 0, status)
                app.read_serial()
                self.assertFalse(app.distance_running)
                self.assertIn("距离运动终止：位移或航向偏差过大", app.logs[-3 if case == "matched" else -2])
                self.assertEqual(app.ser.frames[-1][8:21], bytes(13))
                diagnostics = [line for line in app.logs if line.startswith("定距超差 #")]
                if case == "matched":
                    self.assertEqual(len(diagnostics), 1)
                    self.assertIn("平移落点未通过转向前验收", diagnostics[0])
                    self.assertIn("纵向 +18.0 mm，横向 -2.1 mm，航向 +0.43°", diagnostics[0])
                else:
                    self.assertFalse(diagnostics)


if __name__ == "__main__":
    unittest.main(verbosity=2)
