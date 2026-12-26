#!/usr/bin/env python3
"""ROS2 bridge between Nav2/teleop and the 02Lower RK serial protocol."""

from __future__ import annotations

import math
import os
import threading
import time

try:
    import fcntl
    import termios
except ImportError:  # Windows-only unit tests; runtime target is Linux.
    fcntl = None
    termios = None

import rclpy
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from std_msgs.msg import Bool, String
from r1_interfaces.msg import SegmentCommand, SegmentStatus
from .segment_link import SegmentSession, upload_frames, parse_report
from std_srvs.srv import Trigger
import serial
from tf2_ros import TransformBroadcaster

from .conversions import (
    Pose2D,
    Twist2D,
    clamp,
    odom_delta_to_body_velocity,
    ops_pose_to_odom,
    ops_velocity_dt,
)
from .rk_protocol import (
    MSG_ARM_STATUS,
    MSG_CHASSIS_STATUS,
    MSG_DIAG_STATUS,
    MSG_GRIPPER_CAL_STATUS,
    MSG_GRIPPER_STATUS,
    MSG_NAV_STATUS,
    MSG_SEGMENT_STATUS,
    NAV_CMD_ACK,
    NAV_CMD_STOP,
    MSG_OPS_TEXT,
    NAV_STATE_DONE,
    NAV_STATE_ERROR,
    NAV_STATE_IDLE,
    NAV_STATE_READY,
    NAV_STATE_RUNNING,
    ChassisStatus,
    FrameParser,
    NavStatus,
    OpsPose,
    build_arm_command_frame,
    build_nav_align_frame,
    build_nav_begin_frame,
    build_nav_commit_frame,
    build_nav_data_frame,
    build_nav_start_frame,
    build_nav_stop_frame,
    build_ops_command_frame,
    build_service_reset_frame,
    build_velocity_frame,
    crc16_ccitt,
    encode_nav_route,
    parse_chassis_status,
    parse_nav_status,
    parse_ops_pose_text,
)
from .serial_tx import SerialTx
from r1_interfaces.srv import (
    ArmCommand,
    MotorDebug,
    MoveToPose,
    OpsCommand,
    RotateToYaw,
    SetMotionEnabled,
)


class R1Base(Node):
    """Own /dev/ttyS7 and expose OPS odometry plus /cmd_vel."""

    def __init__(self, *, parameter_overrides=None) -> None:
        super().__init__(
            "r1_base", parameter_overrides=parameter_overrides
        )
        self._declare_parameters()
        self._load_parameters()

        self._serial = None
        self._parser = FrameParser()
        self._next_open_at = 0.0
        self._last_status: ChassisStatus | None = None
        self._last_status_at = 0.0
        self._last_status_seq: int | None = None
        self._last_pose: Pose2D | None = None
        self._last_pose_at = 0.0
        self._odom_sample = None
        self._last_ops_text_at = 0.0
        self._last_ops_sequence: int | None = None
        self._ops_pose_frames = 0
        self._ops_status_frames = 0
        self._invalid_ops_text_frames = 0
        self._previous_pose: Pose2D | None = None
        self._previous_pose_at = 0.0
        self._previous_pose_sequence: int | None = None
        self._twist = Twist2D(0.0, 0.0, 0.0)
        self._command = (Twist(), float("-inf"))
        self._tx = SerialTx()
        self._tx_errors = 0
        self._serial_empty_reads = 0
        self._blocked_serial_owners: list[int] = []
        self._write_lock = threading.Lock()
        self._nav_status: NavStatus | None = None
        self._nav_status_at = 0.0
        self._nav_status_event = threading.Event()
        self._rotate_lock = threading.Lock()
        self._nav_busy = False
        self._segment_session = None
        self._next_route_id_value = 1
        self._io_group = ReentrantCallbackGroup()
        self._serial_group = MutuallyExclusiveCallbackGroup()
        self._segment_pub = self.create_publisher(SegmentStatus, "/r1/base/segment_status", 10)
        self.create_subscription(SegmentCommand, "/r1/base/segments", self._on_segments, 10,
                                 callback_group=self._serial_group)

        self._odom_pub = self.create_publisher(Odometry, self.odom_topic, 20)
        self._diagnostics_pub = self.create_publisher(
            DiagnosticArray, "/diagnostics", 10
        )
        self._tf_broadcaster = TransformBroadcaster(self)
        self._arm_status_pub = self.create_publisher(
            String, "/r1/lower/arm_status", 10
        )
        self._gripper_status_pub = self.create_publisher(
            String, "/r1/lower/gripper_status", 10
        )
        self._gripper_cal_status_pub = self.create_publisher(
            String, "/r1/lower/gripper_cal_status", 10
        )
        self._diag_status_pub = self.create_publisher(
            String, "/r1/lower/diag_status", 10
        )
        self._ops_encoder_raw_pub = self.create_publisher(
            String, "/r1/base/ops_encoder_raw", 20
        )
        self._pose_valid_pub = self.create_publisher(
            Bool, "/r1/base/pose_valid", 10
        )
        self.create_subscription(
            Twist, self.cmd_vel_topic, self._on_cmd_vel, 1
        )
        self.create_service(
            SetMotionEnabled,
            "/r1/base/set_motion_enabled",
            self._set_motion_enabled,
            callback_group=self._io_group,
        )
        self.create_service(
            RotateToYaw,
            "/r1/base/rotate_to_yaw",
            self._rotate_to_yaw,
            callback_group=self._io_group,
        )
        self.create_service(
            MoveToPose,
            "/r1/base/move_to_pose",
            self._move_to_pose,
            callback_group=self._io_group,
        )
        self.create_service(
            ArmCommand, "/r1/base/arm_command", self._arm_command
        )
        self.create_service(
            OpsCommand, "/r1/base/ops_command", self._ops_command
        )
        self.create_service(
            MotorDebug, "/r1/base/motor_debug", self._motor_debug
        )
        self.create_service(
            Trigger, "/r1/base/service_reset", self._service_reset
        )
        self.create_service(
            Trigger,
            "/r1/base/emergency_stop",
            self._emergency_stop,
        )

        self.create_timer(
            1.0 / self.serial_rate_hz,
            self._serial_cycle,
            callback_group=self._serial_group,
        )
        self.create_timer(1.0 / self.odom_rate_hz, self._publish_odometry)
        self.create_timer(
            1.0 / self.diagnostics_rate_hz, self._publish_diagnostics
        )
        self._try_open_serial()

    def _declare_parameters(self) -> None:
        self.declare_parameter("serial_port", "/dev/ttyS7")
        self.declare_parameter("baud_rate", 460800)
        self.declare_parameter("serial_exclusive", True)
        self.declare_parameter("refuse_other_serial_owners", True)

        self.declare_parameter("odom_topic", "/odom")
        self.declare_parameter("cmd_vel_topic", "/cmd_vel")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")

        self.declare_parameter("serial_rate_hz", 50.0)
        self.declare_parameter("odom_rate_hz", 50.0)
        self.declare_parameter("diagnostics_rate_hz", 1.0)
        self.declare_parameter("reopen_delay_s", 2.0)

        self.declare_parameter("status_timeout_s", 0.5)
        self.declare_parameter("cmd_timeout_s", 0.25)
        self.declare_parameter("pose_timeout_s", 0.5)
        self.declare_parameter("maximum_pose_dt_s", 0.5)
        self.declare_parameter("ops_text_timeout_s", 0.2)
        self.declare_parameter("twist_filter_alpha", 0.35)

        self.declare_parameter("ops_x_sign", 1.0)
        self.declare_parameter("ops_y_sign", 1.0)
        self.declare_parameter("ops_yaw_sign", 1.0)
        self.declare_parameter("ops_yaw_offset_deg", 90.0)
        self.declare_parameter("odom_x_offset_m", 0.0)
        self.declare_parameter("odom_y_offset_m", 0.0)

        self.declare_parameter("command_y_sign", 1.0)
        self.declare_parameter("command_yaw_sign", -1.0)
        self.declare_parameter("max_vx_m_s", 0.5)
        self.declare_parameter("max_vy_m_s", 0.5)
        self.declare_parameter("max_wz_rad_s", 1.57)
        self.declare_parameter("safety_stop_mask", 0x15)
        self.declare_parameter("require_ops_ready", True)
        self.declare_parameter("motion_enabled", True)
        self.declare_parameter("allow_debug_commands", True)

        self.declare_parameter("pose_xy_variance", 0.0004)
        self.declare_parameter("pose_yaw_variance", 0.0009)
        self.declare_parameter("twist_variance", 0.01)

    def _load_parameters(self) -> None:
        p = self.get_parameter
        self.serial_port = str(p("serial_port").value)
        self.baud_rate = int(p("baud_rate").value)
        self.serial_exclusive = bool(p("serial_exclusive").value)
        self.refuse_other_serial_owners = bool(
            p("refuse_other_serial_owners").value
        )
        self.odom_topic = str(p("odom_topic").value)
        self.cmd_vel_topic = str(p("cmd_vel_topic").value)
        self.odom_frame = str(p("odom_frame").value)
        self.base_frame = str(p("base_frame").value)

        self.serial_rate_hz = float(p("serial_rate_hz").value)
        self.odom_rate_hz = float(p("odom_rate_hz").value)
        self.diagnostics_rate_hz = float(p("diagnostics_rate_hz").value)
        self.reopen_delay_s = float(p("reopen_delay_s").value)

        self.status_timeout_s = float(p("status_timeout_s").value)
        self.cmd_timeout_s = float(p("cmd_timeout_s").value)
        self.pose_timeout_s = float(p("pose_timeout_s").value)
        self.maximum_pose_dt_s = float(p("maximum_pose_dt_s").value)
        self.ops_text_timeout_s = float(
            p("ops_text_timeout_s").value
        )
        self.twist_filter_alpha = float(p("twist_filter_alpha").value)

        self.ops_x_sign = float(p("ops_x_sign").value)
        self.ops_y_sign = float(p("ops_y_sign").value)
        self.ops_yaw_sign = float(p("ops_yaw_sign").value)
        self.ops_yaw_offset_deg = float(p("ops_yaw_offset_deg").value)
        self.odom_x_offset_m = float(p("odom_x_offset_m").value)
        self.odom_y_offset_m = float(p("odom_y_offset_m").value)

        self.command_y_sign = float(p("command_y_sign").value)
        self.command_yaw_sign = float(p("command_yaw_sign").value)
        self.max_vx_m_s = float(p("max_vx_m_s").value)
        self.max_vy_m_s = float(p("max_vy_m_s").value)
        self.max_wz_rad_s = float(p("max_wz_rad_s").value)
        self.safety_stop_mask = int(p("safety_stop_mask").value)
        self.require_ops_ready = bool(p("require_ops_ready").value)
        self.motion_enabled = bool(p("motion_enabled").value)
        self.allow_debug_commands = bool(
            p("allow_debug_commands").value
        )

        self.pose_xy_variance = float(p("pose_xy_variance").value)
        self.pose_yaw_variance = float(p("pose_yaw_variance").value)
        self.twist_variance = float(p("twist_variance").value)

    def _try_open_serial(self) -> None:
        now = time.monotonic()
        if self._serial is not None or now < self._next_open_at:
            return
        if self.refuse_other_serial_owners:
            owners = self._serial_owners()
            self._blocked_serial_owners = owners
            if owners:
                self._next_open_at = now + self.reopen_delay_s
                self.get_logger().error(
                    f"refusing {self.serial_port}; owned by PIDs {owners}"
                )
                return
        port = None
        try:
            kwargs = {
                "port": self.serial_port,
                "baudrate": self.baud_rate,
                "timeout": 0.0,
                "write_timeout": 0.0,
            }
            if self.serial_exclusive:
                kwargs["exclusive"] = True
            port = serial.Serial(**kwargs)
            # Linux's advisory flock used by pyserial is cooperative. Mark
            # the tty exclusive as well so later non-cooperating opens fail.
            if fcntl is not None and termios is not None:
                fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
            if os.name == "posix":
                os.set_blocking(port.fileno(), False)
            self._parser = FrameParser()
            with self._write_lock:
                self._command = (Twist(), float("-inf"))
                self._last_status = None
                self._tx.put_stop(build_velocity_frame(0, 0, 0, 0, False))
                self._serial = port
            self.get_logger().info(
                f"opened {self.serial_port} at {self.baud_rate} baud"
            )
        except (OSError, serial.SerialException) as exc:
            if port is not None:
                port.close()
            self._next_open_at = now + self.reopen_delay_s
            self.get_logger().error(
                f"cannot open {self.serial_port}; another serial owner may exist: {exc}"
            )

    def _serial_owners(self) -> list[int]:
        """Find processes that already hold this serial device.

        pyserial's ``exclusive`` lock is cooperative and cannot detect clients
        that opened the tty without using flock.
        """
        target = os.path.realpath(self.serial_port)
        own_pid = os.getpid()
        owners: list[int] = []
        try:
            process_names = os.listdir("/proc")
        except OSError:
            return owners
        for name in process_names:
            if not name.isdigit():
                continue
            pid = int(name)
            if pid == own_pid:
                continue
            fd_dir = f"/proc/{pid}/fd"
            try:
                descriptors = os.listdir(fd_dir)
            except (FileNotFoundError, PermissionError):
                continue
            for descriptor in descriptors:
                try:
                    linked = os.readlink(
                        os.path.join(fd_dir, descriptor)
                    )
                except (FileNotFoundError, PermissionError):
                    continue
                if linked == self.serial_port or linked == target:
                    owners.append(pid)
                    break
        return sorted(set(owners))

    def _close_serial(self) -> None:
        with self._write_lock:
            self._finish_segments("底盘串口已断开")
            port, self._serial = self._serial, None
            self._command = (Twist(), float("-inf"))
            self._tx.reset()
        if port is not None:
            try:
                port.close()
            except (OSError, serial.SerialException):
                pass
        self._next_open_at = time.monotonic() + self.reopen_delay_s

    def _write_velocity(
        self, vx_mm_s: int, vy_mm_s: int, yaw_mdeg_s: int, enabled: bool
    ) -> None:
        frame = build_velocity_frame(0, vx_mm_s, vy_mm_s, yaw_mdeg_s, enabled)
        with self._write_lock:
            if self._serial is None:
                return
            if not enabled:
                self._tx.put_stop(frame)
            elif self.motion_enabled:
                self._tx.put_velocity(frame, time.monotonic() + self.cmd_timeout_s)

    def _flush_serial_tx(self) -> None:
        port = self._serial
        if port is None:
            return
        try:
            if os.name == "posix":
                fd = port.fileno()

                def write(data):
                    return os.write(fd, data)
            else:
                write = port.write
            with self._write_lock:
                # Cap the number of writes so RX and ROS callbacks stay responsive.
                for _ in range(4):
                    if not self._tx.pump(write, time.monotonic()):
                        break
                    if self._segment_session:
                        self._segment_session.transmitted(self._tx.last_frame)
        except serial.SerialTimeoutException:
            self._tx.would_block += 1
        except (OSError, serial.SerialException) as exc:
            self._tx_errors += 1
            self.get_logger().error(f"RK serial write failed: {exc}")
            self._close_serial()

    def _send_debug_frame(self, frame: bytes) -> tuple[bool, str]:
        if not self.allow_debug_commands:
            return False, "debug commands are disabled"
        with self._write_lock:
            if self._segment_session is not None:
                return False, "运动段执行中"
            if self._serial is None:
                return False, "lower-controller serial is not open"
            if not self._tx.put_request(frame):
                return False, "serial transmit queue is full"
        return True, "frame queued"

    def _set_motion_enabled(
        self,
        request: SetMotionEnabled.Request,
        response: SetMotionEnabled.Response,
    ) -> SetMotionEnabled.Response:
        enabled = bool(request.enabled)
        blocker = self._motion_inhibit_reason(time.monotonic()) if enabled else ""
        if blocker:
            response.success = False
            response.enabled = self.motion_enabled
            response.message = blocker
            return response
        with self._write_lock:
            if not enabled or not self.motion_enabled:
                self._command = (Twist(), float("-inf"))
            self.motion_enabled = enabled
            if not enabled:
                self._finish_segments("运动已禁用")
            if not enabled and self._serial is not None:
                self._tx.put_stop(build_velocity_frame(0, 0, 0, 0, False))
        response.success = True
        response.enabled = self.motion_enabled
        response.message = "motion enabled" if enabled else "motion disabled"
        return response

    def _arm_command(
        self, request: ArmCommand.Request, response: ArmCommand.Response
    ) -> ArmCommand.Response:
        try:
            frame = build_arm_command_frame(
                0,
                request.op,
                request.axis,
                request.target_cmm,
                request.speed,
                request.accel,
                request.goal,
            )
            response.success, response.message = self._send_debug_frame(frame)
        except (ValueError, OverflowError) as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _ops_command(
        self, request: OpsCommand.Request, response: OpsCommand.Response
    ) -> OpsCommand.Response:
        try:
            frame = build_ops_command_frame(
                0, request.command.strip()
            )
            response.success, response.message = self._send_debug_frame(frame)
        except (ValueError, UnicodeEncodeError) as exc:
            response.success = False
            response.message = str(exc)
        return response

    def _motor_debug(
        self, request: MotorDebug.Request, response: MotorDebug.Response
    ) -> MotorDebug.Response:
        def send(op: int, axis: int, target: int):
            frame = build_arm_command_frame(
                0, op, axis, target
            )
            return self._send_debug_frame(frame)

        if request.action == "wheel":
            if request.wheel not in range(4):
                response.success = False
                response.message = "wheel must be in 0..3"
                return response
            response.success, response.message = send(
                16, int(request.wheel), int(request.rpm) * 10
            )
        elif request.action == "all":
            response.success, response.message = send(
                17, 0, int(request.rpm) * 10
            )
        elif request.action == "reinit":
            response.success, response.message = send(15, 0, 0)
        elif request.action == "clear":
            response.success, response.message = send(19, 0, 0)
        elif request.action == "position_scale":
            response.success, response.message = send(
                18, 0, round(float(request.position_scale) * 1000.0)
            )
        else:
            response.success = False
            response.message = "unknown motor debug action"
        return response

    def _service_reset(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        frame = build_service_reset_frame(0)
        response.success, response.message = self._send_debug_frame(frame)
        return response

    def _emergency_stop(
        self, _request: Trigger.Request, response: Trigger.Response
    ) -> Trigger.Response:
        with self._write_lock:
            self._finish_segments("急停")
            self.motion_enabled = False
            self._command = (Twist(), float("-inf"))
            response.success = self._serial is not None
            if response.success:
                self._tx.put_stop(
                    build_velocity_frame(0, 0, 0, 0, False, True), emergency=True
                )
        response.message = (
            "emergency stop queued"
            if response.success
            else "lower-controller serial is not open"
        )
        return response

    def _status_fresh(self, now: float) -> bool:
        return (
            self._last_status is not None
            and now - self._last_status_at <= self.status_timeout_s
        )

    def _pose_fresh(self, now: float) -> bool:
        return bool(
            self._last_pose is not None
            and now - self._last_pose_at <= self.pose_timeout_s
        )

    def _hardware_stop_reported(self) -> bool:
        status = self._last_status
        return bool(status is not None and (
            status.emergency_stop
            or status.safety_flags & (self.safety_stop_mask | 0x20 | 0x80)
        ))

    def _motion_inhibit_reason(self, now: float) -> str:
        """Readiness for starting a task or a precision manoeuvre."""
        if self._serial is None:
            return "下位机串口未连接"
        if self._hardware_stop_reported():
            return "下位机处于急停或安全故障"
        if not self._status_fresh(now):
            return "未收到新鲜的下位机状态"
        if self.require_ops_ready and not self._ops_pose_ready(now):
            return "OPS 定位未就绪"
        if not self._last_status.motor_ready:
            return "下位机电机未就绪"
        return ""

    def _ops_pose_ready(self, now: float) -> bool:
        if not self._pose_fresh(now):
            return False
        return not self.require_ops_ready or (
            self._status_fresh(now)
            and self._last_status.ops_ready
            and self._last_status.ops_pose_valid
        )

    def _motion_allowed(self, now: float) -> bool:
        return self.motion_enabled and not self._motion_inhibit_reason(now)

    def _serial_cycle(self) -> None:
        if self._serial is None:
            self._try_open_serial()
            return

        try:
            waiting = min(self._serial.in_waiting, 4096)
            if waiting:
                frames = self._parser.feed(self._serial.read(waiting))
                latest_ops_pose: OpsPose | None = None
                for message_type, payload, sequence in frames:
                    if message_type == MSG_CHASSIS_STATUS:
                        self._handle_status(payload, sequence)
                    elif message_type == MSG_OPS_TEXT:
                        parsed = self._handle_ops_text(payload, apply_pose=False)
                        if parsed is not None:
                            latest_ops_pose = parsed
                    elif message_type == MSG_ARM_STATUS:
                        self._arm_status_pub.publish(
                            String(data=payload.hex())
                        )
                    elif message_type == MSG_GRIPPER_STATUS:
                        self._gripper_status_pub.publish(
                            String(data=payload.hex())
                        )
                    elif message_type == MSG_GRIPPER_CAL_STATUS:
                        self._gripper_cal_status_pub.publish(
                            String(data=payload.hex())
                        )
                    elif message_type == MSG_DIAG_STATUS:
                        self._diag_status_pub.publish(
                            String(data=payload.hex())
                        )
                    elif message_type == MSG_SEGMENT_STATUS:
                        self._segment_report(payload)
                    elif message_type == MSG_NAV_STATUS:
                        self._handle_nav_status(payload)
                    elif message_type == NAV_CMD_ACK:
                        with self._write_lock:
                            session = self._segment_session
                            if session and (code := session.rejection(payload)):
                                self._finish_segments(error=code)
                        self.get_logger().info(
                            f"NAV ACK {payload.hex()}"
                        )
                if latest_ops_pose is not None:
                    now = time.monotonic()
                    self._apply_ops_pose(
                        latest_ops_pose.x_mm,
                        latest_ops_pose.y_mm,
                        latest_ops_pose.yaw_deg,
                        now,
                        sequence=latest_ops_pose.sequence,
                    )
        except serial.SerialException as exc:
            # pyserial may raise when in_waiting changed between the readiness
            # check and read(). This is a recoverable zero-byte read, not a
            # disconnected controller. Keep the tty open and process the next
            # cycle; command timeout still stops motion if reads stay dead.
            if "returned no data" in str(exc):
                self._serial_empty_reads += 1
            else:
                self.get_logger().error(f"RK serial read failed: {exc}")
                self._close_serial()
                return
        except OSError as exc:
            self.get_logger().error(f"RK serial read failed: {exc}")
            self._close_serial()
            return

        self._stream_motion(time.monotonic())
        self._flush_serial_tx()

    def _finish_segments(self, detail="", *, error=0):
        """Caller holds _write_lock. A STOP also invalidates unsent parts and pulses."""
        session = getattr(self, "_segment_session", None)
        if session is None:
            return
        self._segment_session = None
        self._command = (Twist(), float("-inf"))
        if self._serial is not None:
            self._tx.put_stop(build_velocity_frame(0, 0, 0, 0, False))
        self._nav_busy = False
        if detail or error:
            self._segment_pub.publish(SegmentStatus(
                token=session.token, state=SegmentStatus.ERROR, error=error, detail=detail))

    def _on_segments(self, req):
        now = time.monotonic()
        with self._write_lock:
            session = self._segment_session
            if req.action == SegmentCommand.CANCEL:
                if session and session.token == req.token:
                    self._finish_segments("任务取消")
                return
            if not 0 <= time.monotonic_ns() - req.sent_ns <= 180_000_000:
                return
            if req.action == SegmentCommand.UPLOAD:
                if session and session.token == req.token:
                    return
                blocker = self._motion_inhibit_reason(now)
                if self._nav_busy or not self.motion_enabled:
                    blocker = "底盘忙或运动已禁用"
                if not blocker and not self._last_status.safe_stopped:
                    blocker = "底盘尚未确认静止"
                if not blocker:
                    try:
                        frames = upload_frames(req, self)
                    except (ValueError, OverflowError) as exc:
                        blocker = str(exc)
                    else:
                        if len(self._tx.requests)+len(frames) > self._tx.capacity:
                            blocker = "运动段发送队列已满"
                if blocker:
                    self._segment_pub.publish(SegmentStatus(
                        token=req.token, state=SegmentStatus.ERROR, detail=blocker))
                    return
                self._segment_session = SegmentSession(req, now)
                self._nav_busy = True
                self._tx.velocity = None
                self._command = (Twist(), float("-inf"))
                for frame in frames:
                    self._tx.put_request(frame)
            elif session:
                frame = session.control(req, now)
                if frame and not self._tx.put_request(frame):
                    self._finish_segments("运动段控制队列已满")

    def _segment_report(self, payload):
        msg = parse_report(payload, SegmentStatus)
        with self._write_lock:
            session = self._segment_session
            if msg is None or session is None or not session.report(msg):
                return
            if msg.state in (msg.DONE, msg.STOPPED, msg.ERROR):
                self._finish_segments()
            self._segment_pub.publish(msg)

    def _stream_motion(self, now: float) -> None:
        """Stream the newest command and let 02Lower own hardware readiness."""
        with self._write_lock:
            session = getattr(self, "_segment_session", None)
            if session is not None:
                blocked = self._motion_inhibit_reason(now)
                if blocked or not self.motion_enabled or now-session.last_request > .18:
                    self._finish_segments(blocked or ("底盘运动已禁用" if not self.motion_enabled
                        else f"运动段心跳中断，距上次请求 {(now-session.last_request)*1000:.0f} ms"))
                return
            if self._nav_busy or self._serial is None:
                return
            command, received_at = self._command
            expires_at = received_at + self.cmd_timeout_s
            if (
                not self.motion_enabled
                or now >= expires_at
                or self._hardware_stop_reported()
                or not all(math.isfinite(value) for value in (
                    command.linear.x, command.linear.y, command.angular.z
                ))
            ):
                self._tx.put_stop(build_velocity_frame(0, 0, 0, 0, False))
                return
            vx = clamp(command.linear.x, self.max_vx_m_s)
            vy = clamp(clamp(command.linear.y, self.max_vy_m_s) * self.command_y_sign, .60)
            wz = clamp(command.angular.z, self.max_wz_rad_s) * self.command_yaw_sign
            frame = build_velocity_frame(
                0, round(vx * 1000), round(vy * 1000), round(math.degrees(wz) * 1000), True
            )
            self._tx.put_velocity(frame, expires_at)

    def _handle_nav_status(self, payload: bytes) -> None:
        status = parse_nav_status(payload)
        if status is None:
            return
        self._nav_status = status
        self._nav_status_at = time.monotonic()
        self._nav_status_event.set()
        if self._nav_busy:
            self.get_logger().info(
                "NAV DBG "
                f"state={status.state} err={status.error} "
                f"x={status.x_mm} y={status.y_mm} "
                f"yaw={status.yaw_deg:.1f} "
                f"idx={status.index}/{status.count}"
            )

    def _send_nav_frame(self, frame: bytes) -> bool:
        with self._write_lock:
            if self._serial is None:
                return False
            if frame[3] == NAV_CMD_STOP:
                self._tx.put_stop(frame)
                return True
            return self.motion_enabled and self._tx.put_request(frame)

    def _wait_nav_status(self, predicate, timeout_s: float) -> NavStatus | None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            if not self.motion_enabled or self._hardware_stop_reported():
                return None
            status = self._nav_status
            if status is not None and predicate(status):
                return status
            self._nav_status_event.wait(0.05)
            self._nav_status_event.clear()
        status = self._nav_status
        if status is not None and predicate(status):
            return status
        return None

    def _nav_wait_reset(self) -> None:
        time.sleep(0.10)
        self._nav_status = None
        self._nav_status_event.clear()

    def _next_route_id(self) -> int:
        route_id = self._next_route_id_value
        self._next_route_id_value = (route_id % 0xFFFF) + 1
        return route_id

    def _rotate_to_yaw(
        self, request: RotateToYaw.Request, response: RotateToYaw.Response
    ) -> RotateToYaw.Response:
        with self._write_lock:
            if self._nav_busy or not self.motion_enabled:
                response.success = False
                response.message = "底盘忙或运动已禁用"
                return response
            self._nav_busy = True
        try:
            return self._rotate_to_yaw_locked(request, response)
        finally:
            with self._write_lock:
                if self._serial is not None:
                    self._tx.put_stop(build_velocity_frame(0, 0, 0, 0, False))
                self._nav_busy = False

    def _rotate_to_yaw_locked(
        self, request: RotateToYaw.Request, response: RotateToYaw.Response
    ) -> RotateToYaw.Response:
        with self._rotate_lock:
            now = time.monotonic()
            blocker = self._motion_inhibit_reason(now)
            if blocker:
                response.success = False
                response.message = blocker
                return response
            if self._last_pose is None:
                response.success = False
                response.message = "OPS pose unavailable"
                return response
            initial_x = float(self._last_pose.x)
            initial_y = float(self._last_pose.y)
            current = float(self._last_pose.yaw)
            target = float(request.target_yaw_rad)
            response.final_yaw_rad = current
            error = math.atan2(
                math.sin(target - current), math.cos(target - current)
            )
            if abs(error) < math.radians(0.5):
                response.success = True
                response.message = "already aligned"
                return response
            timeout_s = float(request.timeout_s)
            if not math.isfinite(timeout_s) or timeout_s <= 0.0:
                timeout_s = 12.0
            timeout_s = max(3.0, min(20.0, timeout_s))

            self._command = (Twist(), float("-inf"))
            self._write_velocity(0, 0, 0, False)
            time.sleep(0.35)

            x_mm = 1200
            y_mm = 1200
            current_deg = math.degrees(math.atan2(
                math.sin(current), math.cos(current)
            ))
            target_deg = math.degrees(math.atan2(
                math.sin(target), math.cos(target)
            ))
            if abs(math.atan2(
                math.sin(math.radians(target_deg - current_deg)),
                math.cos(math.radians(target_deg - current_deg)),
            )) < math.radians(0.05):
                response.success = True
                response.message = "already aligned"
                return response

            aligned = None
            for _ in range(2):
                if not self._send_nav_frame(build_nav_align_frame(
                    0, x_mm, y_mm, current_deg
                )):
                    response.success = False
                    response.message = "failed to send NAV align"
                    return response
                self._nav_wait_reset()
                aligned = self._wait_nav_status(
                    lambda status: status.state == NAV_STATE_IDLE
                    and status.pose_valid
                    and abs(((status.yaw_deg - current_deg + 180.0) % 360.0) - 180.0) < 2.0,
                    1.0,
                )
                if aligned is not None:
                    break
                time.sleep(0.2)
            if aligned is None:
                response.success = False
                response.message = "NAV align timeout"
                return response

            route_id = self._next_route_id()
            points = [
                (x_mm, y_mm, current_deg, 0, True, False),
                (x_mm, y_mm, target_deg, 0, True, False),
            ]
            payload = encode_nav_route(points)
            route_crc = crc16_ccitt(payload)
            for frame in (
                build_nav_begin_frame(
                    0, route_id, len(points), route_crc
                ),
                build_nav_data_frame(
                    0, route_id, 0, payload
                ),
                build_nav_commit_frame(0, route_id),
            ):
                if not self._send_nav_frame(frame):
                    response.success = False
                    response.message = "failed to send NAV route"
                    return response
                time.sleep(0.06)
            self._nav_wait_reset()
            ready = self._wait_nav_status(
                lambda status: status.state == NAV_STATE_READY
                and status.route_id == route_id
                and status.count == len(points),
                2.0,
            )
            if ready is None:
                self.get_logger().warn(
                    f"NAV route not ready: {self._nav_status}"
                )
                self._send_nav_frame(build_nav_stop_frame(
                    0
                ))
                response.success = False
                response.message = "NAV route not ready"
                return response
            if not self._send_nav_frame(build_nav_start_frame(
                0, route_id
            )):
                response.success = False
                response.message = "failed to send NAV start"
                return response
            self._nav_wait_reset()
            started = self._wait_nav_status(
                lambda status: status.route_id == route_id
                and status.count == len(points)
                and status.state in (
                    NAV_STATE_RUNNING, NAV_STATE_DONE, NAV_STATE_ERROR
                ),
                2.0,
            )
            if started is None:
                self._send_nav_frame(build_nav_stop_frame(
                    0
                ))
                response.success = False
                response.message = "NAV start not observed"
                return response
            if started.state == NAV_STATE_ERROR:
                response.success = False
                response.message = f"NAV rotate error {started.error}"
                return response
            if started.state == NAV_STATE_RUNNING:
                result = self._wait_nav_status(
                    lambda status: status.route_id == route_id
                    and status.count == len(points)
                    and status.state in (
                        NAV_STATE_DONE, NAV_STATE_ERROR
                    ),
                    timeout_s,
                )
            else:
                result = started
            if result is None:
                self._send_nav_frame(build_nav_stop_frame(
                    0
                ))
                response.success = False
                response.message = (
                    f"NAV rotate timeout after {timeout_s:.1f}s"
                )
                return response
            if result.state == NAV_STATE_ERROR:
                response.success = False
                response.message = f"NAV rotate error {result.error}"
                return response
            time.sleep(0.15)
            actual = self._last_pose
            if actual is not None:
                actual_error = math.atan2(
                    math.sin(target - actual.yaw),
                    math.cos(target - actual.yaw),
                )
                drift = math.hypot(actual.x - initial_x, actual.y - initial_y)
                if abs(actual_error) > math.radians(4.0) or drift > 0.03:
                    response.success = False
                    response.message = (
                        "NAV yaw verification failed: "
                        f"actual {math.degrees(actual.yaw):.1f} deg, "
                        f"drift {drift * 1000.0:.0f} mm"
                    )
                    return response
                response.final_yaw_rad = actual.yaw
            else:
                response.final_yaw_rad = math.radians(result.yaw_deg)
            response.success = True
            response.message = "rotated by NAV yaw controller"
            return response

    def _move_to_pose(
        self, request: MoveToPose.Request, response: MoveToPose.Response
    ) -> MoveToPose.Response:
        with self._write_lock:
            if self._nav_busy or not self.motion_enabled:
                response.success = False
                response.message = "底盘忙或运动已禁用"
                return response
            self._nav_busy = True
        try:
            return self._move_to_pose_locked(request, response)
        finally:
            with self._write_lock:
                if self._serial is not None:
                    self._tx.put_stop(build_velocity_frame(0, 0, 0, 0, False))
                self._nav_busy = False

    def _move_to_pose_locked(
        self, request: MoveToPose.Request, response: MoveToPose.Response
    ) -> MoveToPose.Response:
        with self._rotate_lock:
            now = time.monotonic()
            blocker = self._motion_inhibit_reason(now)
            if blocker:
                response.success = False
                response.message = blocker
                return response
            if self._last_pose is None:
                response.success = False
                response.message = "OPS pose unavailable"
                return response
            target_x = float(request.target_x)
            target_y = float(request.target_y)
            target_yaw = float(request.target_yaw_rad)
            current = self._last_pose
            response.final_x = current.x
            response.final_y = current.y
            response.final_yaw_rad = current.yaw
            initial_error = math.hypot(
                target_x - current.x, target_y - current.y
            )
            initial_yaw = math.atan2(
                math.sin(target_yaw - current.yaw),
                math.cos(target_yaw - current.yaw),
            )
            if initial_error < 0.004 and abs(initial_yaw) < math.radians(0.4):
                response.success = True
                response.message = "already at pose"
                return response
            if initial_error > 0.25 or abs(initial_yaw) > math.radians(30.0):
                response.success = False
                response.message = (
                    "target too far for precision approach: "
                    f"{initial_error * 1000.0:.0f} mm, "
                    f"{math.degrees(initial_yaw):.1f} deg"
                )
                return response
            timeout_s = float(request.timeout_s)
            if not math.isfinite(timeout_s) or timeout_s <= 0.0:
                timeout_s = 10.0
            timeout_s = max(4.0, min(20.0, timeout_s))

            self._command = (Twist(), float("-inf"))
            self._write_velocity(0, 0, 0, False)
            time.sleep(0.20)
            deadline = time.monotonic() + timeout_s
            settle = 0
            while time.monotonic() < deadline:
                pose = self._last_pose
                now = time.monotonic()
                if pose is None or not self._pose_fresh(now) or (
                    not self.motion_enabled or self._hardware_stop_reported()
                ):
                    self._write_velocity(0, 0, 0, False)
                    response.success = False
                    response.message = "precision move stopped: pose or motion unavailable"
                    return response
                dx = target_x - pose.x
                dy = target_y - pose.y
                yaw_error = math.atan2(
                    math.sin(target_yaw - pose.yaw),
                    math.cos(target_yaw - pose.yaw),
                )
                distance = math.hypot(dx, dy)
                if distance < 0.004 and abs(yaw_error) < math.radians(0.4):
                    settle += 1
                    self._write_velocity(0, 0, 0, False)
                    if settle >= 10:
                        response.success = True
                        response.message = "moved by OPS position PID"
                        response.final_x = pose.x
                        response.final_y = pose.y
                        response.final_yaw_rad = pose.yaw
                        time.sleep(0.15)
                        return response
                    time.sleep(0.02)
                    continue
                settle = 0
                c = math.cos(pose.yaw)
                s = math.sin(pose.yaw)
                forward = c * dx + s * dy
                left = -s * dx + c * dy
                vx = max(-0.08, min(0.08, 2.0 * forward))
                left_command = max(-0.08, min(0.08, 2.0 * left))
                if abs(forward) > 0.01 and abs(vx) < 0.01:
                    vx = math.copysign(0.01, forward)
                if abs(left) > 0.01 and abs(left_command) < 0.01:
                    left_command = math.copysign(0.01, left)
                # Lower controller uses +vy = right; field left must be negated.
                vy = -left_command
                wz = max(-0.40, min(0.40, 1.5 * yaw_error))
                self._write_velocity(
                    round(vx * 1000.0),
                    round(vy * 1000.0),
                    round(wz * 180.0 / math.pi * 1000.0),
                    True,
                )
                time.sleep(0.02)
            self._write_velocity(0, 0, 0, False)
            time.sleep(0.20)
            response.success = False
            response.message = f"OPS position PID timeout after {timeout_s:.1f}s"
            if self._last_pose is not None:
                response.final_x = self._last_pose.x
                response.final_y = self._last_pose.y
                response.final_yaw_rad = self._last_pose.yaw
            return response

    def _handle_status(
        self, payload: bytes, status_sequence: int
    ) -> None:
        status = parse_chassis_status(payload)
        if status is None:
            return
        now = time.monotonic()
        self._last_status = status
        self._last_status_at = now
        self._last_status_seq = status_sequence

        # Prefer the fresh 0x03 text stream. The 0x81 frame remains a
        # lower-rate fallback when OPS text is unavailable.
        if now - self._last_ops_text_at <= self.ops_text_timeout_s:
            return
        if status.x_mm is None or status.y_mm is None or status.yaw_mdeg is None:
            return
        if not status.ops_pose_valid:
            return
        if self.require_ops_ready and not status.ops_ready:
            return

        self._apply_ops_pose(
            float(status.x_mm),
            float(status.y_mm),
            status.yaw_mdeg / 1000.0,
            now,
        )

    def _handle_ops_text(
        self, payload: bytes, *, apply_pose: bool = True
    ) -> OpsPose | None:
        text = payload.decode("ascii", "ignore")
        if payload.startswith(b"E9,"):
            if len(payload) == 93 and payload.isascii():
                self._ops_encoder_raw_pub.publish(String(data=payload.decode("ascii")))
            return None
        if text.startswith("STATE="):
            self._ops_status_frames += 1
            return None
        if not text.startswith("X="):
            return None
        pose = parse_ops_pose_text(payload)
        if pose is None:
            self._invalid_ops_text_frames += 1
            return None
        self._ops_pose_frames += 1
        if apply_pose:
            now = time.monotonic()
            self._apply_ops_pose(
                pose.x_mm,
                pose.y_mm,
                pose.yaw_deg,
                now,
                sequence=pose.sequence,
            )
        return pose

    def _apply_ops_pose(
        self,
        x_mm: float,
        y_mm: float,
        yaw_ops_deg: float,
        now: float,
        *,
        sequence: int | None = None,
    ) -> None:
        if sequence is not None and not 0 <= sequence <= 0xFFFFFFFF:
            return
        pose = ops_pose_to_odom(
            x_mm,
            y_mm,
            round(yaw_ops_deg * 1000.0),
            x_sign=self.ops_x_sign,
            y_sign=self.ops_y_sign,
            yaw_sign=self.ops_yaw_sign,
            yaw_offset_deg=self.ops_yaw_offset_deg,
            x_offset_m=self.odom_x_offset_m,
            y_offset_m=self.odom_y_offset_m,
            swap_xy=True,
        )
        # Reject duplicates even after a timeout. A frozen counter cannot
        # keep /odom fresh. A sustained gap can establish a new boot epoch.
        raw_dt = None
        if self._previous_pose is not None:
            previous = self._previous_pose_sequence
            receipt_dt = now - self._previous_pose_at
            if receipt_dt <= 0. or (sequence is not None and sequence == previous):
                return
            if receipt_dt <= self.maximum_pose_dt_s:
                raw_dt = ops_velocity_dt(receipt_dt, previous, sequence)
                if not 0. < raw_dt <= self.maximum_pose_dt_s:
                    return
        if raw_dt is None:
            self._twist = Twist2D(0., 0., 0.)
        else:
            raw_twist = odom_delta_to_body_velocity(self._previous_pose, pose, raw_dt)
            # Keep the last compressed pair for post-run diagnostics, even
            # when a slower diagnostic timer misses the affected sample.
            if (sequence is not None and previous is not None
                    and raw_dt - receipt_dt > .030001):
                self._last_ops_burst = (previous, sequence, round(receipt_dt * 1000., 3),
                                        round(raw_dt * 1000., 3))
            alpha = max(0., min(1., self.twist_filter_alpha))
            self._twist = Twist2D(
                alpha * clamp(raw_twist.vx, 2.5) + (1.-alpha) * self._twist.vx,
                alpha * clamp(raw_twist.vy, 2.5) + (1.-alpha) * self._twist.vy,
                alpha * clamp(raw_twist.wz, 6.0) + (1.-alpha) * self._twist.wz,
            )
        if sequence is not None:
            self._last_ops_text_at = now
            self._last_ops_sequence = sequence
        self._ops_derivative_dt = raw_dt
        self._previous_pose = pose
        self._previous_pose_at = now
        self._previous_pose_sequence = sequence
        self._last_pose = pose
        self._last_pose_at = now
        # The serial and odometry timers run independently. Keep one immutable
        # sample across repeated publications, including its receipt time.
        self._odom_sample = (pose, self._twist, self.get_clock().now().to_msg())

    def _publish_odometry(self) -> None:
        now_mono = time.monotonic()
        pose_fresh = self._pose_fresh(now_mono)
        stamp = self.get_clock().now().to_msg()
        # Keep odom->base_link present during a lower-controller cold start
        # so Nav2 can configure. /r1/base/pose_valid still requires fresh OPS.
        sample = self._odom_sample
        pose, twist, measured_at = sample or (Pose2D(0., 0., 0.), Twist2D(0., 0., 0.), stamp)
        if not pose_fresh:
            twist = Twist2D(0., 0., 0.)

        message = Odometry()
        message.header.stamp = measured_at
        message.header.frame_id = self.odom_frame
        message.child_frame_id = self.base_frame
        message.pose.pose.position.x = pose.x
        message.pose.pose.position.y = pose.y
        message.pose.pose.orientation.z = math.sin(pose.yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(pose.yaw / 2.0)
        message.twist.twist.linear.x = twist.vx
        message.twist.twist.linear.y = twist.vy
        message.twist.twist.angular.z = twist.wz

        message.pose.covariance[0] = self.pose_xy_variance
        message.pose.covariance[7] = self.pose_xy_variance
        message.pose.covariance[35] = self.pose_yaw_variance
        message.twist.covariance[0] = self.twist_variance
        message.twist.covariance[7] = self.twist_variance
        message.twist.covariance[35] = self.twist_variance
        self._odom_pub.publish(message)

        transform = TransformStamped()
        transform.header.frame_id = self.odom_frame
        transform.header.stamp = stamp
        transform.child_frame_id = self.base_frame
        transform.transform.translation.x = pose.x
        transform.transform.translation.y = pose.y
        transform.transform.rotation = message.pose.pose.orientation
        self._tf_broadcaster.sendTransform(transform)

    def _on_cmd_vel(self, message: Twist) -> None:
        with self._write_lock:
            if self._serial is not None and self.motion_enabled and not self._nav_busy:
                self._command = (message, time.monotonic())

    def _publish_diagnostics(self) -> None:
        now = time.monotonic()
        status = self._last_status
        diagnostic = DiagnosticStatus()
        diagnostic.name = "r1_base"
        diagnostic.hardware_id = self.serial_port
        level = DiagnosticStatus.OK

        if self._serial is None:
            level = DiagnosticStatus.ERROR
            diagnostic.message = "serial port is not open"
        elif not self._status_fresh(now):
            level = DiagnosticStatus.ERROR
            diagnostic.message = "lower-controller status timeout"
        elif status is not None and status.emergency_stop:
            level = DiagnosticStatus.ERROR
            diagnostic.message = "lower controller emergency stop"
        elif status is not None and not status.motor_ready:
            level = DiagnosticStatus.WARN
            diagnostic.message = "motors are not ready"
        elif status is not None and not status.ops_ready:
            level = DiagnosticStatus.WARN
            diagnostic.message = "OPS pose is not ready"
        else:
            diagnostic.message = "ready"
        diagnostic.level = level
        pose_valid = self._ops_pose_ready(now)
        blocker = self._motion_inhibit_reason(now)

        values = {
            "serial_connected": self._serial is not None,
            "blocked_by_pids": ",".join(
                str(pid) for pid in self._blocked_serial_owners
            ),
            "status_age_s": (
                f"{now - self._last_status_at:.3f}"
                if status is not None
                else "never"
            ),
            "status_sequence": self._last_status_seq,
            "tx_sequence": self._tx.last_sent,
            "tx_errors": self._tx_errors,
            "short_writes": self._tx.short_writes,
            "tx_queue_drops": self._tx.drops,
            "tx_would_block": self._tx.would_block,
            "serial_empty_reads": self._serial_empty_reads,
            "protocol_crc_errors": self._parser.crc_errors,
            "protocol_version_errors": self._parser.bad_versions,
            "ops_pose_frames": self._ops_pose_frames,
            "ops_status_frames": self._ops_status_frames,
            "ops_text_invalid": self._invalid_ops_text_frames,
            "ops_sequence": self._last_ops_sequence,
            "ops_derivative_dt_s": getattr(self, "_ops_derivative_dt", None),
            "ops_last_burst": getattr(self, "_last_ops_burst", None),
            "pose_valid": pose_valid,
            "motion_ready": blocker == "",
            "motion_blocker": blocker,
        }
        if status is not None:
            values.update(
                {
                    "lower_uptime_ms": status.uptime_ms,
                    "lower_last_rx_seq": status.last_rx_seq,
                    "lower_valid_frames": status.valid_frames,
                    "lower_bad_frames": status.bad_frames,
                    "lower_rx_overruns": status.rx_overruns,
                    "lower_uart_errors": status.uart_errors,
                    "flags": f"0x{status.flags:04x}",
                    "link_alive": status.link_alive,
                    "motor_ready": status.motor_ready,
                    "emergency_stop": status.emergency_stop,
                    "wheel_rpm": ",".join(map(str, status.wheel_rpm)),
                    "actual_rpm_x10": ",".join(
                        map(str, status.actual_rpm_x10)
                    ),
                    "actual_valid_mask": status.actual_valid_mask,
                    "ops_flags": status.ops_flags,
                    "safety_flags": f"0x{status.safety_flags:02x}",
                    "pose_x_mm": status.x_mm,
                    "pose_y_mm": status.y_mm,
                    "yaw_mdeg": status.yaw_mdeg,
                }
            )
        diagnostic.values = [
            KeyValue(key=key, value=str(value)) for key, value in values.items()
        ]
        array = DiagnosticArray()
        array.header.stamp = self.get_clock().now().to_msg()
        array.status = [diagnostic]
        self._diagnostics_pub.publish(array)
        valid = Bool()
        valid.data = pose_valid
        self._pose_valid_pub.publish(valid)

    def destroy_node(self) -> bool:
        if self._serial is not None:
            self._write_velocity(0, 0, 0, False)
            self._flush_serial_tx()
        self._close_serial()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = R1Base()
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
