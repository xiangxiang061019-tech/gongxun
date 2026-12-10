from __future__ import annotations

from collections.abc import Callable
import time
from typing import Any

from .export import build_route_document
from .route_transfer import (
    ROUTE_CANCEL,
    ROUTE_START,
    ROUTE_STATUS_REQUEST,
    build_route_control_frame,
    encode_frames_for_serial,
    encode_route_frames,
)
from .trajectory_transfer import (
    TRAJ_CANCEL,
    TRAJ_ACK,
    TRAJ_START,
    TRAJ_STATUS_REQUEST,
    TrajectorySample,
    build_trajectory_control_frame,
    encode_trajectory_frames,
)
from .serial_protocol import Frame, decode_frames, encode_frame
from .planner_config import (
    GUI_DEFAULT_BAUDRATE,
    MISSION_DEBUG_QR_APPROACH_POINT_MM,
    MISSION_DEBUG_QR_APPROACH_YAW_DEG,
    MISSION_DEBUG_RAW_APPROACH_POINT_MM,
    MISSION_DEBUG_RAW_APPROACH_YAW_DEG,
    MISSION_DEBUG_ROUGH_APPROACH_POINTS_MM,
    MISSION_DEBUG_ROUGH_APPROACH_YAW_DEG,
    MISSION_DEBUG_STORAGE_APPROACH_POINTS_MM,
    MISSION_DEBUG_STORAGE_APPROACH_YAW_DEG,
    SERIAL_MAX_LOG_LINE_BYTES,
    SERIAL_ROUTE_INTER_FRAME_DELAY_S,
)


class SerialTransport:
    """USART1 bridge for telemetry, route transfer, and mission control."""

    #============================== 串口通信参数 ==============================
    PREVIEW_MESSAGE_TYPE = 0x20  # 固定协议值：路线预览帧类型；不可作为调参修改
    ROUTE_INTER_FRAME_DELAY_S = SERIAL_ROUTE_INTER_FRAME_DELAY_S  # 帧间保护间隔，单位 s；为下位机留出处理时间
    TRAJECTORY_ACK_TIMEOUT_S = 1.0  # TEB 单帧应答等待上限，单位 s；避免未提交会话继续启动
    MAX_RX_PAYLOAD_BYTES = 192  # 固定协议上限，单位 byte；与下位机 USART1 接收缓存一致
    MAX_LOG_LINE_BYTES = SERIAL_MAX_LOG_LINE_BYTES  # 单行日志缓存上限，单位 byte；避免异常输入占满内存

    def __init__(self, port: str, baudrate: int = GUI_DEFAULT_BAUDRATE):
        self.port = port
        self.baudrate = baudrate
        self._serial = None
        self._rx_buffer = bytearray()
        self._frame_callback: Callable[[Frame], None] | None = None
        self._log_callback: Callable[[str], None] | None = None
        self._log_buffer = bytearray()
        self._discard_log_line = False

    @property
    def connected(self) -> bool:
        return self._serial is not None and bool(getattr(self._serial, "is_open", False))

    def set_frame_callback(self, callback: Callable[[Frame], None] | None) -> None:
        self._frame_callback = callback

    def set_log_callback(self, callback: Callable[[str], None] | None) -> None:
        self._log_callback = callback

    def _reset_rx(self) -> None:
        self._rx_buffer.clear()
        self._log_buffer.clear()
        self._discard_log_line = False

    def open(self) -> None:
        try:
            import serial  # type: ignore
        except ImportError as exc:
            raise RuntimeError("串口功能需要安装 pyserial；离线规划不需要它") from exc
        self._serial = serial.Serial(self.port, self.baudrate, timeout=0)
        self._reset_rx()

    def close(self) -> None:
        if self._serial is not None:
            self._serial.close()
        self._serial = None
        self._reset_rx()

    def _receive_text(self, data: bytes) -> None:
        """Join CRLF/UTF-8 across reads without interpreting binary payloads."""
        for byte in data:
            if byte == 10:
                if not self._discard_log_line:
                    try:
                        line = self._log_buffer.rstrip(b"\r").decode("utf-8")
                    except UnicodeDecodeError:
                        line = ""
                    if line and all(c.isprintable() or c == "\t" for c in line):
                        if self._log_callback is not None:
                            self._log_callback(line)
                self._log_buffer.clear()
                self._discard_log_line = False
            elif not self._discard_log_line:
                if len(self._log_buffer) >= self.MAX_LOG_LINE_BYTES:
                    self._log_buffer.clear()
                    self._discard_log_line = True
                else:
                    self._log_buffer.append(byte)

    def send_preview(self, payload: bytes) -> None:
        self._write(encode_frame(self.PREVIEW_MESSAGE_TYPE, payload))

    def send_route(self, result_or_document: Any, *, route_id: int = 1) -> None:
        """Send a complete route transaction without starting execution."""
        document = (
            result_or_document
            if isinstance(result_or_document, dict)
            else build_route_document(result_or_document)
        )
        frames = encode_route_frames(document, route_id=route_id)
        # STM32 USART1 uses a 128-byte DMA buffer and processes bytes from the
        # queue in the 2 ms control task.  Send one frame at a time with a
        # small guard interval; otherwise a complete route can overrun the
        # receive queue before COMMIT is parsed.
        for index, frame in enumerate(frames):
            self._write(encode_frames_for_serial((frame,)))
            if index + 1 < len(frames):
                time.sleep(self.ROUTE_INTER_FRAME_DELAY_S)

    def send_route_start(self, route_id: int) -> None:
        self._send_route_control(ROUTE_START, route_id)

    def send_route_cancel(self, route_id: int) -> None:
        self._send_route_control(ROUTE_CANCEL, route_id)

    def request_route_status(self, route_id: int) -> None:
        self._send_route_control(ROUTE_STATUS_REQUEST, route_id)

    def send_trajectory(self, samples: list[TrajectorySample], *, session_id: int) -> None:
        """Send a TEB trajectory and wait for every lower-controller ACK.

        A rejected CHUNK/COMMIT puts the lower controller's transaction into
        FAULT.  Continuing to write the remaining frames hides the first
        failing boundary and allows a following START to fail for a less
        obvious reason, so each frame is acknowledged before the next one.
        """
        frames = encode_trajectory_frames(samples, session_id=session_id)
        for index, frame in enumerate(frames):
            self._write(encode_frame(frame.message_type, frame.payload))
            self._wait_for_trajectory_ack(frame.message_type, session_id)
            if index + 1 < len(frames):
                time.sleep(self.ROUTE_INTER_FRAME_DELAY_S)

    def send_trajectory_start(self, session_id: int) -> None:
        frame = build_trajectory_control_frame(TRAJ_START, session_id)
        self._write(encode_frame(frame.message_type, frame.payload))
        self._wait_for_trajectory_ack(TRAJ_START, session_id)

    def send_trajectory_cancel(self, session_id: int) -> None:
        self._send_trajectory_control(TRAJ_CANCEL, session_id)

    def request_trajectory_status(self, session_id: int) -> None:
        self._send_trajectory_control(TRAJ_STATUS_REQUEST, session_id)

    def send_pose_base(self, x_mm: float, y_mm: float, yaw_deg: float) -> None:
        """Rebase STM32 localization to the fixed map pose."""
        if not all(isinstance(value, (int, float)) for value in (x_mm, y_mm, yaw_deg)):
            raise ValueError("坐标必须是数字")
        command = f"BASE,{x_mm:g},{y_mm:g},{yaw_deg:g}\r\n".encode("ascii")
        self._write(command)

    def send_area_go(self, area: str, ring: int | None = None) -> None:
        """Navigate to a configured area calibration approach point."""
        area_name = str(area).upper()
        if area_name == "ROUGH":
            if ring not in (1, 2, 3):
                raise ValueError("ROUGH 调试点需要圆环编号 1..3")
            point = MISSION_DEBUG_ROUGH_APPROACH_POINTS_MM[ring - 1]
            yaw_deg = MISSION_DEBUG_ROUGH_APPROACH_YAW_DEG
        elif area_name == "STORAGE":
            if ring not in (1, 2, 3):
                raise ValueError("STORAGE 调试点需要圆环编号 1..3")
            point = MISSION_DEBUG_STORAGE_APPROACH_POINTS_MM[ring - 1]
            yaw_deg = MISSION_DEBUG_STORAGE_APPROACH_YAW_DEG
        elif area_name == "RAW":
            if ring is not None:
                raise ValueError("RAW 调试点不需要圆环编号")
            point = MISSION_DEBUG_RAW_APPROACH_POINT_MM
            yaw_deg = MISSION_DEBUG_RAW_APPROACH_YAW_DEG
        elif area_name == "QR":
            if ring is not None:
                raise ValueError("QR 调试点不需要圆环编号")
            point = MISSION_DEBUG_QR_APPROACH_POINT_MM
            yaw_deg = MISSION_DEBUG_QR_APPROACH_YAW_DEG
        else:
            raise ValueError("未知区域：ROUGH/STORAGE/RAW/QR")
        command = f"AREA,{area_name},{ring if ring is not None else 0},GO,{point[0]:g},{point[1]:g},{yaw_deg:g}\r\n"
        self._write(command.encode("ascii"))

    def send_pose_navigation(self, x_mm: float, y_mm: float, yaw_deg: float) -> None:
        """Send an absolute map navigation command without changing BASE."""
        if not all(isinstance(value, (int, float)) for value in (x_mm, y_mm, yaw_deg)):
            raise ValueError("坐标必须是数字")
        command = f"G,{x_mm:g},{y_mm:g},{yaw_deg:g}\r\n".encode("ascii")
        self._write(command)

    def send_area_ready(self, area: str, ring: int, batch: int = 1) -> None:
        self._send_area_command(
            area, ring, "READY", batch=batch, include_batch=batch != 1
        )

    def send_area_do(self, area: str, ring: int, batch: int = 1) -> None:
        self._send_area_command(area, ring, "DO", batch=batch, include_batch=True)

    def request_pose(self) -> None:
        self._write(b"POSE?\r\n")

    def send_debug_qr_task(self, task_text: str) -> None:
        """Seed one parsed QR task for the area calibration debug flow."""
        if not isinstance(task_text, str) or not task_text:
            raise ValueError("二维码任务必须是非空字符串")
        if any(char in task_text for char in "\r\n"):
            raise ValueError("二维码任务不能包含换行")
        self._write((task_text + "\r\n").encode("ascii"))

    def _send_area_command(
        self, area: str, ring: int, operation: str, *, batch: int, include_batch: bool
    ) -> None:
        area_name = str(area).upper()
        if area_name not in ("ROUGH", "STORAGE"):
            raise ValueError("READY/DO 仅支持 ROUGH 或 STORAGE")
        if ring not in (1, 2, 3) or batch not in (1, 2):
            raise ValueError("圆环编号和批次必须在 1..3、1..2 范围内")
        if include_batch:
            command = f"AREA,{area_name},{ring},{operation},{batch}\r\n"
        else:
            command = f"AREA,{area_name},{ring},{operation}\r\n"
        self._write(command.encode("ascii"))

    def _send_route_control(self, message_type: int, route_id: int) -> None:
        frame = build_route_control_frame(message_type, route_id)
        self._write(encode_frame(frame.message_type, frame.payload))

    def _send_trajectory_control(self, message_type: int, session_id: int) -> None:
        frame = build_trajectory_control_frame(message_type, session_id)
        self._write(encode_frame(frame.message_type, frame.payload))

    def _wait_for_trajectory_ack(self, message_type: int, session_id: int) -> None:
        deadline = time.monotonic() + self.TRAJECTORY_ACK_TIMEOUT_S
        while time.monotonic() < deadline:
            for frame in self.poll():
                if frame.message_type != TRAJ_ACK or len(frame.payload) < 4:
                    continue
                command = frame.payload[0]
                status = frame.payload[1]
                ack_session = int.from_bytes(frame.payload[2:4], "little")
                if command != message_type or ack_session != session_id:
                    continue
                if status != 0:
                    raise RuntimeError(
                        f"TEB command 0x{message_type:02X} rejected "
                        f"(status {status})"
                    )
                return
            time.sleep(0.005)
        raise RuntimeError(
            f"timeout waiting for TEB command 0x{message_type:02X} ACK"
        )

    def _write(self, payload: bytes) -> None:
        if not self.connected:
            raise RuntimeError("串口尚未连接")
        self._serial.write(payload)

    def poll(self) -> list[Frame]:
        if not self.connected:
            return []
        waiting = int(self._serial.in_waiting)
        if waiting:
            self._rx_buffer.extend(self._serial.read(waiting))
        frames = decode_frames(
            self._rx_buffer, text_callback=self._receive_text,
            max_payload_length=self.MAX_RX_PAYLOAD_BYTES,
        )
        if self._frame_callback is not None:
            for frame in frames:
                self._frame_callback(frame)
        return frames
