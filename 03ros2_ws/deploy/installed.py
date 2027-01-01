"""Non-actuating post-colcon checks. Never initialize a node, GUI or device."""

from pathlib import Path
import os
import ctypes
import fcntl
import json

ROOT = Path(__file__).resolve().parents[1]
PREFIX = ROOT / "03ros2_ws/install"


def check():
    import cv2
    import rclpy
    import serial
    import gi
    import cairo
    import numpy
    import zxingcpp
    from ament_index_python.packages import get_package_prefix
    from rclpy.type_support import check_for_type_support
    from r1_interfaces import msg, srv, action
    from r1_base import protocol
    from r1_mission import core
    from r1_mission.field_layout import template, default_layout
    from r1_mission.field_sdf import FieldSDF
    from r1_vision.cap_kernel import library
    from r1_ui import bridge, kiosk_screen

    gi.require_version("Gtk", "3.0")
    gi.require_version("Gdk", "3.0")
    assert rclpy and serial and core and bridge and cairo and kiosk_screen
    assert not any(k in os.environ for k in ("R1_FIELD_LIB", "R1_VISION_LIB"))
    assert ctypes.sizeof(ctypes.c_void_p) == 8 and hasattr(fcntl, "F_OFD_SETLK")
    assert ctypes.CDLL("libturbojpeg.so.0").tjDecompressHeader3
    assert zxingcpp.BarcodeFormat.QRCode and cv2.QRCodeDetector()
    for name in ("r1_interfaces", "r1_base", "r1_vision", "r1_mission", "r1_ui"):
        assert Path(get_package_prefix(name)).resolve() == PREFIX, name
    root = ROOT / "03ros2_ws/src/r1_interfaces"
    for folder, module, types in [("msg", msg, 8), ("srv", srv, 7), ("action", action, 1)]:
        files = list((root / folder).glob("*." + folder))
        assert len(files) == types
        for p in files:
            check_for_type_support(getattr(module, p.stem))
    for name in ("protocol_v2.json", "r1_proto_v2.json"):
        assert (PREFIX / "share/r1_base" / name).read_bytes() == (ROOT / name).read_bytes()
    assert protocol.SPEC == json.loads((ROOT / "r1_proto_v2.json").read_bytes())
    for file in ("lib/r1_mission/core", "lib/r1_ui/console", "lib/r1_ui/kiosk_screen"):
        assert os.access(PREFIX / file, os.X_OK), file
    assert (Path(bridge.__file__).parent / "static/index.html").is_file()
    assert (
        template()["size_mm"] == 2400
        and FieldSDF(default_layout()).sample(2250.0, 150.0, 1.57079632679).distance > 0
    )
    assert library().r1_fit48 and library().r1_read_window
    print("PASS Humble packages, 16 interfaces, programs, protocol, assets and native kernels")
    print("OpenCV", cv2.__version__, "NumPy", numpy.__version__)


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Remove -O")
    check()
