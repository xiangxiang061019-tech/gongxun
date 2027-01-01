"""DDS carries typed telemetry and commands only."""

from __future__ import annotations

TOPICS = {
    "state": ("robot_state", "RobotState"),
    "diag": ("diag_snapshot", "DiagSnapshot"),
    "mission": ("mission_status", "MissionStatus"),
    "progress": ("task_progress", "TaskProgress"),
    "task_code": ("task_code", "TaskCode"),
    "rings": ("vision/rings", "VisionRings"),
    "materials": ("vision/materials", "VisionMaterials"),
    "turntable": ("vision/turntable", "VisionTurntable"),
}


def channel(key):
    import r1_interfaces.msg as msg
    from rclpy.qos import QoSProfile, DurabilityPolicy

    name, symbol = TOPICS[key]
    qos = QoSProfile(depth=1)
    if key in ("task_code", "mission", "progress", "diag"):
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    return getattr(msg, symbol), "/r1/" + name, qos


def record(msg):
    return {
        k: (list(v) if hasattr(v, "tolist") else v)
        for k in msg.get_fields_and_field_types()
        for v in [getattr(msg, k)]
    }


def publish(node, *keys):
    senders = {}
    for key in keys:
        kind, path, qos = channel(key)
        senders[key] = (kind, node.create_publisher(kind, path, qos))

    def emit(key, row):
        kind, pub = senders[key]
        pub.publish(kind(**row))

    return emit
