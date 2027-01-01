"""In-process camera owners. No image topic is created."""

from .camera import Camera
from r1_base.topics import publish


class VisionNode:
    def __init__(self, node):
        from .turntable_detect import prepare

        prepare()
        self.emit = publish(node, "task_code", "rings", "materials", "turntable")
        self.cameras = {name: Camera(name) for name in ("main", "qr")}
