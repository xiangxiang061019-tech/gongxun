"""Linux-only validation after colcon. Hardware-free even on a configured host."""

from pathlib import Path
import json
import os
import platform
import subprocess
import sys
import tempfile


def write(file, data):
    file.write_text(json.dumps(data, ensure_ascii=False, indent=2) + "\n", "utf8")
    print(file.name, data, flush=True)


def installed():
    from rclpy.serialization import serialize_message, deserialize_message
    from r1_base.topics import TOPICS, record, channel
    import importlib

    root = Path(__file__).resolve().parents[1]
    src = root / "03ros2_ws/src"
    count = 0
    for name in ("r1_vision", "r1_base", "r1_mission", "r1_ui"):
        base = Path(importlib.import_module(name).__file__).resolve().parent
        assert base.is_relative_to(root / "03ros2_ws/install"), base
        for p in (src / name / name).rglob("*"):
            if p.suffix not in {".py", ".css", ".svg", ".js", ".html"}:
                continue
            assert (base / p.relative_to(src / name / name)).read_bytes() == p.read_bytes(), p
            count += 1
    for name in TOPICS:
        kind, _, _ = channel(name)
        assert type(deserialize_message(serialize_message(kind()), kind)) is kind
        assert isinstance(json.dumps(record(kind())), str)
    return dict(
        platform=platform.machine(),
        python=platform.python_version(),
        cdr=len(TOPICS),
        identical_assets=count,
    )


def native(report):
    import cv2
    import numpy as np
    import onset_replay as replay
    from r1_vision.wrist_frames import WindowFrames
    from r1_mission.field_sdf import FieldSDF
    from r1_mission.field_layout import default_layout
    from r1_mission.toppra import plan

    f = FieldSDF(default_layout())
    assert f.sample(1200, 580, np.pi / 2).distance == 60.0
    legs = plan(f, 1, 0.95)
    assert len(legs) == 8
    report.update(cv2=cv2.__version__, numpy=np.__version__, segments=[len(x.segments) for x in legs])
    cases = []
    assert replay.decoder().handle
    target = np.empty((720, 1280, 3), np.uint8)
    for cid, z in [(1, 40.0), (5, 89.98), (6, 40.0)]:
        s = replay.fixture(37, cid, 1, z)
        jpeg = s.jpeg(0, z + 18)
        bgr = replay.decode(jpeg, target)
        assert bgr is target
        difference = float(cv2.norm(bgr, cv2.imdecode(jpeg, cv2.IMREAD_COLOR), cv2.NORM_INF))
        tracker = replay.camera(s, z)
        delta = tracker.sample(bgr)
        chord = tracker.chord(bgr)
        assert (
            delta is not None
            and chord is not None
            and max(map(abs, delta)) < 0.001
            and abs(chord) < 0.001
        )
        model = replay.camera(s, z)
        stream = WindowFrames(model, model.window())
        stream.offer((jpeg.tobytes(), 1, 2, "soe"))
        with stream.latest() as view:
            x, y = view.origin
            h, w = view.bgr.shape[:2]
            error = float(cv2.norm(view.bgr, bgr[y : y + h, x : x + w], cv2.NORM_INF))
            assert error == 0 and model.sample(view.bgr) == delta and model.chord(view.bgr) == chord
            assert tracker.support == model.support and tracker.chords == model.chords
        stream.close()
        cases.append(
            dict(
                ident=cid,
                z=z,
                support=tracker.support,
                chords=tracker.chords,
                delta=delta,
                chord=chord,
                turbo_opencv_max_difference=difference,
                window_error=error,
                window_rect=stream.rect,
            )
        )
    return dict(**report, native=cases)


def exercise(folder, work):
    import cv2
    import camera_checks
    import deployment_checks
    import vision_checks

    cv2.setNumThreads(1)
    report = installed()
    fb = work / "screen"
    fb.mkdir()
    env = dict(os.environ, R1_XVFB_DIR=str(fb), ROS_HOME=str(work / "ros"))
    assert env["ROS_LOCALHOST_ONLY"] == "1"
    subprocess.run(
        [
            "xvfb-run",
            "-a",
            "-s",
            f"-screen 0 1024x600x24 -nolisten tcp -fbdir {fb}",
            sys.executable,
            "-B",
            str(Path(__file__).with_name("humble_smoke.py")),
            str(folder),
        ],
        check=True,
        env=env,
        timeout=240,
    )
    write(folder / "camera.json", camera_checks.run())
    write(folder / "rollback.json", deployment_checks.rehearsal(work / "system"))
    write(folder / "vision.json", vision_checks.run(folder))
    write(folder / "native.json", native(report))
    from native import compile_to
    import humble_entry

    compile_to(work / "gate", ("gate",))
    write(folder / "entry.json", humble_entry.run(work / "entry"))
    import patch31_checks

    write(folder / "patch31_linux.json", patch31_checks.installed(work / "patch31"))


if __name__ == "__main__":
    if not __debug__ or not sys.platform.startswith("linux"):
        raise RuntimeError("Requires Linux with Python assertions")
    with tempfile.TemporaryDirectory(prefix="rk-humble-", dir="/tmp") as tmp:
        os.environ.update(R1_CONFIG_HOME=tmp + "/config", R1_RUNTIME_DIR=tmp + "/runtime")
        exercise(Path(sys.argv[1]).resolve(strict=True), Path(tmp))
