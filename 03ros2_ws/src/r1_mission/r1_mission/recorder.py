"""Flight logs. Camera and motion threads only reference immutable data in memory."""

from __future__ import annotations

from collections import deque
from datetime import datetime, timezone
from functools import wraps
import json
import logging
import os
from pathlib import Path
import queue
import re
import sys
import tempfile
import threading
import time
from .spline import STAGES

KINDS = ("drive", "axes", "wait", "grip")
_NS = 1_000_000_000
_PATTERN = re.compile(r"run_([0-9]{1,21})")
DEFAULT = Path.home() / ".local/share/r1_runs"


def recorded(category):
    def decorate(fn):
        @wraps(fn)
        def wrapper(self, *args, **kwargs):
            log = getattr(self, "recorder", None)
            if log is None:
                return fn(self, *args, **kwargs)
            begin = log.clock()
            try:
                return fn(self, *args, **kwargs)
            finally:
                log.interval(category, begin, log.clock())

        return wrapper

    return decorate


def _union(intervals):
    end = total = 0
    for a, b in sorted(intervals):
        total += max(0, b - max(end, a))
        end = max(b, end)
    return total


def _stage(name, begin, end, spans, events, *, last=False):
    # Clip intervals at stage boundaries, including a fold accepted before
    # the chassis starts and completed during the following drive.
    all_spans = []
    lengths = {}
    for kind in KINDS:
        pieces = [
            (max(begin, a), min(end, b)) for k, a, b in spans if k == kind and a < end and b > begin
        ]
        all_spans.extend(pieces)
        lengths[kind + "_s"] = _union(pieces)
    union = _union(all_spans)
    lengths.update(
        overlap_s=sum(lengths.values()) - union, total_s=end - begin, other_s=end - begin - union
    )
    grouped = {}
    for stamp, tag, row in events:
        if begin <= stamp < end or (last and stamp == end):
            grouped.setdefault(tag, []).append(row)
    table = grouped.pop("table", [])
    counts = {
        tag: sum(item["action"] == tag for item in table)
        for tag in (
            "window",
            "onset",
            "same_hover",
            "skip",
            "trim",
            "picked",
            "arrival_motion",
            "lead",
        )
    }
    return dict(
        stage=name,
        **{k: round(v / _NS, 6) for k, v in lengths.items()},
        windows=counts["window"],
        onsets=counts["onset"],
        table_counts=counts,
        table=table,
        **grouped,
    )


def summarize(job):
    envelope, start, end, bounds, spans, events = job
    stages = []
    for i, (name, at) in enumerate(bounds):
        until = bounds[i + 1][1] if i + 1 < len(bounds) else end
        stages.append(_stage(name, at, until, spans, events, last=i == len(bounds) - 1))
    totals = {
        k: round(sum(s[k] for s in stages), 6)
        for k in ("drive_s", "axes_s", "wait_s", "grip_s", "overlap_s", "other_s", "total_s")
    }
    return dict(
        **envelope,
        stages=stages,
        totals=totals,
        slowest=max(stages, key=lambda s: s["total_s"])["stage"],
    )


class Run:
    def __init__(self, writer, route, origin, *, clock=time.monotonic_ns):
        self.writer, self.clock, self.origin = writer, clock, origin
        self._lock = threading.Lock()
        self.id = time.time_ns()
        self.run_id = None
        self.route = route
        self.bounds = [(STAGES[0], origin)]
        self.spans = deque(maxlen=4096)
        self.events = deque(maxlen=2048)
        self.lost = 0
        self.closed = False

    def stage(self, name):
        with self._lock:
            if self.closed or name == self.bounds[-1][0]:
                return
            now = self.clock()
            self.bounds.append((name, now))
            data = self._snapshot(now, "running", "")
        self.writer.submit(data, None)

    def interval(self, category, begin, end):
        if end <= begin:
            return
        with self._lock:
            if not self.closed:
                self.lost += int(len(self.spans) == self.spans.maxlen)
                self.spans.append((category, begin, end))

    def event(self, kind, **values):
        with self._lock:
            if not self.closed:
                self.lost += int(len(self.events) == self.events.maxlen)
                self.events.append((self.clock(), kind, values))

    def finish(self, ok, detail, frame=None):
        with self._lock:
            if self.closed:
                return
            self.closed = True
            data = self._snapshot(
                self.clock(), "finished" if ok else "aborted", str(detail)[:512]
            )
        self.writer.submit(data, None if ok else frame)

    def _snapshot(self, end, status, detail):
        payload = dict(
            schema="r1.run.1",
            id=str(self.id),
            run_id=self.run_id,
            route=self.route,
            status=status,
            detail=detail,
            lost=self.lost,
        )
        return (
            payload,
            self.origin,
            end,
            tuple(self.bounds),
            tuple(self.spans),
            tuple(self.events),
        )


def _atomic(path, data):
    name = None
    try:
        with tempfile.NamedTemporaryFile(dir=path.parent, prefix=".r1-", delete=False) as fp:
            name = fp.name
            fp.write(data)
            fp.flush()
            os.fsync(fp.fileno())
        os.replace(name, path)
    finally:
        if name:
            Path(name).unlink(missing_ok=True)


class Writer:
    """One bounded, low-priority disk queue per mission service."""

    def __init__(self, root=None):
        self.root = Path(root or os.environ.get("R1_RUNS_HOME") or DEFAULT)
        self.tasks = queue.Queue(maxsize=128)
        self.thread = None
        self.error = ""
        self.dropped = 0
        self.stopping = threading.Event()

    def open(self):
        if self.thread is None:
            self.thread = threading.Thread(target=self._serve, daemon=True, name="r1-log")
            self.thread.start()

    def submit(self, data, frame):
        try:
            self.open()
            # Leave room for final summaries when a disk stalls.
            if data[0]["status"] == "running" and self.tasks.qsize() >= 96:
                self.dropped += 1
                return
            self.tasks.put_nowait((data, frame))
        except (queue.Full, RuntimeError) as exc:
            self.dropped += 1
            self.error = str(exc) or "复盘写入队列已满"

    def _serve(self):
        if sys.platform == "linux":
            try:
                os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 10)
            except (OSError, AttributeError):
                pass
        while not self.stopping.is_set() or not self.tasks.empty():
            try:
                data, frame = self.tasks.get(timeout=0.15)
            except queue.Empty:
                continue
            try:
                self._write(data, frame)
            except Exception as exc:
                self.error = str(exc)
                logging.getLogger(__name__).exception("比赛复盘写入失败")
            finally:
                frame = None
                self.tasks.task_done()

    def _write(self, data, frame):
        result = summarize(data)
        key = result["id"]
        result["started_utc"] = datetime.fromtimestamp(int(key) / _NS, timezone.utc).isoformat()
        folder = self.root / ("run_" + key)
        if folder.is_symlink() or self.root.is_symlink():
            raise ValueError("复盘目录不能是链接")
        folder.mkdir(parents=True, exist_ok=True, mode=0o700)
        result["jpeg"] = False
        if frame is not None:
            jpeg, stamp = frame
            if (
                isinstance(jpeg, bytes)
                and jpeg[:2] == b"\xff\xd8"
                and len(jpeg) <= 10 * 1024 * 1024
            ):
                try:
                    _atomic(folder / "last.jpg", jpeg)
                    result.update(jpeg=True, exposure_ns=stamp)
                except OSError as exc:
                    result["jpeg_error"] = str(exc)
        raw = json.dumps(result, ensure_ascii=False, allow_nan=False, indent=2).encode("utf-8")
        _atomic(folder / "summary.json", raw)
        # Only prune our own known files under an identified run, never an
        # arbitrary directory or a user-supplied tree.
        for old, _ in list(self._list())[30:]:
            if {p.name for p in old.iterdir()} <= {"summary.json", "last.jpg"}:
                (old / "last.jpg").unlink(missing_ok=True)
                (old / "summary.json").unlink(missing_ok=True)
                old.rmdir()

    def _list(self):
        if not self.root.is_dir() or self.root.is_symlink():
            return
        names = [p for p in self.root.iterdir() if _PATTERN.fullmatch(p.name)]
        for folder in sorted(names, key=lambda p: int(p.name[4:]), reverse=True):
            path = folder / "summary.json"
            try:
                if (
                    folder.is_symlink()
                    or not folder.is_dir()
                    or path.is_symlink()
                    or not path.is_file()
                    or path.stat().st_size > 1_500_000
                ):
                    continue
                doc = json.loads(path.read_bytes())
                if (
                    isinstance(doc, dict)
                    and doc.get("schema") == "r1.run.1"
                    and doc.get("id") == folder.name[4:]
                    and isinstance(doc.get("stages"), list)
                ):
                    yield folder, doc
            except (ValueError, OSError):
                continue

    def recent(self):
        rows = []
        for _, doc in self._list():
            rows.append(doc)
            if len(rows) >= 30:
                break
        return dict(runs=rows, record_error=self.error, dropped=self.dropped)

    def image(self, key):
        if not re.fullmatch(r"[0-9]{1,21}", key):
            return None
        for folder, doc in self._list():
            if doc.get("jpeg") and doc["id"] == key:
                p = folder / "last.jpg"
                try:
                    if p.is_file() and not p.is_symlink() and p.stat().st_size <= 10 * 1024 * 1024:
                        return p.read_bytes()
                except OSError:
                    return None
        return None

    def close(self):
        self.stopping.set()
        if self.thread:
            self.thread.join(3.0)
