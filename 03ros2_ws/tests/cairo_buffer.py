"""Offscreen driver for the same Cairo operations used by the GTK drawing area."""

import ctypes as C
import ctypes.util
import os
from pathlib import Path
import numpy as np


class Canvas:
    def __init__(self, w, h):
        self.buf = np.zeros((h, w, 4), np.uint8)
        self.has_gtk = False
        try:
            import cairo
        except ImportError:
            self.surface = CContext(self.buf)
            self.ctx = self.surface
            self.engine = "libcairo"
        else:
            self.surface = cairo.ImageSurface.create_for_data(self.buf, cairo.FORMAT_RGB24, w, h, w * 4)
            self.ctx = cairo.Context(self.surface)
            self.engine = "pycairo"

    def flush(self):
        self.surface.flush()
        return self.buf[:, :, :3]

    def close(self):
        self.surface.finish()


class CContext:
    """ABI bridge for host verification without PyGObject."""

    def __init__(self, buf):
        dll = os.environ.get("R1_TEST_CAIRO_LIB") or C.util.find_library("cairo")
        if os.name == "nt":
            directory = Path(os.environ["ProgramFiles"]) / "Tesseract-OCR"
            if not dll and (directory / "libcairo-2.dll").is_file():
                dll = str(directory / "libcairo-2.dll")
            if dll and Path(dll).is_absolute():
                self.directory = os.add_dll_directory(str(Path(dll).parent))
        if not dll:
            raise RuntimeError("离屏大屏检查需要 pycairo 或 libcairo")
        self.lib = C.CDLL(dll)
        p, d, i, b = C.c_void_p, C.c_double, C.c_int, C.c_char_p

        def fn(name, result, *params):
            routine = getattr(self.lib, "cairo_" + name)
            routine.argtypes = params
            routine.restype = result
            return routine

        h, w = buf.shape[:2]
        self.surface = fn("image_surface_create_for_data", p, p, i, i, i, i)(
            buf.ctypes.data, 1, w, h, w * 4
        )
        self.ptr = fn("create", p, p)(self.surface)
        self.destroy = fn("destroy", None, p)
        self.end = fn("surface_destroy", None, p)
        self._flush = fn("surface_flush", None, p)
        self.status = fn("status", i, p)

        def wrap(f):
            return lambda *args: f(self.ptr, *args)

        for name, count in [
            ("set_source_rgb", 3),
            ("new_sub_path", 0),
            ("arc", 5),
            ("close_path", 0),
            ("rectangle", 4),
            ("fill", 0),
            ("move_to", 2),
            ("line_to", 2),
            ("set_line_width", 1),
            ("stroke", 0),
            ("set_font_size", 1),
            ("new_path", 0),
        ]:
            setattr(self, name, wrap(fn(name, None, p, *([d] * count))))
        self._select = fn("select_font_face", None, p, b, i, i)
        self._text = fn("show_text", None, p, b)
        self._measure = fn("text_extents", None, p, b, p)

    def flush(self):
        self._flush(self.surface)
        assert self.status(self.ptr) == 0

    def finish(self):
        self.destroy(self.ptr)
        self.end(self.surface)

    def text_extents(self, text):
        values = (C.c_double * 6)()
        self._measure(self.ptr, text.encode(), values)
        return tuple(values)

    def show_text(self, text):
        self._text(self.ptr, text.encode())

    def select_font_face(self, family, slant, weight):
        if os.name == "nt":
            family = "Microsoft YaHei"
        self._select(self.ptr, family.encode(), slant, weight)
