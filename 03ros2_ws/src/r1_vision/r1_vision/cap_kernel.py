"""ctypes binding to the installed, process-local BGR kernels."""

import ctypes as C
from functools import lru_cache
import os
from pathlib import Path


@lru_cache(None)
def library():
    f = os.environ.get("R1_VISION_LIB")
    if not f:
        f = next(Path(__file__).parent.glob("_vision*.so"), None)
    if not f:
        raise RuntimeError("Vision kernels missing. Run build.bash or deploy/native.py")
    return C.CDLL(str(Path(f).resolve()))


def load():
    func = library().r1_fit48
    func.argtypes = [C.c_void_p, C.c_void_p, C.c_double, C.POINTER(C.c_double)]
    func.restype = C.c_int
    return func
