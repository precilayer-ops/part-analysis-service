"""Nearest ray-triangle hits, computed by the C library built from raycast.c
(see that file for the build command; the Docker image builds it)."""
import ctypes
import os
import sys

import numpy as np

_NAME = "_raycast.dll" if sys.platform == "win32" else "_raycast.so"
_PATH = os.path.join(os.path.dirname(__file__), _NAME)


def _load():
    if not os.path.isfile(_PATH):
        return None
    lib = ctypes.CDLL(_PATH)
    pd, pi = ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int)
    lib.rc_nearest_hits.argtypes = [pd, ctypes.c_int, pd, pd, ctypes.c_int,
                                    ctypes.c_double, pd, pi]
    lib.rc_nearest_hits.restype = ctypes.c_int
    return lib


_lib = _load()
available = _lib is not None


def nearest_hits(tris, origins, dirs, eps):
    """tris: T x 3 x 3; origins, dirs: R x 3. Returns (distance, triangle
    index) of the nearest hit farther than eps along each ray; inf and -1
    where a ray hits nothing."""
    if _lib is None:
        raise RuntimeError(f"{_NAME} is not built (see featrec/raycast.c)")
    tris = np.ascontiguousarray(tris, dtype=np.float64)
    origins = np.ascontiguousarray(origins, dtype=np.float64)
    dirs = np.ascontiguousarray(dirs, dtype=np.float64)
    dist = np.empty(len(origins))
    tri = np.empty(len(origins), dtype=np.intc)
    pd, pi = ctypes.POINTER(ctypes.c_double), ctypes.POINTER(ctypes.c_int)
    if _lib.rc_nearest_hits(tris.ctypes.data_as(pd), len(tris), origins.ctypes.data_as(pd),
                            dirs.ctypes.data_as(pd), len(origins), eps,
                            dist.ctypes.data_as(pd), tri.ctypes.data_as(pi)) != 0:
        raise MemoryError("ray casting ran out of memory")
    return dist, tri
