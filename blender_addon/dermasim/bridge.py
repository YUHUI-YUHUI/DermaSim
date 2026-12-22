"""Zero-copy ctypes bridge to the C++17 DermaSim XPBD skin solver."""

from __future__ import annotations

import ctypes
import os
import platform
from pathlib import Path
from typing import Optional

import numpy as np


class DermaConfig(ctypes.Structure):
    _fields_ = [
        ("stretchCompliance", ctypes.c_float),
        ("areaCompliance", ctypes.c_float),
        ("bendingCompliance", ctypes.c_float),
        ("normalAttachCompliance", ctypes.c_float),
        ("tangentSlideCompliance", ctypes.c_float),
        ("damping", ctypes.c_float),
        ("substeps", ctypes.c_uint32),
        ("solverIterations", ctypes.c_uint32),
        ("threadCount", ctypes.c_uint32),
        ("strainScale", ctypes.c_float),
    ]


class DermaPinchHandle(ctypes.Structure):
    _fields_ = [
        ("pos", ctypes.c_float * 3),
        ("restPos", ctypes.c_float * 3),
        ("radius", ctypes.c_float),
        ("stiffness", ctypes.c_float),
        ("active", ctypes.c_int32),
    ]


class DermaCapsule(ctypes.Structure):
    _fields_ = [
        ("p0", ctypes.c_float * 3),
        ("p1", ctypes.c_float * 3),
        ("radius", ctypes.c_float),
    ]


class DermaStats(ctypes.Structure):
    _fields_ = [
        ("lastStepMs", ctypes.c_double),
        ("vertexCount", ctypes.c_uint32),
        ("edgeCount", ctypes.c_uint32),
        ("triangleCount", ctypes.c_uint32),
        ("bendingCount", ctypes.c_uint32),
        ("edgeColorGroups", ctypes.c_uint32),
        ("triColorGroups", ctypes.c_uint32),
        ("bendColorGroups", ctypes.c_uint32),
        ("maxStretch", ctypes.c_float),
        ("maxCompression", ctypes.c_float),
        ("maxSlide", ctypes.c_float),
    ]


def _default_lib_name() -> str:
    sys_name = platform.system()
    if sys_name == "Darwin":
        return "libdermasim.dylib"
    if sys_name == "Windows":
        return "dermasim.dll"
    return "libdermasim.so"


def load_library(explicit_path: Optional[str] = None) -> ctypes.CDLL:
    candidates = []
    if explicit_path:
        candidates.append(Path(explicit_path))
    here = Path(__file__).resolve().parent
    lib_name = _default_lib_name()
    candidates.extend([
        here / lib_name,
        here.parent.parent / "build" / lib_name,
    ])
    for path in candidates:
        if path.is_file():
            lib = ctypes.CDLL(str(path))
            _bind_signatures(lib)
            return lib
    raise FileNotFoundError(
        f"Could not find {lib_name}. Checked: {[str(c) for c in candidates]}"
    )


def _bind_signatures(lib: ctypes.CDLL) -> None:
    c_void_p = ctypes.c_void_p
    c_float_p = ctypes.POINTER(ctypes.c_float)
    c_uint32_p = ctypes.POINTER(ctypes.c_uint32)

    lib.derma_default_config.argtypes = []
    lib.derma_default_config.restype = DermaConfig

    lib.derma_create.argtypes = [
        ctypes.c_uint32,
        c_float_p,
        ctypes.c_uint32,
        c_uint32_p,
        c_float_p,
        ctypes.POINTER(DermaConfig),
    ]
    lib.derma_create.restype = c_void_p

    lib.derma_destroy.argtypes = [c_void_p]
    lib.derma_destroy.restype = None

    lib.derma_set_config.argtypes = [c_void_p, ctypes.POINTER(DermaConfig)]
    lib.derma_set_config.restype = None

    lib.derma_reset.argtypes = [c_void_p]
    lib.derma_reset.restype = None

    lib.derma_update_base_positions.argtypes = [c_void_p, c_float_p, ctypes.c_uint32]
    lib.derma_update_base_positions.restype = None

    lib.derma_set_pinch_handles.argtypes = [
        c_void_p,
        ctypes.POINTER(DermaPinchHandle),
        ctypes.c_uint32,
    ]
    lib.derma_set_pinch_handles.restype = None

    lib.derma_set_capsules.argtypes = [
        c_void_p,
        ctypes.POINTER(DermaCapsule),
        ctypes.c_uint32,
    ]
    lib.derma_set_capsules.restype = None

    lib.derma_step.argtypes = [c_void_p, ctypes.c_float]
    lib.derma_step.restype = None

    lib.derma_get_positions_xyz.argtypes = [c_void_p]
    lib.derma_get_positions_xyz.restype = c_float_p

    lib.derma_get_strain_rgba.argtypes = [c_void_p]
    lib.derma_get_strain_rgba.restype = c_float_p

    lib.derma_get_comp_dir_rgba.argtypes = [c_void_p]
    lib.derma_get_comp_dir_rgba.restype = c_float_p

    lib.derma_get_stats.argtypes = [c_void_p]
    lib.derma_get_stats.restype = DermaStats


class NativeSkinSolver:
    """High-level zero-copy Python wrapper around libdermasim."""

    def __init__(
        self,
        rest_positions: np.ndarray,
        triangles: np.ndarray,
        pinned_weights: Optional[np.ndarray] = None,
        config: Optional[DermaConfig] = None,
        lib_path: Optional[str] = None,
    ) -> None:
        self._lib = load_library(lib_path)
        pos = np.ascontiguousarray(rest_positions, dtype=np.float32).reshape(-1, 3)
        tris = np.ascontiguousarray(triangles, dtype=np.uint32).reshape(-1, 3)
        self.num_verts = pos.shape[0]
        self.num_tris = tris.shape[0]

        pin_ptr = None
        if pinned_weights is not None:
            pins = np.ascontiguousarray(pinned_weights, dtype=np.float32).reshape(-1)
            pin_ptr = pins.ctypes.data_as(ctypes.POINTER(ctypes.c_float))

        cfg = config if config is not None else self._lib.derma_default_config()
        self._handle = self._lib.derma_create(
            self.num_verts,
            pos.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            self.num_tris,
            tris.ctypes.data_as(ctypes.POINTER(ctypes.c_uint32)),
            pin_ptr,
            ctypes.byref(cfg),
        )
        if not self._handle:
            raise RuntimeError("derma_create returned NULL")

    def close(self) -> None:
        if getattr(self, "_handle", None):
            self._lib.derma_destroy(self._handle)
            self._handle = None

    def __del__(self) -> None:
        self.close()

    def set_config(self, cfg: DermaConfig) -> None:
        self._lib.derma_set_config(self._handle, ctypes.byref(cfg))

    def reset(self) -> None:
        self._lib.derma_reset(self._handle)

    def update_base_positions(self, base_positions: np.ndarray) -> None:
        arr = np.ascontiguousarray(base_positions, dtype=np.float32).reshape(-1, 3)
        self._lib.derma_update_base_positions(
            self._handle,
            arr.ctypes.data_as(ctypes.POINTER(ctypes.c_float)),
            arr.shape[0],
        )

    def set_pinch_handles(self, handles: list[DermaPinchHandle]) -> None:
        if not handles:
            self._lib.derma_set_pinch_handles(self._handle, None, 0)
            return
        arr = (DermaPinchHandle * len(handles))(*handles)
        self._lib.derma_set_pinch_handles(self._handle, arr, len(handles))

    def set_capsules(self, capsules: list[DermaCapsule]) -> None:
        if not capsules:
            self._lib.derma_set_capsules(self._handle, None, 0)
            return
        arr = (DermaCapsule * len(capsules))(*capsules)
        self._lib.derma_set_capsules(self._handle, arr, len(capsules))

    def step(self, dt: float = 1.0 / 60.0) -> DermaStats:
        self._lib.derma_step(self._handle, ctypes.c_float(dt))
        return self._lib.derma_get_stats(self._handle)

    def positions_view(self) -> np.ndarray:
        ptr = self._lib.derma_get_positions_xyz(self._handle)
        return np.ctypeslib.as_array(ptr, shape=(self.num_verts * 3,))

    def strain_rgba_view(self) -> np.ndarray:
        ptr = self._lib.derma_get_strain_rgba(self._handle)
        return np.ctypeslib.as_array(ptr, shape=(self.num_verts * 4,))

    def comp_dir_rgba_view(self) -> np.ndarray:
        ptr = self._lib.derma_get_comp_dir_rgba(self._handle)
        return np.ctypeslib.as_array(ptr, shape=(self.num_verts * 4,))

    def stats(self) -> DermaStats:
        return self._lib.derma_get_stats(self._handle)
