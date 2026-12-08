"""MotrixSim in-process ros2_control helpers (ctypes over libmotrix_ros2_control)."""

from __future__ import annotations

import ctypes
import os
from ctypes import POINTER, c_char_p, c_double, c_int, c_void_p
from pathlib import Path


def _load_library():
    env = os.environ.get("MOTRIX_R2C_LIB", "").strip()
    candidates = []
    if env:
        candidates.append(Path(env))
    # Typical ament layout after sourcing install/setup.bash
    for prefix in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if not prefix:
            continue
        root = Path(prefix)
        candidates.extend(
            [
                root / "lib" / "libmotrix_ros2_control.so",
                root / "lib" / "motrix_ros2_control" / "libmotrix_ros2_control.so",
            ]
        )
    here = Path(__file__).resolve()
    candidates.append(here.parents[3] / "lib" / "libmotrix_ros2_control.so")
    for path in candidates:
        if path.is_file():
            return ctypes.CDLL(str(path))
    raise ImportError(
        "libmotrix_ros2_control.so not found. Source ros2_ws/install/setup.bash "
        "or set MOTRIX_R2C_LIB to the shared library path."
    )


_lib = _load_library()

_lib.motrix_r2c_clear_joint_buffers.argtypes = []
_lib.motrix_r2c_clear_joint_buffers.restype = None

_lib.motrix_r2c_register_joint.argtypes = [
    c_char_p,
    POINTER(c_double),
    POINTER(c_double),
    POINTER(c_double),
    POINTER(c_double),
    POINTER(c_double),
    POINTER(c_double),
]
_lib.motrix_r2c_register_joint.restype = None

_lib.motrix_r2c_cm_create.argtypes = []
_lib.motrix_r2c_cm_create.restype = c_void_p

_lib.motrix_r2c_cm_destroy.argtypes = [c_void_p]
_lib.motrix_r2c_cm_destroy.restype = None

_lib.motrix_r2c_cm_setup.argtypes = [
    c_void_p,
    c_char_p,
    c_char_p,
    c_char_p,
    c_int,
    c_int,
    c_char_p,
    c_int,
]
_lib.motrix_r2c_cm_setup.restype = c_int

_lib.motrix_r2c_cm_activate.argtypes = [c_void_p, POINTER(c_char_p), c_int, c_char_p, c_int]
_lib.motrix_r2c_cm_activate.restype = c_int

_lib.motrix_r2c_cm_tick.argtypes = [c_void_p, c_double, c_char_p, c_int]
_lib.motrix_r2c_cm_tick.restype = c_int

_lib.motrix_r2c_cm_teardown.argtypes = [c_void_p]
_lib.motrix_r2c_cm_teardown.restype = None

_lib.motrix_r2c_cm_is_ready.argtypes = [c_void_p]
_lib.motrix_r2c_cm_is_ready.restype = c_int


def clear_joint_buffers() -> None:
    _lib.motrix_r2c_clear_joint_buffers()


def register_joint_buffers(
    name: str,
    *,
    pos_state=None,
    vel_state=None,
    eff_state=None,
    pos_cmd=None,
    vel_cmd=None,
    eff_cmd=None,
) -> None:
    if any(x is not None for x in (pos_state, vel_state, eff_state, pos_cmd, vel_cmd, eff_cmd)):
        import numpy as np

    def ptr(arr):
        if arr is None:
            return None
        a = np.asarray(arr, dtype=np.float64).reshape(-1)
        if a.size != 1:
            raise ValueError(f"buffer for {name!r} must be length-1 float64")
        return a.ctypes.data_as(POINTER(c_double))

    _lib.motrix_r2c_register_joint(
        name.encode("utf-8"),
        ptr(pos_state),
        ptr(vel_state),
        ptr(eff_state),
        ptr(pos_cmd),
        ptr(vel_cmd),
        ptr(eff_cmd),
    )


class MotrixControlManager:
    def __init__(self):
        self._handle = _lib.motrix_r2c_cm_create()
        if not self._handle:
            raise RuntimeError("motrix_r2c_cm_create failed")
        self._err = ctypes.create_string_buffer(4096)

    def _check(self, rc: int, what: str) -> None:
        if rc == 0:
            return
        msg = self._err.value.decode("utf-8", errors="replace") or f"{what} failed ({rc})"
        raise RuntimeError(msg)

    def setup(
        self,
        urdf_xml: str,
        controller_yaml_path: str,
        namespace: str = "",
        use_sim_time: bool = True,
        publish_clock: bool = True,
    ) -> None:
        rc = _lib.motrix_r2c_cm_setup(
            self._handle,
            urdf_xml.encode("utf-8"),
            controller_yaml_path.encode("utf-8"),
            (namespace or "").encode("utf-8"),
            1 if use_sim_time else 0,
            1 if publish_clock else 0,
            self._err,
            len(self._err),
        )
        self._check(rc, "setup")

    def activate(self, controllers) -> None:
        names = [str(c).encode("utf-8") for c in controllers]
        arr = (c_char_p * len(names))(*names)
        rc = _lib.motrix_r2c_cm_activate(
            self._handle, arr, len(names), self._err, len(self._err)
        )
        self._check(rc, "activate")

    def tick(self, sim_time_sec: float) -> None:
        rc = _lib.motrix_r2c_cm_tick(self._handle, float(sim_time_sec), self._err, len(self._err))
        self._check(rc, "tick")

    def teardown(self) -> None:
        if self._handle:
            _lib.motrix_r2c_cm_teardown(self._handle)

    def is_ready(self) -> bool:
        return bool(_lib.motrix_r2c_cm_is_ready(self._handle))

    def __del__(self):
        if getattr(self, "_handle", None):
            _lib.motrix_r2c_cm_destroy(self._handle)
            self._handle = None


def bind_motrix_joints(joint_names, storage: dict):
    """Register length-1 numpy buffers for each joint and keep them in ``storage``."""
    import numpy as np

    clear_joint_buffers()
    storage.clear()
    for name in joint_names:
        entry = {
            "pos_state": np.zeros(1, dtype=np.float64),
            "vel_state": np.zeros(1, dtype=np.float64),
            "eff_state": np.zeros(1, dtype=np.float64),
            "pos_cmd": np.zeros(1, dtype=np.float64),
            "vel_cmd": np.zeros(1, dtype=np.float64),
            "eff_cmd": np.zeros(1, dtype=np.float64),
        }
        register_joint_buffers(
            name,
            pos_state=entry["pos_state"],
            vel_state=entry["vel_state"],
            eff_state=entry["eff_state"],
            pos_cmd=entry["pos_cmd"],
            vel_cmd=entry["vel_cmd"],
            eff_cmd=entry["eff_cmd"],
        )
        storage[name] = entry
    return storage


__all__ = [
    "MotrixControlManager",
    "bind_motrix_joints",
    "clear_joint_buffers",
    "register_joint_buffers",
]
