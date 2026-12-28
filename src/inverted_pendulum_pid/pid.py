"""Discrete PID controller with optional C99 ctypes bridge and pure-Python fallback.

Uses ``error = measured - setpoint`` so that for an inverted pendulum, a positive
tilt (theta > 0) produces a positive force pushing the cart right to catch it.
"""

from __future__ import annotations

import ctypes
import platform
from dataclasses import dataclass
from pathlib import Path

DEFAULT_I_LIMIT = 10.0  # anti-windup clamp on integral accumulator
DEFAULT_OUT_LIMIT = 50.0  # actuator force saturation (N)

_REPO_ROOT = Path(__file__).resolve().parents[2]
_C_DIR = _REPO_ROOT / "c"


def _clamp(value: float, limit: float) -> float:
    """Symmetrically clamp ``value`` to ``[-limit, limit]`` when ``limit > 0``."""
    if limit <= 0.0:
        return value
    if value > limit:
        return limit
    if value < -limit:
        return -limit
    return value


def default_library_path() -> Path:
    """Return the platform-specific compiled C shared library path."""
    system = platform.system()
    if system == "Windows":
        return _C_DIR / "pid.dll"
    if system == "Darwin":
        return _C_DIR / "libpid.dylib"
    return _C_DIR / "libpid.so"


class _CPidState(ctypes.Structure):
    """ctypes mirror of ``PidState`` defined in ``c/pid.h``."""

    _fields_ = [
        ("kp", ctypes.c_double),
        ("ki", ctypes.c_double),
        ("kd", ctypes.c_double),
        ("integral", ctypes.c_double),
        ("prev_error", ctypes.c_double),
        ("i_limit", ctypes.c_double),
        ("out_limit", ctypes.c_double),
        ("p_term", ctypes.c_double),
        ("i_term", ctypes.c_double),
        ("d_term", ctypes.c_double),
        ("output", ctypes.c_double),
        ("initialized", ctypes.c_int),
    ]


def _load_c_library(lib_path: Path | None = None) -> ctypes.CDLL | None:
    """Load and bind the compiled C99 PID library, returning None if unavailable."""
    path = lib_path if lib_path is not None else default_library_path()
    if not path.is_file():
        return None
    try:
        lib = ctypes.CDLL(str(path))
        lib.pid_reset.argtypes = [ctypes.POINTER(_CPidState)]
        lib.pid_reset.restype = None
        lib.pid_update.argtypes = [
            ctypes.POINTER(_CPidState),
            ctypes.c_double,
            ctypes.c_double,
            ctypes.c_double,
        ]
        lib.pid_update.restype = ctypes.c_double
    except (OSError, AttributeError):
        return None
    return lib


@dataclass(frozen=True)
class PIDOutput:
    """Breakdown of a single PID controller update step."""

    output: float
    p_term: float
    i_term: float
    d_term: float
    error: float


class PIDController:
    """Discrete PID controller with anti-windup clamping and force saturation.

    Automatically uses the compiled C99 ``pid_update()`` shared library via
    ``ctypes`` when available and ``prefer_c=True``; otherwise runs pure Python.
    """

    def __init__(
        self,
        kp: float,
        ki: float = 0.0,
        kd: float = 0.0,
        *,
        i_limit: float = DEFAULT_I_LIMIT,
        out_limit: float = DEFAULT_OUT_LIMIT,
        prefer_c: bool = True,
        lib_path: Path | None = None,
    ) -> None:
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.i_limit = float(i_limit)
        self.out_limit = float(out_limit)

        self._integral = 0.0
        self._prev_error = 0.0
        self._initialized = False

        self._c_lib: ctypes.CDLL | None = None
        if prefer_c:
            self._c_lib = _load_c_library(lib_path)
        self._c_state: _CPidState | None = None
        if self._c_lib is not None:
            self._c_state = _CPidState(
                kp=self.kp,
                ki=self.ki,
                kd=self.kd,
                integral=0.0,
                prev_error=0.0,
                i_limit=self.i_limit,
                out_limit=self.out_limit,
                p_term=0.0,
                i_term=0.0,
                d_term=0.0,
                output=0.0,
                initialized=0,
            )

    @property
    def engine_name(self) -> str:
        """Human-readable label of the active controller backend."""
        return "C (ctypes)" if self._c_lib is not None else "Pure Python"

    @property
    def using_c(self) -> bool:
        """True when delegating updates to the compiled C99 library."""
        return self._c_lib is not None

    def reset(self) -> None:
        """Clear integral accumulator and derivative history."""
        self._integral = 0.0
        self._prev_error = 0.0
        self._initialized = False
        if self._c_lib is not None and self._c_state is not None:
            self._c_lib.pid_reset(ctypes.byref(self._c_state))

    def update(self, setpoint: float, measured: float, dt: float) -> PIDOutput:
        """Compute one discrete PID step and return the output term breakdown."""
        if dt <= 0.0:
            raise ValueError("dt must be positive.")

        error = measured - setpoint

        if self._c_lib is not None and self._c_state is not None:
            output = float(
                self._c_lib.pid_update(
                    ctypes.byref(self._c_state),
                    setpoint,
                    measured,
                    dt,
                )
            )
            return PIDOutput(
                output=output,
                p_term=float(self._c_state.p_term),
                i_term=float(self._c_state.i_term),
                d_term=float(self._c_state.d_term),
                error=error,
            )

        self._integral = _clamp(self._integral + error * dt, self.i_limit)
        if not self._initialized:
            derivative = 0.0
            self._initialized = True
        else:
            derivative = (error - self._prev_error) / dt
        self._prev_error = error

        p_term = self.kp * error
        i_term = self.ki * self._integral
        d_term = self.kd * derivative
        output = _clamp(p_term + i_term + d_term, self.out_limit)

        return PIDOutput(
            output=output,
            p_term=p_term,
            i_term=i_term,
            d_term=d_term,
            error=error,
        )
