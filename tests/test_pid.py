"""Unit tests for PIDController (pure Python, fallback, and C99 parity)."""

from __future__ import annotations

import math
from pathlib import Path

import pytest

from inverted_pendulum_pid.pid import PIDController, default_library_path


def test_python_pid_computes_terms_with_expected_sign() -> None:
    ctrl = PIDController(
        kp=10.0, ki=2.0, kd=1.0, i_limit=100.0, out_limit=100.0, prefer_c=False
    )
    assert ctrl.engine_name == "Pure Python"
    assert not ctrl.using_c

    # First step: derivative is 0.0
    out1 = ctrl.update(setpoint=0.0, measured=0.2, dt=0.1)
    assert math.isclose(out1.error, 0.2, abs_tol=1e-12)
    assert math.isclose(out1.p_term, 2.0, abs_tol=1e-12)
    assert math.isclose(out1.i_term, 0.04, abs_tol=1e-12)
    assert math.isclose(out1.d_term, 0.0, abs_tol=1e-12)
    assert math.isclose(out1.output, 2.04, abs_tol=1e-12)

    # Second step: error rises from 0.2 -> 0.5 => derivative = 3.0
    out2 = ctrl.update(setpoint=0.0, measured=0.5, dt=0.1)
    assert math.isclose(out2.p_term, 5.0, abs_tol=1e-12)
    assert math.isclose(out2.i_term, 0.14, abs_tol=1e-12)
    assert math.isclose(out2.d_term, 3.0, abs_tol=1e-12)
    assert math.isclose(out2.output, 8.14, abs_tol=1e-12)


def test_anti_windup_and_output_saturation() -> None:
    ctrl = PIDController(
        kp=50.0, ki=10.0, kd=0.0, i_limit=0.5, out_limit=20.0, prefer_c=False
    )

    out = ctrl.update(setpoint=0.0, measured=10.0, dt=1.0)
    assert math.isclose(out.i_term, 5.0, abs_tol=1e-12)  # 10.0 * clamp(10.0, 0.5)
    assert math.isclose(out.output, 20.0, abs_tol=1e-12)

    out_neg = ctrl.update(setpoint=0.0, measured=-10.0, dt=1.0)
    assert math.isclose(out_neg.i_term, -5.0, abs_tol=1e-12)
    assert math.isclose(out_neg.output, -20.0, abs_tol=1e-12)


def test_unclamped_when_limits_non_positive() -> None:
    ctrl = PIDController(
        kp=10.0, ki=1.0, kd=0.0, i_limit=0.0, out_limit=0.0, prefer_c=False
    )
    out = ctrl.update(setpoint=0.0, measured=50.0, dt=1.0)
    assert math.isclose(out.i_term, 50.0, abs_tol=1e-12)
    assert math.isclose(out.output, 550.0, abs_tol=1e-12)


def test_reset_clears_integral_and_derivative_history() -> None:
    ctrl = PIDController(kp=10.0, ki=2.0, kd=5.0, prefer_c=False)
    ctrl.update(setpoint=0.0, measured=0.3, dt=0.1)
    ctrl.reset()

    out = ctrl.update(setpoint=0.0, measured=0.3, dt=0.1)
    assert math.isclose(out.d_term, 0.0, abs_tol=1e-12)
    assert math.isclose(out.i_term, 0.06, abs_tol=1e-12)


def test_update_rejects_non_positive_dt() -> None:
    ctrl = PIDController(kp=10.0, prefer_c=False)
    with pytest.raises(ValueError, match="dt"):
        ctrl.update(setpoint=0.0, measured=0.1, dt=0.0)


def test_missing_library_falls_back_to_pure_python(tmp_path: Path) -> None:
    missing = tmp_path / "does_not_exist.dll"
    ctrl = PIDController(kp=10.0, ki=1.0, kd=2.0, prefer_c=True, lib_path=missing)
    assert not ctrl.using_c
    assert ctrl.engine_name == "Pure Python"


@pytest.mark.skipif(
    not default_library_path().is_file(),
    reason="Compiled C99 shared library not present.",
)
def test_c_and_python_parity_within_tolerance() -> None:
    py_ctrl = PIDController(
        kp=45.0, ki=1.5, kd=8.0, i_limit=0.8, out_limit=30.0, prefer_c=False
    )
    c_ctrl = PIDController(
        kp=45.0, ki=1.5, kd=8.0, i_limit=0.8, out_limit=30.0, prefer_c=True
    )

    assert c_ctrl.using_c
    assert c_ctrl.engine_name == "C (ctypes)"

    sequence = [0.15, 0.18, 0.12, 0.02, -0.05, -0.03, 0.0, 0.8, 0.9, -0.9, 0.01]
    for measured in sequence:
        py_out = py_ctrl.update(setpoint=0.0, measured=measured, dt=0.01)
        c_out = c_ctrl.update(setpoint=0.0, measured=measured, dt=0.01)
        assert math.isclose(c_out.output, py_out.output, abs_tol=1e-9)
        assert math.isclose(c_out.p_term, py_out.p_term, abs_tol=1e-9)
        assert math.isclose(c_out.i_term, py_out.i_term, abs_tol=1e-9)
        assert math.isclose(c_out.d_term, py_out.d_term, abs_tol=1e-9)

    py_ctrl.reset()
    c_ctrl.reset()
    py_after = py_ctrl.update(setpoint=0.0, measured=0.2, dt=0.01)
    c_after = c_ctrl.update(setpoint=0.0, measured=0.2, dt=0.01)
    assert math.isclose(c_after.output, py_after.output, abs_tol=1e-9)
    assert math.isclose(c_after.d_term, 0.0, abs_tol=1e-12)
