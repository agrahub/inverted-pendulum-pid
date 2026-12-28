"""Unit tests for educational copy and helper labels."""

from __future__ import annotations

from inverted_pendulum_pid.explanations import (
    CART_DRIFT_NOTE,
    ENGINE_BADGE_C,
    ENGINE_BADGE_PYTHON,
    EXPERIMENTS,
    MATH_SUMMARY_MD,
    OVERVIEW_BLURB,
    TOOLTIPS,
    engine_badge_text,
    engine_status_note,
)


def test_engine_badge_and_status_note() -> None:
    assert engine_badge_text(using_c=True) == ENGINE_BADGE_C
    assert engine_badge_text(using_c=False) == ENGINE_BADGE_PYTHON
    assert "ctypes" in engine_status_note(using_c=True)
    assert "pure-Python" in engine_status_note(using_c=False)


def test_core_copy_constants_are_non_empty() -> None:
    assert len(OVERVIEW_BLURB) > 20
    assert len(CART_DRIFT_NOTE) > 20
    assert len(MATH_SUMMARY_MD) > 20


def test_tooltips_cover_expected_controls() -> None:
    expected_keys = {"kp", "ki", "kd", "integrator", "disturbance"}
    assert expected_keys.issubset(TOOLTIPS.keys())
    assert all(len(text.strip()) > 10 for text in TOOLTIPS.values())


def test_experiments_are_well_formed() -> None:
    assert len(EXPERIMENTS) >= 3
    for exp in EXPERIMENTS:
        assert exp.title.strip()
        assert exp.setup.strip()
        assert exp.what_to_watch.strip()
