"""Testes do nucleo independente de ROS do contrato de movimento."""

import math

import pytest

from hema_bringup.motion import MotionCommand, MotionSafety, ZERO_COMMAND


def test_command_is_limited_symmetrically():
    safety = MotionSafety(0.5, 0.12, 0.4)
    assert safety.accept(10.0, 0.5, -1.0) == MotionCommand(0.12, -0.4)
    assert safety.accept(10.1, -0.5, 1.0) == MotionCommand(-0.12, 0.4)


def test_watchdog_stops_once_after_deadline():
    safety = MotionSafety(0.5, 0.12, 0.4)
    safety.accept(2.0, 0.1, 0.0)
    assert safety.watchdog(2.499) is None
    assert safety.watchdog(2.5) == ZERO_COMMAND
    assert safety.watchdog(3.0) is None


def test_new_command_renews_watchdog_deadline():
    safety = MotionSafety(0.5, 0.12, 0.4)
    safety.accept(2.0, 0.1, 0.0)
    safety.accept(2.4, 0.1, 0.0)
    assert safety.watchdog(2.6) is None
    assert safety.watchdog(2.9) == ZERO_COMMAND


@pytest.mark.parametrize('value', [math.nan, math.inf, -math.inf])
def test_non_finite_command_is_rejected(value):
    safety = MotionSafety(0.5, 0.12, 0.4)
    with pytest.raises(ValueError, match='finitos'):
        safety.accept(1.0, value, 0.0)
