"""Step metrics checked against responses with known closed-form answers."""

import numpy as np
import pytest

from kestrel.tools.metrics import step_response

T = np.arange(0, 10, 1e-4)


def first_order(tau, amp=1.0, t0=1.0):
    y = amp * (1 - np.exp(-(T - t0) / tau))
    return np.where(T >= t0, y, 0.0)


def second_order(zeta, wn, amp=1.0, t0=1.0):
    wd = wn * np.sqrt(1 - zeta**2)
    s = np.clip(T - t0, 0, None)
    y = amp * (1 - np.exp(-zeta * wn * s) * (np.cos(wd * s) + zeta / np.sqrt(1 - zeta**2)
                                            * np.sin(wd * s)))
    return np.where(T >= t0, y, 0.0)


def test_first_order():
    tau = 0.2
    rise, overshoot, settling, _ = step_response(T, first_order(tau), 0.0, 1.0, 1.0, 9.0)
    assert rise == pytest.approx(tau * np.log(10), abs=2e-4)       # reaches 90 % at tau ln 10
    assert overshoot == 0.0
    assert settling == pytest.approx(tau * np.log(50), abs=2e-4)   # inside 2 % at tau ln 50


def test_second_order_overshoot():
    zeta, wn = 0.3, 10.0
    _, overshoot, _, _ = step_response(T, second_order(zeta, wn), 0.0, 1.0, 1.0, 9.0)
    expected = 100 * np.exp(-zeta * np.pi / np.sqrt(1 - zeta**2))
    assert overshoot == pytest.approx(expected, rel=1e-3)


def test_negative_step_is_mirrored():
    pos = step_response(T, second_order(0.5, 8.0, amp=2.0), 0.0, 2.0, 1.0, 9.0)
    neg = step_response(T, second_order(0.5, 8.0, amp=-2.0), 0.0, -2.0, 1.0, 9.0)
    assert neg == pytest.approx(pos)


def test_step_from_nonzero_start():
    y = 5.0 + first_order(0.2, amp=1.0)
    rise, *_ = step_response(T, y, 5.0, 6.0, 1.0, 9.0)
    assert rise == pytest.approx(0.2 * np.log(10), abs=2e-4)


def test_never_settles_is_nan():
    y = np.where(T >= 1.0, 0.5, 0.0)                               # stuck at half way
    rise, _, settling, rms = step_response(T, y, 0.0, 1.0, 1.0, 9.0)
    assert np.isnan(rise) and np.isnan(settling)
    assert rms == pytest.approx(0.5)


def test_zero_amplitude_step_does_not_crash():
    rise, overshoot, settling, rms = step_response(T, np.zeros_like(T), 1.0, 1.0, 1.0, 9.0)
    assert np.isnan(rise) and np.isnan(overshoot) and np.isnan(settling)
    assert rms == pytest.approx(1.0)
