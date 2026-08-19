"""Unit tests for the Python PID reference implementation.

Deliberately mirrors tests/c/test_pid.c so both implementations are held
to the same behavioural contract.
"""

import pytest

from python_sim.pid import Pid, PidConfig


def base_cfg(**kw) -> PidConfig:
    defaults = dict(kp=2.0, ki=0.0, kd=0.0, dt=0.001,
                    out_min=-10.0, out_max=10.0, d_tau=0.0)
    defaults.update(kw)
    return PidConfig(**defaults)


def test_proportional_action():
    pid = Pid(base_cfg())
    assert pid.update(1.0, 0.0) == pytest.approx(2.0, abs=1e-12)
    assert pid.update(-1.5, 0.0) == pytest.approx(-3.0, abs=1e-12)


def test_output_saturation():
    pid = Pid(base_cfg(kp=100.0))
    assert pid.update(1.0, 0.0) == 10.0
    assert pid.update(-1.0, 0.0) == -10.0


def test_integral_accumulates():
    pid = Pid(base_cfg(kp=0.0, ki=100.0))
    assert pid.update(1.0, 0.0) == pytest.approx(0.0, abs=1e-12)
    assert pid.update(1.0, 0.0) == pytest.approx(0.1, abs=1e-12)
    assert pid.update(1.0, 0.0) == pytest.approx(0.2, abs=1e-12)


def test_antiwindup_bounds_integrator():
    cfg = base_cfg(kp=0.0, ki=1000.0)
    pid = Pid(cfg)
    for _ in range(100):
        pid.update(100.0, 0.0)
    assert pid.integ <= cfg.out_max
    # Error reversal must pull the output off the rail within a few ticks.
    u = 0.0
    for _ in range(5):
        u = pid.update(-1.0, 0.0)
    assert u < cfg.out_max


def test_no_derivative_kick_on_first_sample():
    pid = Pid(base_cfg(kp=0.0, kd=1.0))
    assert pid.update(5.0, 0.0) == pytest.approx(0.0, abs=1e-12)


def test_derivative_filter_smooths():
    cfg_nf = base_cfg(kp=0.0, kd=1.0, out_min=-1e6, out_max=1e6)
    cfg_f = base_cfg(kp=0.0, kd=1.0, out_min=-1e6, out_max=1e6, d_tau=0.01)
    pid_nf, pid_f = Pid(cfg_nf), Pid(cfg_f)
    pid_nf.update(0.0, 0.0)
    pid_f.update(0.0, 0.0)
    u_nf = pid_nf.update(1.0, 0.0)
    u_f = pid_f.update(1.0, 0.0)
    assert 0.0 < u_f < u_nf


def test_reset_clears_state():
    pid = Pid(base_cfg(ki=50.0))
    for _ in range(10):
        pid.update(1.0, 0.0)
    pid.reset()
    assert pid.integ == 0.0
    assert not pid.initialised
    assert pid.update(1.0, 0.0) == pytest.approx(2.0, abs=1e-12)
