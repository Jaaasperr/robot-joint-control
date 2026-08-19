"""Physics sanity checks for the plant model.

These are not tests of the controller; they pin down the behaviour of the
simulated plant so that controller results are trustworthy.
"""

import math

import pytest

from python_sim.motor import Motor, MotorParams


def settle(motor: Motor, v: float, tau_ext: float = 0.0,
           t: float = 2.0, dt: float = 1e-4) -> None:
    for _ in range(int(t / dt)):
        motor.step(v, tau_ext, dt)


def test_at_rest_with_no_input_stays_at_rest():
    motor = Motor()
    settle(motor, 0.0, t=0.5)
    assert motor.state.theta == pytest.approx(0.0, abs=1e-9)
    assert motor.state.omega == pytest.approx(0.0, abs=1e-9)


def test_positive_voltage_moves_joint_positive():
    motor = Motor()
    settle(motor, 5.0, t=0.2)
    assert motor.state.theta > 0.0


def test_gravity_pulls_link_back_to_hanging():
    # Release from a displaced angle with no drive: friction dissipates the
    # oscillation and the link must settle hanging down (theta = 0).
    motor = Motor()
    motor.state.theta = 0.8
    settle(motor, 0.0, t=8.0)
    assert abs(motor.state.theta) < 0.02
    assert abs(motor.state.omega) < 0.01


def test_back_emf_limits_no_load_speed():
    # Steady state at V: omega_joint <= V / (Ke * N) (back-EMF ceiling).
    p = MotorParams(m_link=0.0)          # no gravity for this check
    motor = Motor(params=p)
    settle(motor, 12.0, t=3.0)
    omega_ceiling = 12.0 / (p.Ke * p.N)
    assert 0.0 < motor.state.omega <= omega_ceiling


def test_blocked_joint_current_rises_to_v_over_r():
    p = MotorParams()
    motor = Motor(params=p, blocked=True)
    settle(motor, 12.0, t=0.05)
    assert motor.state.omega == 0.0
    assert motor.state.i == pytest.approx(12.0 / p.R, rel=1e-3)


def test_brake_holds_stationary_joint_against_gravity():
    motor = Motor(brake_engaged=True)
    motor.state.theta = 0.5    # gravity torque ~1.4 N*m < 8 N*m brake
    settle(motor, 0.0, t=1.0)
    assert motor.state.theta == pytest.approx(0.5, abs=1e-6)


def test_voltage_clamped_to_supply():
    p = MotorParams()
    m1, m2 = Motor(params=p, blocked=True), Motor(params=p, blocked=True)
    settle(m1, 1000.0, t=0.05)
    settle(m2, p.V_max, t=0.05)
    assert m1.state.i == pytest.approx(m2.state.i, rel=1e-9)


def test_simulation_stays_finite():
    motor = Motor()
    for k in range(20000):
        v = 24.0 * math.sin(k * 1e-4 * 50.0)
        motor.step(v, 0.0, 1e-4)
        s = motor.state
        assert all(math.isfinite(x) for x in (s.i, s.omega, s.theta))
