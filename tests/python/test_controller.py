"""Controller limits and slew-rate tests for REQ-CTRL-001."""

import pytest

from python_sim.controller import ControllerConfig, JointController


def test_declared_control_limits_match_requirement():
    cfg = ControllerConfig()
    assert cfg.dt == pytest.approx(1e-3)
    assert cfg.v_max == pytest.approx(24.0)
    assert cfg.omega_max == pytest.approx(3.0)
    assert cfg.accel_max == pytest.approx(25.0)


def test_runtime_command_respects_voltage_speed_and_acceleration_limits():
    cfg = ControllerConfig()
    controller = JointController(cfg)
    previous_speed_command = controller.omega_sp_prev

    for _ in range(200):
        voltage = controller.run_update(
            theta_sp=100.0, theta_meas=0.0, omega_est=0.0)
        speed_command = controller.omega_sp_prev

        assert abs(voltage) <= cfg.v_max
        assert abs(speed_command) <= cfg.omega_max
        assert abs(speed_command - previous_speed_command) <= (
            cfg.accel_max * cfg.dt + 1e-12)
        previous_speed_command = speed_command
