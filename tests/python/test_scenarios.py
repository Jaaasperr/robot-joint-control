"""System-level scenario tests: the acceptance criteria of the project.

Each test runs a full closed-loop scenario and checks the observable
safety/performance requirements from docs/requirements.md.
"""

import pytest

from python_sim import metrics as mx
from python_sim import scenarios as sc
from python_sim.fault_monitor import (FAULT_ENCODER_FROZEN, FAULT_ENCODER_JUMP,
                                      FAULT_OVERCURRENT, FAULT_STALL)
from python_sim.simulation import Event, Simulation
from python_sim.state_machine import State


@pytest.fixture(scope="module")
def logs():
    """Run every scenario once and share the logs across tests."""
    out = {}
    for scen in sc.all_scenarios():
        out[scen.name] = Simulation().run(scen)
    return out


def test_all_scenarios_numerically_stable(logs):
    for name, log in logs.items():
        assert mx.is_nan_free(log), f"{name} produced NaN/inf"


def test_nominal_step_performance(logs):
    log = logs["nominal_step"]
    m = mx.step_metrics(log, sc.STEP_TIME, 0.0, sc.STEP_TARGET)
    assert m.rise_time is not None and m.rise_time < 0.5        # REQ-CTRL-002
    assert m.overshoot_pct < 5.0                                # REQ-CTRL-003
    assert m.settling_time is not None and m.settling_time < 1.0
    assert m.steady_state_err < 0.005                           # REQ-CTRL-004
    # No fault, ends still in RUN holding position.
    assert log.state[-1] == State.RUN.value
    assert log.fault_word[-1] == 0


def test_nominal_current_stays_below_trip_level(logs):
    # Healthy moves must keep margin to the overcurrent threshold,
    # otherwise the monitor could not discriminate. (REQ-CTRL-005)
    assert mx.peak_current(logs["nominal_step"]) < 0.5 * 10.0


def test_load_disturbance_rejected(logs):
    log = logs["load_disturbance"]
    max_dev, recovery = mx.disturbance_recovery(log, sc.LOAD_TIME, sc.HOLD_TARGET)
    assert max_dev < 0.05                                       # REQ-CTRL-006
    assert recovery is not None and recovery < 0.5
    assert log.fault_word[-1] == 0


@pytest.mark.parametrize("name,expected_bit,max_latency", [
    ("encoder_freeze", FAULT_ENCODER_FROZEN, 0.060),            # REQ-SAFE-002
    ("encoder_dropout", FAULT_ENCODER_JUMP, 0.010),             # REQ-SAFE-003
    ("mechanical_block", FAULT_OVERCURRENT | FAULT_STALL, 0.200),  # REQ-SAFE-004
])
def test_fault_detected_and_safe_stopped(logs, name, expected_bit, max_latency):
    log = logs[name]
    latency = mx.detection_latency(log, sc.INJECT_TIME)
    stop = mx.safe_stop_time(log, sc.INJECT_TIME)

    assert latency is not None and latency <= max_latency
    assert log.fault_word[-1] & expected_bit
    # SAFE_STOP within 250 ms of detection (ramp 100 ms + margin). REQ-SAFE-005
    assert stop is not None and (stop - latency) <= 0.250
    assert log.state[-1] == State.SAFE_STOP.value


@pytest.mark.parametrize("name", ["encoder_freeze", "encoder_dropout",
                                  "mechanical_block"])
def test_joint_at_rest_after_safe_stop(logs, name):
    # REQ-SAFE-006: after SAFE_STOP the joint must be mechanically held.
    log = logs[name]
    stop = mx.safe_stop_time(log, sc.INJECT_TIME)
    settle_after = sc.INJECT_TIME + stop + 0.3
    assert mx.max_speed_after(log, settle_after) < 0.05


def test_faults_stay_latched(logs):
    # The fault word at the end of a fault scenario is never cleared by
    # the fault condition itself.
    for name in ("encoder_freeze", "encoder_dropout", "mechanical_block"):
        log = logs[name]
        first_fault = next(w for w in log.fault_word if w != 0)
        assert log.fault_word[-1] & first_fault


def test_operator_reset_rejected_while_fault_source_is_active():
    sim = Simulation()
    sim.fsm.state = State.SAFE_STOP
    sim.inject_encoder_freeze()

    with pytest.raises(RuntimeError, match="clear the encoder fault"):
        sim.request_reset()
    assert sim.fsm.state is State.SAFE_STOP


def test_cleared_fault_can_be_reset_to_ready_without_auto_restart():
    sim = Simulation()
    scenario = sc.encoder_freeze()
    scenario.duration = 2.5

    def recover_and_reset(system: Simulation) -> None:
        system.restore_encoder()
        system.request_reset()

    scenario.events.append(Event(1.8, recover_and_reset,
                                 "restore encoder and request operator reset"))
    log = sim.run(scenario)

    assert State.SAFE_STOP.value in log.state
    assert log.state[-1] == State.READY.value
    assert log.fault_word[-1] == 0
    assert not sim.reset_requested
    assert not sim.start_requested
