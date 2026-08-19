"""Unit tests for the safety state machine (mirrors tests/c/test_fsm.c)."""

from python_sim.state_machine import FsmInputs, SafetyFsm, State


def test_nominal_path():
    fsm = SafetyFsm()
    assert fsm.state == State.INIT
    assert fsm.step(FsmInputs()) == State.INIT
    assert fsm.step(FsmInputs(init_ok=True)) == State.READY
    assert fsm.step(FsmInputs(init_ok=True)) == State.READY
    assert fsm.step(FsmInputs(start_req=True)) == State.RUN
    assert fsm.step(FsmInputs(stop_req=True)) == State.READY


def test_fault_has_priority_over_stop():
    fsm = SafetyFsm()
    fsm.step(FsmInputs(init_ok=True))
    fsm.step(FsmInputs(start_req=True))
    assert fsm.step(FsmInputs(stop_req=True, fault_word=0x01)) == State.FAULT


def test_fault_from_ready():
    fsm = SafetyFsm()
    fsm.step(FsmInputs(init_ok=True))
    assert fsm.step(FsmInputs(fault_word=0x04)) == State.FAULT


def test_ramp_done_reaches_safe_stop():
    fsm = SafetyFsm()
    fsm.step(FsmInputs(init_ok=True))
    fsm.step(FsmInputs(start_req=True))
    fsm.step(FsmInputs(fault_word=0x01))
    assert fsm.step(FsmInputs(fault_word=0x01)) == State.FAULT
    assert fsm.step(FsmInputs(fault_word=0x01, ramp_done=True)) == State.SAFE_STOP


def test_ramp_watchdog_forces_safe_stop():
    fsm = SafetyFsm(ramp_timeout_ticks=50)
    fsm.step(FsmInputs(init_ok=True))
    fsm.step(FsmInputs(start_req=True))
    fsm.step(FsmInputs(fault_word=0x01))
    ticks = 0
    while fsm.state == State.FAULT and ticks < 1000:
        fsm.step(FsmInputs(fault_word=0x01))
        ticks += 1
    assert fsm.state == State.SAFE_STOP
    assert ticks <= 50


def test_safe_stop_latched_until_clean_reset():
    fsm = SafetyFsm()
    fsm.step(FsmInputs(init_ok=True))
    fsm.step(FsmInputs(start_req=True))
    fsm.step(FsmInputs(fault_word=0x01))
    fsm.step(FsmInputs(fault_word=0x01, ramp_done=True))
    assert fsm.state == State.SAFE_STOP

    # start/init have no effect; reset with active fault is ignored.
    assert fsm.step(FsmInputs(init_ok=True, start_req=True)) == State.SAFE_STOP
    assert fsm.step(FsmInputs(reset_req=True, fault_word=0x01)) == State.SAFE_STOP
    # Clean reset releases the latch.
    assert fsm.step(FsmInputs(reset_req=True, fault_word=0)) == State.INIT


def test_outputs_per_state():
    fsm = SafetyFsm()
    out = fsm.outputs()
    assert not out.drive_enable and out.brake_engaged

    fsm.state = State.RUN
    out = fsm.outputs()
    assert out.drive_enable and not out.brake_engaged and not out.ramp_active

    fsm.state = State.FAULT
    out = fsm.outputs()
    assert out.drive_enable and out.ramp_active and not out.brake_engaged

    fsm.state = State.SAFE_STOP
    out = fsm.outputs()
    assert not out.drive_enable and out.brake_engaged
