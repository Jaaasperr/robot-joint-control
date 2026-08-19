# Requirements

Requirements-based development demonstrator: every behavioural requirement
below is verified by at least one automated test. Structural implementation
constraints are verified by code review and CI, as identified in the
traceability table. Fault-detection/performance numbers are additionally
reported in [results/summary.md](../results/summary.md).

Scope note: this is an educational simulation project. The requirements
are written in the *style* of a medical-device software requirement set,
but they have not been through any regulated development process (see the
disclaimer in the [README](../README.md)).

## System context

A single robot joint: brushed DC motor, 50:1 gearbox, 2 kg link moving in
a vertical plane, 17-bit absolute joint encoder, ±24 V drive, holding
brake. Control and monitoring software runs at a 1 kHz tick.

## Control requirements

| ID | Requirement |
|----|-------------|
| REQ-CTRL-001 | The software shall close a position loop at 1 kHz using a cascaded position/velocity structure, with drive output limited to ±24 V, joint speed limited to 3 rad/s and commanded acceleration limited to 25 rad/s². |
| REQ-CTRL-002 | For a 0.8 rad step demand, the joint shall reach 90% of the step within 0.5 s. |
| REQ-CTRL-003 | Position overshoot shall not exceed 5% of the step size. |
| REQ-CTRL-004 | Steady-state position error shall not exceed 0.005 rad. |
| REQ-CTRL-005 | During healthy operation peak winding current shall stay below 50% of the overcurrent trip threshold, preserving detection margin. |
| REQ-CTRL-006 | A 3 N·m external load step while holding position shall deflect the joint less than 0.05 rad, with recovery to a 0.02 rad band within 0.5 s. |

## Safety requirements

| ID | Requirement |
|----|-------------|
| REQ-SAFE-001 | The software shall run debounced, latching monitors for: overcurrent, stall, frozen encoder, implausible encoder jump, and excessive tracking error. A latched fault shall be cleared only by explicit reset, never by the condition disappearing. |
| REQ-SAFE-002 | A frozen encoder during commanded motion shall be detected within 60 ms. |
| REQ-SAFE-003 | An implausible position jump (> 0.05 rad in one tick, e.g. encoder dropout) shall be detected within 10 ms. |
| REQ-SAFE-004 | A mechanically blocked joint shall be detected within 200 ms (via overcurrent and/or stall). |
| REQ-SAFE-005 | On fault detection the software shall perform a controlled, feedback-free ramp of drive voltage to zero and reach SAFE_STOP within 250 ms of detection. |
| REQ-SAFE-006 | In SAFE_STOP the drive shall be disabled, the holding brake engaged, and the joint mechanically at rest. |
| REQ-SAFE-007 | Fault entry shall take priority over any simultaneous operator request; SAFE_STOP shall be latched until an explicit reset with a clear fault word. |
| REQ-SAFE-008 | If the fault ramp does not report completion within a watchdog timeout (200 ticks), the state machine shall force SAFE_STOP anyway. |

## Implementation requirements

| ID | Requirement |
|----|-------------|
| REQ-IMPL-001 | The deployable core (PID, safety state machine, fault monitors) shall be implemented in C99 with no dynamic memory allocation and no hidden global state. |
| REQ-IMPL-002 | The C implementation shall be numerically equivalent to the validated Python reference (PID within 1e-9 on shared input sequences; state machine and fault word bit-exact). |
| REQ-IMPL-003 | The C code shall compile warning-free under `-Wall -Wextra -Werror -pedantic`. |

## Traceability

| Requirement | Verified by |
|---|---|
| REQ-CTRL-001 | `tests/python/test_controller.py` |
| REQ-CTRL-002/003/004 | `tests/python/test_scenarios.py::test_nominal_step_performance` |
| REQ-CTRL-005 | `tests/python/test_scenarios.py::test_nominal_current_stays_below_trip_level` |
| REQ-CTRL-006 | `tests/python/test_scenarios.py::test_load_disturbance_rejected` |
| REQ-SAFE-001 | `tests/python/test_fault_monitor.py`, `tests/c/test_fault_monitor.c` (including interrupted debounce streaks) |
| REQ-SAFE-002/003/004 | `tests/python/test_scenarios.py::test_fault_detected_and_safe_stopped` |
| REQ-SAFE-005 | `tests/python/test_scenarios.py::test_fault_detected_and_safe_stopped` |
| REQ-SAFE-006 | `tests/python/test_scenarios.py::test_joint_at_rest_after_safe_stop` |
| REQ-SAFE-007 | `tests/python/test_state_machine.py`, `tests/c/test_fsm.c`, `tests/python/test_scenarios.py::test_cleared_fault_can_be_reset_to_ready_without_auto_restart` |
| REQ-SAFE-008 | `tests/python/test_state_machine.py::test_ramp_watchdog_forces_safe_stop`, `tests/c/test_fsm.c` |
| REQ-IMPL-001 | code review of `embedded_c/` (no malloc/free; state in caller-owned structs) |
| REQ-IMPL-002 | `tests/python/test_equivalence.py` |
| REQ-IMPL-003 | CI build (`make -C embedded_c test`, gcc with `-Werror`) |
