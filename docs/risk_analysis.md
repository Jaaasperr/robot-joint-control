# Risk analysis (simplified)

A lightweight, FMEA-style hazard analysis for the simulated joint. This
follows the *shape* of a medical-device risk process (hazard → cause →
effect → mitigation → verification) without claiming to be one: severity
and probability scoring, clinical hazard categories and process sign-off
are all out of scope.

The guiding principle: **the controller alone is never trusted to be
safe.** Every hazardous failure must be caught by an independent monitor
and answered by the state machine with a bounded-time transition to a
mechanically safe state.

| # | Hazard | Cause | Effect if unmitigated | Mitigation (design) | Verification |
|---|--------|-------|----------------------|--------------------|--------------|
| H1 | Unintended joint motion | Encoder freezes; controller sees constant position, integrator winds up and drives harder | Joint accelerates uncontrolled while software believes it is stationary | Frozen-encoder monitor: identical reading + significant drive effort for 40 ms → FAULT → ramp → SAFE_STOP (REQ-SAFE-002/005) | `encoder_freeze` scenario test; C monitor unit tests |
| H2 | Violent corrective motion | Encoder dropout: reading jumps to zero, controller sees a huge instantaneous "error" | Full-authority slew towards a phantom setpoint | Jump monitor: >0.05 rad/tick is physically impossible → FAULT within 1 tick (REQ-SAFE-003) | `encoder_dropout` scenario test; unit tests |
| H3 | Motor/drive thermal damage; collision force sustained | Joint mechanically blocked (collision, seized gearbox); current rises toward stall level | Winding overheat, sustained force against obstruction | Overcurrent monitor (10 A, 50 ms debounce) + stall monitor (high effort, no motion, 150 ms) (REQ-SAFE-004) | `mechanical_block` scenario test; unit tests |
| H4 | Runaway on setpoint or model error | Any cause producing sustained large tracking error | Joint far from where the system believes it is | Tracking-error monitor (0.5 rad, 300 ms) as a diverse, sensor-independent backstop | Unit tests (`test_tracking_error_detection`) |
| H5 | Uncontrolled coast-down after fault | Cutting the drive instantly on fault leaves the joint to fall under gravity | Free-falling link | FAULT state ramps voltage to zero in 100 ms (bounded, feedback-free, so it works even with dead sensors), then brake engages in SAFE_STOP (REQ-SAFE-005/006) | Scenario tests: joint at rest after SAFE_STOP |
| H6 | Fault reaction itself hangs | Ramp logic defect prevents `ramp_done` | System stuck in FAULT with drive enabled | Watchdog: FAULT forces SAFE_STOP after 200 ticks regardless (REQ-SAFE-008) | `test_ramp_watchdog_forces_safe_stop` (Python + C) |
| H7 | Restart with an active fault | Operator reset while the fault condition persists | Immediate re-entry into the hazardous situation | SAFE_STOP latched; integrated reset is rejected until known fault sources are cleared and motor current is safe; a successful reset cancels auto-start and returns to READY (REQ-SAFE-007) | `test_safe_stop_latched_until_clean_reset` (Python + C); `test_operator_reset_rejected_while_fault_source_is_active`; `test_cleared_fault_can_be_reset_to_ready_without_auto_restart` |
| H8 | Nuisance trips eroding trust / masking real faults | Monitors tripping on single-sample noise (encoder jitter, current transients) | Operators disable or ignore alarms | Debounce on every monitor: violation must persist N consecutive enabled ticks; a disabled monitoring interval breaks an incomplete streak while preserving latches; thresholds retain margin to healthy behaviour | `test_overcurrent_transient_tolerated`, `test_frozen_not_tripped_when_parked`, `test_monitoring_disabled_breaks_partial_debounce_streak`, nominal scenario runs fault-free |
| H9 | Integrator windup causing overshoot/delayed reversal | Saturation with naive integration | Sluggish or overshooting response near obstacles | Two-layer anti-windup: conditional integration + integrator clamping to the output range | PID unit tests (Python + C); see "issue found" note in README |
| H10 | Divergence between validated prototype and deployed code | Re-implementing the algorithm in C introduces behavioural differences | Testing evidence from simulation would not apply to the shipped code | C written as an operation-for-operation mirror of the Python reference; automated equivalence tests on long randomised sequences (REQ-IMPL-002) | `tests/python/test_equivalence.py` |
| H11 | Undefined state machine state | Memory corruption / cosmic ray flips the state variable | Unpredictable transitions | `default` branch in the C FSM forces SAFE_STOP for any unknown state value | `test_corrupt_state_fails_safe` (C) |

## Residual risks / known gaps

- The velocity estimate is derived from the same encoder it monitors: a
  cleverly plausible encoder failure (slow drift) would not be caught by
  the freeze/jump monitors, only (eventually) by the tracking monitor.
  A real system would add a redundant motor-side encoder and cross-check.
- Monitors run in the same software context as the controller; a real
  device would place them in an independent watchdog/processor.
- The brake, gearbox and drive electronics are modelled ideally
  (no wear, backlash, or drive faults).
