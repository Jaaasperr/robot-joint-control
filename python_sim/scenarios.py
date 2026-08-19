"""Scenario definitions used by both the test suite and the results runner.

Each scenario is a declarative description: a setpoint profile plus timed
events. Keeping them here (rather than inline in tests) guarantees the
plots in results/ and the pass/fail criteria in tests/ describe the same
experiments.
"""

from __future__ import annotations

from .simulation import Event, Scenario, Simulation

STEP_TIME = 0.2
STEP_TARGET = 0.8       # [rad]
HOLD_TARGET = 0.5       # [rad]
INJECT_TIME = 1.2       # [s] fault injection instant used by fault scenarios
LOAD_TIME = 1.5         # [s]
LOAD_TORQUE = -3.0      # [N*m] (acts against the gravity-held position)


def _step_sp(t: float) -> float:
    return STEP_TARGET if t >= STEP_TIME else 0.0


def _hold_sp(t: float) -> float:
    return HOLD_TARGET if t >= STEP_TIME else 0.0


def _slow_ramp_sp(t: float) -> float:
    # Long commanded move so faults can be injected mid-motion.
    if t < STEP_TIME:
        return 0.0
    return min(2.0, 0.8 * (t - STEP_TIME))


def nominal_step() -> Scenario:
    return Scenario(
        name="nominal_step",
        duration=3.0,
        setpoint=_step_sp,
        description="0.8 rad position step against gravity; no faults.",
    )


def load_disturbance() -> Scenario:
    return Scenario(
        name="load_disturbance",
        duration=4.0,
        setpoint=_hold_sp,
        events=[Event(LOAD_TIME, lambda s: s.set_load(LOAD_TORQUE),
                      f"external load step {LOAD_TORQUE} N*m")],
        description="Hold 0.5 rad; -3 N*m load step at t=1.5 s "
                    "(e.g. instrument contact force).",
    )


def encoder_freeze() -> Scenario:
    return Scenario(
        name="encoder_freeze",
        duration=3.0,
        setpoint=_slow_ramp_sp,
        events=[Event(INJECT_TIME, Simulation.inject_encoder_freeze,
                      "encoder output frozen")],
        description="Encoder freezes mid-motion; monitor must detect the "
                    "frozen reading and drive to SAFE_STOP.",
    )


def encoder_dropout() -> Scenario:
    return Scenario(
        name="encoder_dropout",
        duration=3.0,
        setpoint=_hold_sp,
        events=[Event(INJECT_TIME, Simulation.inject_encoder_dropout,
                      "encoder reading drops to zero")],
        description="Encoder output collapses to zero counts while holding "
                    "position; implausible jump must be detected.",
    )


def mechanical_block() -> Scenario:
    return Scenario(
        name="mechanical_block",
        duration=3.0,
        setpoint=_slow_ramp_sp,
        events=[Event(INJECT_TIME, Simulation.inject_block,
                      "joint mechanically blocked")],
        description="Joint hits a rigid obstruction mid-motion; stall/"
                    "overcurrent must be detected before thermal damage.",
    )


def all_scenarios() -> list[Scenario]:
    return [nominal_step(), load_disturbance(), encoder_freeze(),
            encoder_dropout(), mechanical_block()]
