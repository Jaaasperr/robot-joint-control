"""Safety state machine for the joint controller.

    INIT ──init_ok──▶ READY ──start──▶ RUN
                        ▲               │ fault
                        │               ▼
      SAFE_STOP ◀─ramp_done── FAULT (controlled ramp-down)
          │
          └──reset (only if faults cleared)──▶ INIT

Design rules (mirrored in `embedded_c/src/rjc_fsm.c`):
  * Fault detection has priority over every other transition: a fault in
    READY or RUN always enters FAULT on the same tick.
  * FAULT performs a *controlled* stop: the drive voltage is ramped to
    zero within a bounded time instead of being cut instantly, then the
    holding brake engages in SAFE_STOP.
  * If the ramp does not complete within ``ramp_timeout_ticks`` the FSM
    forces SAFE_STOP anyway (the ramp itself might be broken).
  * SAFE_STOP is latched: leaving it requires an explicit operator reset
    AND a clear fault word. Reset with an active fault is ignored.
  * The state machine is a pure function of (state, inputs); no hidden
    side effects, which is what makes it trivially table-testable.
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class State(Enum):
    INIT = 0
    READY = 1
    RUN = 2
    FAULT = 3
    SAFE_STOP = 4


@dataclass
class FsmInputs:
    init_ok: bool = False
    start_req: bool = False
    stop_req: bool = False
    fault_word: int = 0
    ramp_done: bool = False
    reset_req: bool = False


@dataclass
class FsmOutputs:
    drive_enable: bool = False    # controller may command voltage
    ramp_active: bool = False     # FAULT ramp-down in progress
    brake_engaged: bool = True    # holding brake (engaged when not driving)


class SafetyFsm:
    def __init__(self, ramp_timeout_ticks: int = 200) -> None:
        self.ramp_timeout_ticks = ramp_timeout_ticks
        self.state = State.INIT
        self._ramp_ticks = 0

    def reset(self) -> None:
        self.state = State.INIT
        self._ramp_ticks = 0

    def step(self, inp: FsmInputs) -> State:
        s = self.state

        # Fault entry dominates everything except states already past it.
        if inp.fault_word != 0 and s in (State.READY, State.RUN):
            self.state = State.FAULT
            self._ramp_ticks = 0
            return self.state

        if s == State.INIT:
            if inp.init_ok:
                self.state = State.READY
        elif s == State.READY:
            if inp.start_req:
                self.state = State.RUN
        elif s == State.RUN:
            if inp.stop_req:
                self.state = State.READY
        elif s == State.FAULT:
            self._ramp_ticks += 1
            if inp.ramp_done or self._ramp_ticks >= self.ramp_timeout_ticks:
                self.state = State.SAFE_STOP
        elif s == State.SAFE_STOP:
            if inp.reset_req and inp.fault_word == 0:
                self.state = State.INIT
                self._ramp_ticks = 0

        return self.state

    def outputs(self) -> FsmOutputs:
        s = self.state
        return FsmOutputs(
            drive_enable=s in (State.RUN, State.FAULT),
            ramp_active=s == State.FAULT,
            brake_engaged=s not in (State.RUN, State.FAULT),
        )
