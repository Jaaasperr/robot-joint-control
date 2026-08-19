"""Discrete PID controller with output saturation, clamping anti-windup and
a first-order low-pass on the derivative term.

This module is the *reference implementation*: `embedded_c/src/rjc_pid.c`
mirrors it operation-for-operation (same order of floating point
arithmetic), and `tests/python/test_equivalence.py` asserts that both
produce bit-close results on the same input sequence.
"""

from __future__ import annotations

from dataclasses import dataclass


@dataclass
class PidConfig:
    kp: float
    ki: float
    kd: float
    dt: float
    out_min: float
    out_max: float
    d_tau: float = 0.0   # derivative low-pass time constant [s]; 0 = no filter


class Pid:
    def __init__(self, cfg: PidConfig) -> None:
        self.cfg = cfg
        self.reset()

    def reset(self) -> None:
        self.integ = 0.0
        self.e_prev = 0.0
        self.d_filt = 0.0
        self.initialised = False

    def update(self, setpoint: float, measurement: float) -> float:
        c = self.cfg
        e = setpoint - measurement

        if not self.initialised:
            self.e_prev = e
            self.initialised = True

        d_raw = (e - self.e_prev) / c.dt
        self.e_prev = e
        if c.d_tau > 0.0:
            alpha = c.dt / (c.d_tau + c.dt)
            self.d_filt = self.d_filt + alpha * (d_raw - self.d_filt)
        else:
            self.d_filt = d_raw

        u_unsat = c.kp * e + self.integ + c.kd * self.d_filt

        if u_unsat > c.out_max:
            u = c.out_max
        elif u_unsat < c.out_min:
            u = c.out_min
        else:
            u = u_unsat

        # Anti-windup, two layers:
        #  1. Conditional integration: freeze the integrator when the output
        #     is saturated and the error would push it further in.
        #  2. Integrator clamping to the output range: with a large ki a
        #     single tick can overshoot the rail before (1) engages, which
        #     would delay recovery when the error reverses.
        saturated_high = u_unsat > c.out_max and e > 0.0
        saturated_low = u_unsat < c.out_min and e < 0.0
        if not (saturated_high or saturated_low):
            self.integ = self.integ + c.ki * e * c.dt
            if self.integ > c.out_max:
                self.integ = c.out_max
            elif self.integ < c.out_min:
                self.integ = c.out_min

        return u
