"""Quantitative metrics extracted from simulation logs."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .simulation import Log
from .state_machine import State


@dataclass
class StepMetrics:
    rise_time: float | None       # 10% -> 90% [s]
    overshoot_pct: float          # [% of step size]
    settling_time: float | None   # into +/-2% band, stays there [s]
    steady_state_err: float       # mean |error| over final 10% [rad]


def step_metrics(log: Log, step_time: float, y0: float, y1: float) -> StepMetrics:
    """Classic step-response metrics for a step from y0 to y1 at step_time."""
    span = y1 - y0
    t = log.t
    y = log.theta_true

    i0 = next(i for i, ti in enumerate(t) if ti >= step_time)

    def crossing(frac: float) -> float | None:
        target = y0 + frac * span
        for i in range(i0, len(t)):
            if (span > 0 and y[i] >= target) or (span < 0 and y[i] <= target):
                return t[i] - step_time
        return None

    t10, t90 = crossing(0.10), crossing(0.90)
    rise = t90 - t10 if (t10 is not None and t90 is not None) else None

    peak = max(y[i0:]) if span > 0 else min(y[i0:])
    overshoot = max(0.0, (peak - y1) / span * 100.0) if span != 0 else 0.0

    band = 0.02 * abs(span)
    settling = None
    for i in range(i0, len(t)):
        if all(abs(y[j] - y1) <= band for j in range(i, len(t))):
            settling = t[i] - step_time
            break

    tail = y[int(len(y) * 0.9):]
    sse = sum(abs(v - y1) for v in tail) / len(tail)
    return StepMetrics(rise, overshoot, settling, sse)


def detection_latency(log: Log, injection_time: float) -> float | None:
    """Time from fault injection to the FSM leaving RUN (entering FAULT)."""
    for ti, s in zip(log.t, log.state):
        if ti >= injection_time and s == State.FAULT.value:
            return ti - injection_time
    return None


def safe_stop_time(log: Log, injection_time: float) -> float | None:
    """Time from fault injection to reaching SAFE_STOP."""
    for ti, s in zip(log.t, log.state):
        if ti >= injection_time and s == State.SAFE_STOP.value:
            return ti - injection_time
    return None


def max_speed_after(log: Log, t_from: float) -> float:
    vals = [abs(w) for ti, w in zip(log.t, log.omega_true) if ti >= t_from]
    return max(vals) if vals else 0.0


def peak_current(log: Log) -> float:
    return max(abs(i) for i in log.current)


def disturbance_recovery(log: Log, dist_time: float, y_ref: float,
                         band: float = 0.02) -> tuple[float, float | None]:
    """(max deviation after disturbance, time to re-enter the band)."""
    i0 = next(i for i, ti in enumerate(log.t) if ti >= dist_time)
    dev = [abs(log.theta_true[i] - y_ref) for i in range(i0, len(log.t))]
    max_dev = max(dev)
    recovery = None
    for i in range(i0, len(log.t)):
        if all(abs(log.theta_true[j] - y_ref) <= band for j in range(i, len(log.t))):
            recovery = log.t[i] - dist_time
            break
    return max_dev, recovery


def is_nan_free(log: Log) -> bool:
    return not any(math.isnan(v) or math.isinf(v)
                   for series in (log.theta_true, log.omega_true, log.current, log.voltage)
                   for v in series)
