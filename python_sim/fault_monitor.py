"""Fault detection monitors.

Every monitor follows the same debounced-threshold pattern: a violation
must persist for N consecutive control ticks before the fault latches.
This rejects single-sample glitches (encoder jitter, current spikes at
direction reversal) while bounding the detection latency to N ticks.

Latched faults are only cleared by an explicit reset, never by the
condition disappearing -- a fault that "goes away" on its own is still a
fault that must be investigated.

Mirrored in C by `embedded_c/src/rjc_fault_monitor.c`.
"""

from __future__ import annotations

from dataclasses import dataclass

# Fault word bit assignments (shared with the C implementation).
FAULT_NONE = 0x00
FAULT_OVERCURRENT = 0x01
FAULT_STALL = 0x02
FAULT_ENCODER_FROZEN = 0x04
FAULT_ENCODER_JUMP = 0x08
FAULT_TRACKING = 0x10

FAULT_NAMES = {
    FAULT_OVERCURRENT: "OVERCURRENT",
    FAULT_STALL: "STALL",
    FAULT_ENCODER_FROZEN: "ENCODER_FROZEN",
    FAULT_ENCODER_JUMP: "ENCODER_JUMP",
    FAULT_TRACKING: "TRACKING_ERROR",
}


class DebouncedMonitor:
    """Latches after ``count_needed`` consecutive violated samples."""

    def __init__(self, count_needed: int) -> None:
        self.count_needed = count_needed
        self.counter = 0
        self.latched = False

    def update(self, violated: bool) -> bool:
        if self.latched:
            return True
        if violated:
            self.counter += 1
            if self.counter >= self.count_needed:
                self.latched = True
        else:
            self.counter = 0
        return self.latched

    def reset(self) -> None:
        self.counter = 0
        self.latched = False


@dataclass
class FaultMonitorConfig:
    dt: float = 1e-3
    # Overcurrent: winding current beyond the drive's rated peak.
    i_max: float = 10.0             # [A]
    overcurrent_ticks: int = 50     # 50 ms persistence
    # Stall: high drive effort but the joint is not moving.
    stall_effort: float = 0.8       # fraction of V_max
    stall_omega: float = 0.05       # [rad/s]
    stall_ticks: int = 150          # 150 ms persistence
    # Encoder frozen: reading identical while the joint is being driven.
    frozen_effort: float = 0.3      # fraction of V_max
    frozen_ticks: int = 40          # 40 ms persistence
    # Encoder jump: physically implausible position change in one tick.
    # A single sample is enough: 0.05 rad/tick is ~50 rad/s, >15x the joint
    # speed limit, far outside anything jitter or a real move can produce.
    max_step_rad: float = 0.05      # [rad/tick]
    jump_ticks: int = 1
    # Tracking: position error beyond what any healthy move produces.
    tracking_err: float = 0.5       # [rad]
    tracking_ticks: int = 300       # 300 ms persistence
    v_max: float = 24.0


class FaultMonitor:
    def __init__(self, cfg: FaultMonitorConfig) -> None:
        self.cfg = cfg
        self.overcurrent = DebouncedMonitor(cfg.overcurrent_ticks)
        self.stall = DebouncedMonitor(cfg.stall_ticks)
        self.frozen = DebouncedMonitor(cfg.frozen_ticks)
        self.jump = DebouncedMonitor(cfg.jump_ticks)
        self.tracking = DebouncedMonitor(cfg.tracking_ticks)
        self._prev_pos = 0.0
        self._pos_initialised = False

    def update(self, current: float, pos_meas: float, omega_est: float,
               drive_v: float, pos_error: float, monitoring_enabled: bool) -> int:
        """Feed one control tick of signals; returns the latched fault word.

        ``monitoring_enabled`` is False outside RUN (e.g. during INIT there
        is no drive output, so stall/tracking conditions are meaningless).
        Latched faults are still reported when monitoring is disabled.
        """
        c = self.cfg

        if self._pos_initialised:
            delta = pos_meas - self._prev_pos
        else:
            delta = 0.0
            self._pos_initialised = True
        frozen_now = self._prev_pos == pos_meas
        self._prev_pos = pos_meas

        if monitoring_enabled:
            effort = abs(drive_v) / c.v_max
            self.overcurrent.update(abs(current) > c.i_max)
            self.stall.update(effort > c.stall_effort and abs(omega_est) < c.stall_omega)
            self.frozen.update(frozen_now and effort > c.frozen_effort)
            self.jump.update(abs(delta) > c.max_step_rad)
            self.tracking.update(abs(pos_error) > c.tracking_err)
        else:
            # A disabled interval breaks every in-progress debounce streak.
            # update(False) preserves an existing latch while clearing only
            # counters that have not yet reached their threshold.
            for monitor in (self.overcurrent, self.stall, self.frozen,
                            self.jump, self.tracking):
                monitor.update(False)

        word = FAULT_NONE
        if self.overcurrent.latched:
            word |= FAULT_OVERCURRENT
        if self.stall.latched:
            word |= FAULT_STALL
        if self.frozen.latched:
            word |= FAULT_ENCODER_FROZEN
        if self.jump.latched:
            word |= FAULT_ENCODER_JUMP
        if self.tracking.latched:
            word |= FAULT_TRACKING
        return word

    def reset(self) -> None:
        for m in (self.overcurrent, self.stall, self.frozen, self.jump, self.tracking):
            m.reset()
        self._prev_pos = 0.0
        self._pos_initialised = False


def fault_word_to_names(word: int) -> list[str]:
    return [name for bit, name in FAULT_NAMES.items() if word & bit]
