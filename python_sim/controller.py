"""Joint controller: cascaded position/velocity loops plus fault ramp-down.

Structure (classic servo cascade, both loops at 1 kHz):

    theta_sp ──▶ [P position] ──omega_sp (clamped)──▶ [PI velocity] ──▶ V

The position loop converts angle error into a velocity demand, clamped to
the joint speed limit, which gives trapezoid-like moves for large steps
without a separate trajectory generator. The velocity loop does the work
of rejecting load disturbances.

In the FAULT state the controller ignores both loops and ramps the last
commanded voltage linearly to zero (``ramp_rate`` V/s). If position
feedback is broken we cannot close any loop, so an open-loop, bounded-time
voltage ramp is the safest reaction available to software; the mechanical
brake in SAFE_STOP provides the actual holding function.
"""

from __future__ import annotations

from dataclasses import dataclass

from .pid import Pid, PidConfig


@dataclass
class ControllerConfig:
    dt: float = 1e-3
    # Position loop: pure P (the velocity loop provides damping).
    kp_pos: float = 12.0            # [1/s] omega_sp per rad of error
    omega_max: float = 3.0          # joint speed limit [rad/s]
    accel_max: float = 25.0         # slew limit on omega_sp [rad/s^2]; keeps
                                    # nominal current well below the 10 A trip
                                    # while braking distance (w^2/2a = 0.18 rad)
                                    # stays inside the P-loop decel zone
    # Velocity loop PI.
    kp_vel: float = 18.0            # [V*s/rad]
    ki_vel: float = 220.0           # [V/rad]
    v_max: float = 24.0             # drive saturation [V]
    # Fault ramp-down.
    ramp_rate: float = 240.0        # [V/s] -> 24 V reaches 0 in 100 ms


class JointController:
    def __init__(self, cfg: ControllerConfig) -> None:
        self.cfg = cfg
        self.vel_pid = Pid(PidConfig(
            kp=cfg.kp_vel, ki=cfg.ki_vel, kd=0.0, dt=cfg.dt,
            out_min=-cfg.v_max, out_max=cfg.v_max))
        self.last_v = 0.0
        self.ramp_done = False
        self.omega_sp_prev = 0.0

    def reset(self) -> None:
        self.vel_pid.reset()
        self.last_v = 0.0
        self.ramp_done = False
        self.omega_sp_prev = 0.0

    def run_update(self, theta_sp: float, theta_meas: float, omega_est: float) -> float:
        """Normal RUN-state control step; returns the drive voltage."""
        c = self.cfg
        omega_sp = c.kp_pos * (theta_sp - theta_meas)
        omega_sp = max(-c.omega_max, min(c.omega_max, omega_sp))
        # Acceleration slew limit: gentle, current-bounded moves.
        d_max = c.accel_max * c.dt
        omega_sp = max(self.omega_sp_prev - d_max,
                       min(self.omega_sp_prev + d_max, omega_sp))
        self.omega_sp_prev = omega_sp
        v = self.vel_pid.update(omega_sp, omega_est)
        self.last_v = v
        self.ramp_done = False
        return v

    def fault_ramp_update(self) -> float:
        """FAULT-state step: ramp the output towards zero, feedback-free."""
        c = self.cfg
        step = c.ramp_rate * c.dt
        if self.last_v > step:
            self.last_v -= step
        elif self.last_v < -step:
            self.last_v += step
        else:
            self.last_v = 0.0
            self.ramp_done = True
        return self.last_v

    def idle_update(self) -> float:
        """Any state without drive authority: output zero, keep PID clear."""
        self.vel_pid.reset()
        self.last_v = 0.0
        self.ramp_done = False
        self.omega_sp_prev = 0.0
        return 0.0
