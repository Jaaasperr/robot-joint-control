"""DC motor + gearbox + robot joint (single link in a vertical plane) plant model.

The plant is the continuous-time "truth" model of the simulation. It is
integrated with a fixed-step RK4 solver at a time step small enough to
resolve the electrical pole of the motor (L/R ~ 0.4 ms).

State vector: [i, omega, theta]
    i     : motor winding current [A]
    omega : joint angular velocity [rad/s] (load side, after gearbox)
    theta : joint angle [rad], theta = 0 means the link hangs straight down

Sign conventions:
    Positive voltage -> positive motor torque -> positive joint acceleration.
    Gravity torque -m*g*l_com*sin(theta) is restoring towards theta = 0.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


@dataclass
class MotorParams:
    """Parameters loosely based on a small brushed DC servo motor with a
    50:1 gearbox driving a 2 kg link, sized so that gravity load, current
    limits and saturation all matter in the scenarios."""

    R: float = 1.2          # winding resistance [Ohm]
    L: float = 0.5e-3       # winding inductance [H]
    Kt: float = 0.05        # torque constant [N*m/A]
    Ke: float = 0.05        # back-EMF constant [V*s/rad] (= Kt in SI)
    J_m: float = 1.0e-5     # rotor inertia [kg*m^2] (motor side)
    N: float = 50.0         # gear ratio (motor revs per joint rev)
    eta: float = 0.9        # gearbox efficiency [-]
    J_l: float = 0.045      # link + gearbox output inertia [kg*m^2] (joint side)
    b: float = 0.08         # lumped viscous friction at the joint [N*m*s/rad]
    m_link: float = 2.0     # link mass [kg]
    l_com: float = 0.15     # distance joint -> link centre of mass [m]
    g: float = 9.81         # gravity [m/s^2]
    V_max: float = 24.0     # supply voltage (drive saturation) [V]
    tau_brake: float = 8.0  # holding brake capacity at the joint [N*m]

    @property
    def J_total(self) -> float:
        """Total inertia reflected to the joint side."""
        return self.J_m * self.N ** 2 + self.J_l


@dataclass
class MotorState:
    i: float = 0.0
    omega: float = 0.0
    theta: float = 0.0


@dataclass
class Motor:
    """Fixed-step RK4 integration of the joint dynamics.

    ``blocked`` models a mechanical obstruction (stall): the joint cannot
    move, but the electrical circuit stays live, so the winding current
    rises towards V/R -- which is what the overcurrent monitor must catch.

    ``brake_engaged`` models the holding brake: if the brake torque
    capacity exceeds the net applied torque the joint is held still.
    """

    params: MotorParams = field(default_factory=MotorParams)
    state: MotorState = field(default_factory=MotorState)
    blocked: bool = False
    brake_engaged: bool = False

    def gravity_torque(self, theta: float) -> float:
        p = self.params
        return -p.m_link * p.g * p.l_com * math.sin(theta)

    def _derivatives(self, i: float, omega: float, theta: float,
                     v: float, tau_ext: float) -> tuple[float, float, float]:
        p = self.params
        # Electrical: back-EMF is proportional to *motor* speed = N * omega.
        di = (v - p.R * i - p.Ke * p.N * omega) / p.L
        if self.blocked:
            return di, 0.0, 0.0
        tau_motor = p.eta * p.N * p.Kt * i
        tau_net = tau_motor - p.b * omega + self.gravity_torque(theta) + tau_ext
        if self.brake_engaged:
            # Spring-applied friction brake: holds a (nearly) stationary
            # joint if within capacity, otherwise applies kinetic friction
            # opposing the motion until it stops.
            if abs(omega) < 1e-3 and abs(tau_net) <= p.tau_brake:
                return di, 0.0, 0.0
            tau_net -= math.copysign(p.tau_brake, omega)
        domega = tau_net / p.J_total
        return di, domega, omega

    def step(self, v: float, tau_ext: float, dt: float) -> MotorState:
        """Advance the plant by one RK4 step of length ``dt``.

        ``v`` is clamped to the physical supply rails; the controller is
        expected to saturate too, but the plant must never see more than
        the supply can deliver.
        """
        p = self.params
        v = max(-p.V_max, min(p.V_max, v))
        s = self.state
        k1 = self._derivatives(s.i, s.omega, s.theta, v, tau_ext)
        k2 = self._derivatives(s.i + 0.5 * dt * k1[0], s.omega + 0.5 * dt * k1[1],
                               s.theta + 0.5 * dt * k1[2], v, tau_ext)
        k3 = self._derivatives(s.i + 0.5 * dt * k2[0], s.omega + 0.5 * dt * k2[1],
                               s.theta + 0.5 * dt * k2[2], v, tau_ext)
        k4 = self._derivatives(s.i + dt * k3[0], s.omega + dt * k3[1],
                               s.theta + dt * k3[2], v, tau_ext)
        s.i += dt / 6.0 * (k1[0] + 2 * k2[0] + 2 * k3[0] + k4[0])
        s.omega += dt / 6.0 * (k1[1] + 2 * k2[1] + 2 * k3[1] + k4[1])
        s.theta += dt / 6.0 * (k1[2] + 2 * k2[2] + 2 * k3[2] + k4[2])
        if self.blocked or (self.brake_engaged and abs(s.omega) < 1e-3):
            s.omega = 0.0
        return s
