"""Closed-loop simulation harness.

Wires together plant, encoder, velocity estimator, fault monitors, safety
FSM and controller, and executes scenarios described declaratively as a
setpoint profile plus a list of timed events (fault injections, load
steps, operator requests).

Timing: control loop at 1 kHz; plant integrated with 10 RK4 sub-steps of
0.1 ms per control tick, matching a typical embedded servo tick rate.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Callable

from .controller import ControllerConfig, JointController
from .encoder import Encoder, EncoderMode, VelocityEstimator
from .fault_monitor import FaultMonitor, FaultMonitorConfig
from .motor import Motor, MotorParams
from .state_machine import FsmInputs, SafetyFsm, State


@dataclass
class Event:
    """A timed action applied to the simulation (fault injection, load
    change, operator request). ``action`` receives the Simulation."""
    time: float
    action: Callable[["Simulation"], None]
    label: str = ""


@dataclass
class Scenario:
    name: str
    duration: float
    setpoint: Callable[[float], float]      # t -> theta_sp [rad]
    events: list[Event] = field(default_factory=list)
    description: str = ""


@dataclass
class Log:
    t: list[float] = field(default_factory=list)
    theta_true: list[float] = field(default_factory=list)
    theta_meas: list[float] = field(default_factory=list)
    theta_sp: list[float] = field(default_factory=list)
    omega_true: list[float] = field(default_factory=list)
    omega_est: list[float] = field(default_factory=list)
    current: list[float] = field(default_factory=list)
    voltage: list[float] = field(default_factory=list)
    state: list[int] = field(default_factory=list)
    fault_word: list[int] = field(default_factory=list)


class Simulation:
    CONTROL_DT = 1e-3
    PHYSICS_SUBSTEPS = 10

    def __init__(self,
                 motor_params: MotorParams | None = None,
                 controller_cfg: ControllerConfig | None = None,
                 monitor_cfg: FaultMonitorConfig | None = None) -> None:
        self.motor = Motor(params=motor_params or MotorParams())
        self.encoder = Encoder()
        self.vel_est = VelocityEstimator(dt=self.CONTROL_DT)
        self.controller = JointController(controller_cfg or ControllerConfig())
        self.monitor = FaultMonitor(monitor_cfg or FaultMonitorConfig())
        self.fsm = SafetyFsm()
        self.tau_ext = 0.0
        self.start_requested = True     # scenarios auto-start unless overridden
        self.stop_requested = False
        self.reset_requested = False

    # -- event helpers used by scenarios ---------------------------------
    def inject_encoder_freeze(self) -> None:
        self.encoder.mode = EncoderMode.FROZEN

    def inject_encoder_dropout(self) -> None:
        self.encoder.mode = EncoderMode.DROPOUT

    def restore_encoder(self) -> None:
        self.encoder.mode = EncoderMode.OK

    def inject_block(self) -> None:
        self.motor.blocked = True

    def release_block(self) -> None:
        self.motor.blocked = False

    def set_load(self, tau: float) -> None:
        self.tau_ext = tau

    def request_reset(self) -> None:
        """Request a one-shot operator reset after the fault source is clear.

        Reset is deliberately rejected while a known injected fault remains
        or while current is still above the safe threshold.  Clearing the
        latches also cancels auto-start, so recovery stops in READY and needs
        a fresh start request.
        """
        if self.fsm.state is not State.SAFE_STOP:
            raise RuntimeError("reset is only permitted from SAFE_STOP")
        if self.encoder.mode is not EncoderMode.OK:
            raise RuntimeError("clear the encoder fault before reset")
        if self.motor.blocked:
            raise RuntimeError("release the mechanical block before reset")
        if abs(self.motor.state.i) > self.monitor.cfg.i_max:
            raise RuntimeError("wait for motor current to return below the limit")

        self.monitor.reset()
        self.reset_requested = True
        self.start_requested = False

    # -- main loop --------------------------------------------------------
    def run(self, scenario: Scenario) -> Log:
        log = Log()
        events = sorted(scenario.events, key=lambda e: e.time)
        next_event = 0
        n_ticks = int(round(scenario.duration / self.CONTROL_DT))
        phys_dt = self.CONTROL_DT / self.PHYSICS_SUBSTEPS

        for k in range(n_ticks):
            t = k * self.CONTROL_DT

            while next_event < len(events) and events[next_event].time <= t:
                events[next_event].action(self)
                next_event += 1

            theta_sp = scenario.setpoint(t)

            # 1. Sense.
            counts = self.encoder.read_counts(self.motor.state.theta)
            theta_meas = self.encoder.counts_to_rad(counts)
            omega_est = self.vel_est.update(theta_meas)

            # 2. Monitor (enabled only when the drive has authority).
            monitoring = self.fsm.state in (State.RUN,)
            fault_word = self.monitor.update(
                current=self.motor.state.i,
                pos_meas=theta_meas,
                omega_est=omega_est,
                drive_v=self.controller.last_v,
                pos_error=theta_sp - theta_meas,
                monitoring_enabled=monitoring,
            )

            # 3. Safety state machine.
            state_before_step = self.fsm.state
            self.fsm.step(FsmInputs(
                init_ok=True,
                start_req=self.start_requested,
                stop_req=self.stop_requested,
                fault_word=fault_word,
                ramp_done=self.controller.ramp_done,
                reset_req=self.reset_requested,
            ))
            state = self.fsm.state
            if state_before_step is State.SAFE_STOP and state is State.INIT:
                self.reset_requested = False

            # 4. Act.
            if state == State.RUN:
                v = self.controller.run_update(theta_sp, theta_meas, omega_est)
            elif state == State.FAULT:
                v = self.controller.fault_ramp_update()
            else:
                v = self.controller.idle_update()

            self.motor.brake_engaged = self.fsm.outputs().brake_engaged

            # 5. Plant.
            for _ in range(self.PHYSICS_SUBSTEPS):
                self.motor.step(v, self.tau_ext, phys_dt)

            log.t.append(t)
            log.theta_true.append(self.motor.state.theta)
            log.theta_meas.append(theta_meas)
            log.theta_sp.append(theta_sp)
            log.omega_true.append(self.motor.state.omega)
            log.omega_est.append(omega_est)
            log.current.append(self.motor.state.i)
            log.voltage.append(v)
            log.state.append(state.value)
            log.fault_word.append(fault_word)

        return log
