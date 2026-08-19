# robot-joint-control

[![CI](https://github.com/Jaaasperr/robot-joint-control/actions/workflows/ci.yml/badge.svg)](https://github.com/Jaaasperr/robot-joint-control/actions/workflows/ci.yml)

Closed-loop control, fault detection and safe-stop behaviour for a single
robot joint (DC motor + gearbox + link under gravity), developed the way
safety-relevant embedded software is developed:

1. **Requirements first** — [docs/requirements.md](docs/requirements.md)
   defines numbered, testable control and safety requirements.
2. **Risk-aware design** — [docs/risk_analysis.md](docs/risk_analysis.md)
   derives every fault monitor and state-machine rule from a hazard.
3. **Prototype in Python** — full plant simulation, controller and
   monitors validated against the requirements ([python_sim/](python_sim/)).
4. **Implement the deployable core in C** — PID, safety state machine and
   fault monitors re-implemented in allocation-free C99
   ([embedded_c/](embedded_c/)), with automated **Python ↔ C equivalence
   tests** proving the C behaves exactly like the validated prototype.
5. **Verify automatically** — 52 Python tests + 28 C unit tests run on
   every push via GitHub Actions.

> **Scope disclaimer**: this is a personal, educational project. It is
> structured as a demonstration of requirements-based development,
> risk-aware design and automated verification; it was **not** developed
> or certified under IEC 62304 or any other regulated process, and must
> not be used in a real device.

## System

A 2 kg link driven through a 50:1 gearbox by a brushed DC motor
(±24 V drive, 17-bit absolute joint encoder, spring-applied holding
brake), moving in a vertical plane so gravity is a real disturbance.
Control and monitoring run at a 1 kHz tick; the plant "truth" model is
integrated with RK4 at 10 kHz.

```mermaid
flowchart LR
    SP[setpoint] --> POS[P position loop<br/>speed + accel limits]
    POS --> VEL[PI velocity loop<br/>anti-windup, sat ±24 V]
    VEL --> PLANT[DC motor + gearbox<br/>+ link + gravity]
    PLANT --> ENC[encoder model<br/>quantisation, jitter,<br/>freeze/dropout injection]
    ENC --> EST[velocity estimator]
    EST --> VEL
    ENC --> POS
    ENC --> MON[fault monitors<br/>debounced + latching]
    PLANT -- current --> MON
    MON -- fault word --> FSM[safety state machine]
    FSM -- drive enable / ramp / brake --> VEL
```

The safety state machine:

```mermaid
stateDiagram-v2
    [*] --> INIT
    INIT --> READY : init_ok
    READY --> RUN : start
    RUN --> READY : stop
    READY --> FAULT : fault
    RUN --> FAULT : fault
    FAULT --> SAFE_STOP : ramp done / watchdog
    SAFE_STOP --> INIT : reset AND faults cleared
```

`FAULT` is a *controlled* stop: drive voltage ramps to zero in 100 ms
(feedback-free, so it works with a dead encoder), then `SAFE_STOP`
disables the drive and engages the brake. `SAFE_STOP` is latched until an
explicit reset with a clear fault word.

The simulation exposes this recovery as `Simulation.request_reset()`.
It accepts a reset only from `SAFE_STOP`, after known injected fault
sources have been removed and motor current is below the safety limit.
The reset clears monitor latches and returns the system to `READY`
without automatically restarting motion.

## Results

Full plots and metrics: [results/summary.md](results/summary.md)
(regenerate with `python -m python_sim.run_scenarios`).

| Scenario | Outcome |
|---|---|
| 0.8 rad step against gravity | rise 0.26 s, overshoot 0.05%, steady-state error 3×10⁻⁵ rad, peak current 1.6 A (16% of trip level) |
| 3 N·m load step while holding | max deflection 0.0027 rad, no fault |
| Encoder freezes mid-motion | detected in 41 ms (frozen monitor), SAFE_STOP 101 ms later |
| Encoder dropout (reading → 0) | detected in <1 ms (implausible jump), SAFE_STOP in 4 ms |
| Joint mechanically blocked | detected in 55 ms (overcurrent), SAFE_STOP 101 ms later |

![nominal step](results/nominal_step.png)
![encoder freeze](results/encoder_freeze.png)

## Repository layout

```
├── docs/
│   ├── requirements.md        numbered requirements + traceability to tests
│   └── risk_analysis.md       hazard → mitigation → verification table
├── python_sim/                Python prototype & simulation
│   ├── motor.py               plant model (RK4, gravity, brake, stall)
│   ├── encoder.py             quantisation, jitter, failure injection
│   ├── pid.py                 reference PID (mirrored by the C code)
│   ├── controller.py          cascade loops + fault ramp-down
│   ├── fault_monitor.py       debounced latching monitors
│   ├── state_machine.py       safety FSM
│   ├── scenarios.py           declarative test/demo scenarios
│   └── run_scenarios.py       plots + metrics → results/
├── embedded_c/                deployable core in C99 (no allocation)
│   ├── include/               rjc_pid.h, rjc_fsm.h, rjc_fault_monitor.h
│   ├── src/
│   └── Makefile               make test / make shared
├── tests/
│   ├── python/                unit + scenario + Python↔C equivalence tests
│   └── c/                     C unit tests (single-header framework)
└── .github/workflows/ci.yml   Python job + C job on every push
```

## Quick start

```bash
pip install -r requirements.txt

# run the full Python test suite (equivalence tests auto-skip
# if no C compiler is on PATH)
python -m pytest tests/python

# build + run the C unit tests
make -C embedded_c test

# regenerate all plots and metrics into results/
python -m python_sim.run_scenarios
```

On Windows without gcc: `pip install ziglang` — the equivalence tests
will find and use `zig cc` automatically; for the C unit tests substitute
`python -m ziglang cc` for `cc`.

## Verification approach

- **Unit tests, twice.** The PID, FSM and fault monitors each have a
  Python and a C test suite asserting the *same behavioural contract*
  (e.g. "reset with an active fault must be ignored", "49 ticks of
  overcurrent must not trip a 50-tick debounce").
- **Scenario tests as acceptance tests.** `tests/python/test_scenarios.py`
  runs the five closed-loop scenarios and asserts the numbers required by
  docs/requirements.md (detection latency, time-to-safe-stop, overshoot…).
- **Equivalence tests.** The C sources are compiled into a shared library
  at test time and driven step-by-step against the Python reference with
  20k–50k-sample randomised sequences: PID output within 1e-9, FSM state
  and fault word bit-exact.
- **Compiler as a gate.** CI builds the C with
  `-std=c99 -Wall -Wextra -Werror -pedantic`.

### An issue the tests caught (kept as a war story)

The first anti-windup implementation used conditional integration only:
freeze the integrator when the output is saturated *and* the error pushes
further in. The C unit test `test_antiwindup_freezes_integrator` failed:
with a large `ki`, a single tick can push the integrator to 10× the
output rail *before* the freeze condition engages, delaying recovery by
~90 ms after the error reverses. Fix: clamp the integrator itself to the
output range (two-layer anti-windup), applied identically to the Python
reference and the C implementation, with regression tests in both suites.
Hazard H9 in the risk analysis tracks it.

## Known limitations

- Single joint, rigid body: no link flexibility, backlash or friction
  stiction models; gear efficiency is a constant.
- The velocity estimate comes from the same encoder the monitors watch;
  slow encoder drift would only be caught late, by the tracking monitor
  (documented as residual risk in the risk analysis).
- Monitors run in-process with the controller; a real device would host
  them independently (watchdog processor).
- Sensor jitter is a deterministic xorshift sequence, chosen for
  reproducible tests rather than statistical realism.
- The C core is exercised on a host PC, not on target hardware: no ISR
  timing, DMA encoder reads or motor drive PWM are modelled.

## License

MIT — see [LICENSE](LICENSE).
