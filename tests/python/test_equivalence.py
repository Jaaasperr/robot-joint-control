"""Python <-> C equivalence tests.

Builds the C sources into a shared library at test time, drives the C and
Python implementations with identical input sequences and asserts the
outputs agree. This is the evidence that `embedded_c/` implements the
algorithms that were validated in simulation.

Skipped automatically if no C compiler is available.
"""

from __future__ import annotations

import ctypes
import math
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[2]
SRC = [REPO / "embedded_c" / "src" / f for f in
       ("rjc_pid.c", "rjc_fsm.c", "rjc_fault_monitor.c")]
INCLUDE = REPO / "embedded_c" / "include"


def _compiler_cmd() -> list[str] | None:
    for cand in ("gcc", "cc", "clang"):
        if shutil.which(cand):
            return [cand]
    try:  # zig ships a C compiler and is pip-installable on any platform
        import ziglang  # noqa: F401
        return [sys.executable, "-m", "ziglang", "cc"]
    except ImportError:
        return None


@pytest.fixture(scope="module")
def librjc(tmp_path_factory):
    cc = _compiler_cmd()
    if cc is None:
        pytest.skip("no C compiler available")
    build = tmp_path_factory.mktemp("librjc")
    suffix = ".dll" if sys.platform == "win32" else ".so"
    lib_path = build / f"librjc{suffix}"
    cmd = cc + ["-std=c99", "-O2", "-shared", "-fPIC", f"-I{INCLUDE}",
                *[str(s) for s in SRC], "-o", str(lib_path)]
    subprocess.run(cmd, check=True, capture_output=True)
    return ctypes.CDLL(str(lib_path))


# --- ctypes mirrors of the C structs ------------------------------------

class CPidConfig(ctypes.Structure):
    _fields_ = [("kp", ctypes.c_double), ("ki", ctypes.c_double),
                ("kd", ctypes.c_double), ("dt", ctypes.c_double),
                ("out_min", ctypes.c_double), ("out_max", ctypes.c_double),
                ("d_tau", ctypes.c_double)]


class CPid(ctypes.Structure):
    _fields_ = [("cfg", CPidConfig), ("integ", ctypes.c_double),
                ("e_prev", ctypes.c_double), ("d_filt", ctypes.c_double),
                ("initialised", ctypes.c_bool)]


class CFsmInputs(ctypes.Structure):
    _fields_ = [("init_ok", ctypes.c_bool), ("start_req", ctypes.c_bool),
                ("stop_req", ctypes.c_bool), ("fault_word", ctypes.c_uint32),
                ("ramp_done", ctypes.c_bool), ("reset_req", ctypes.c_bool)]


class CFsm(ctypes.Structure):
    _fields_ = [("state", ctypes.c_int), ("ramp_ticks", ctypes.c_uint32),
                ("ramp_timeout_ticks", ctypes.c_uint32)]


class CDebounce(ctypes.Structure):
    _fields_ = [("count_needed", ctypes.c_uint32),
                ("counter", ctypes.c_uint32), ("latched", ctypes.c_bool)]


class CFaultConfig(ctypes.Structure):
    _fields_ = [("i_max", ctypes.c_double), ("overcurrent_ticks", ctypes.c_uint32),
                ("stall_effort", ctypes.c_double), ("stall_omega", ctypes.c_double),
                ("stall_ticks", ctypes.c_uint32),
                ("frozen_effort", ctypes.c_double), ("frozen_ticks", ctypes.c_uint32),
                ("max_step_rad", ctypes.c_double), ("jump_ticks", ctypes.c_uint32),
                ("tracking_err", ctypes.c_double), ("tracking_ticks", ctypes.c_uint32),
                ("v_max", ctypes.c_double)]


class CFaultMonitor(ctypes.Structure):
    _fields_ = [("cfg", CFaultConfig), ("overcurrent", CDebounce),
                ("stall", CDebounce), ("frozen", CDebounce),
                ("jump", CDebounce), ("tracking", CDebounce),
                ("prev_pos", ctypes.c_double), ("pos_initialised", ctypes.c_bool)]


class CFaultSignals(ctypes.Structure):
    _fields_ = [("current", ctypes.c_double), ("pos_meas", ctypes.c_double),
                ("omega_est", ctypes.c_double), ("drive_v", ctypes.c_double),
                ("pos_error", ctypes.c_double),
                ("monitoring_enabled", ctypes.c_bool)]


def xorshift(seed: int):
    """Deterministic pseudo-random stream shared by all sequences."""
    x = seed
    while True:
        x ^= (x << 13) & 0xFFFFFFFF
        x ^= x >> 17
        x ^= (x << 5) & 0xFFFFFFFF
        yield x / 0xFFFFFFFF


def test_pid_equivalence(librjc):
    from python_sim.pid import Pid, PidConfig

    librjc.rjc_pid_update.restype = ctypes.c_double
    librjc.rjc_pid_update.argtypes = [ctypes.POINTER(CPid),
                                      ctypes.c_double, ctypes.c_double]

    cfg = dict(kp=18.0, ki=220.0, kd=0.05, dt=1e-3,
               out_min=-24.0, out_max=24.0, d_tau=2e-3)
    py = Pid(PidConfig(**cfg))
    c_pid = CPid()
    librjc.rjc_pid_init(ctypes.byref(c_pid), ctypes.byref(CPidConfig(**cfg)))

    rng = xorshift(0xC0FFEE)
    for k in range(20000):
        sp = 10.0 * math.sin(k * 1e-3 * 3.0) + 4.0 * (next(rng) - 0.5)
        meas = sp * 0.8 + 8.0 * (next(rng) - 0.5)
        u_py = py.update(sp, meas)
        u_c = librjc.rjc_pid_update(ctypes.byref(c_pid), sp, meas)
        assert u_c == pytest.approx(u_py, abs=1e-9), f"diverged at tick {k}"

    assert c_pid.integ == pytest.approx(py.integ, abs=1e-9)


def test_fsm_equivalence(librjc):
    from python_sim.state_machine import FsmInputs, SafetyFsm

    librjc.rjc_fsm_step.restype = ctypes.c_int

    py = SafetyFsm(ramp_timeout_ticks=200)
    c_fsm = CFsm()
    librjc.rjc_fsm_init(ctypes.byref(c_fsm), ctypes.c_uint32(200))

    rng = xorshift(0xDEADBEEF)
    for k in range(50000):
        inp = FsmInputs(
            init_ok=next(rng) > 0.3,
            start_req=next(rng) > 0.5,
            stop_req=next(rng) > 0.9,
            fault_word=1 if next(rng) > 0.98 else 0,
            ramp_done=next(rng) > 0.7,
            reset_req=next(rng) > 0.9,
        )
        c_in = CFsmInputs(inp.init_ok, inp.start_req, inp.stop_req,
                          inp.fault_word, inp.ramp_done, inp.reset_req)
        s_py = py.step(inp)
        s_c = librjc.rjc_fsm_step(ctypes.byref(c_fsm), ctypes.byref(c_in))
        assert s_c == s_py.value, f"diverged at tick {k}"


def test_fault_monitor_equivalence(librjc):
    from python_sim.fault_monitor import FaultMonitor, FaultMonitorConfig

    librjc.rjc_fault_monitor_update.restype = ctypes.c_uint32

    py_cfg = FaultMonitorConfig()
    py = FaultMonitor(py_cfg)
    c_cfg = CFaultConfig(
        py_cfg.i_max, py_cfg.overcurrent_ticks, py_cfg.stall_effort,
        py_cfg.stall_omega, py_cfg.stall_ticks, py_cfg.frozen_effort,
        py_cfg.frozen_ticks, py_cfg.max_step_rad, py_cfg.jump_ticks,
        py_cfg.tracking_err, py_cfg.tracking_ticks, py_cfg.v_max)
    c_fm = CFaultMonitor()
    librjc.rjc_fault_monitor_init(ctypes.byref(c_fm), ctypes.byref(c_cfg))

    rng = xorshift(0xFEEDFACE)
    pos = 0.0
    for k in range(50000):
        pos += 0.002 * (next(rng) - 0.5)
        if next(rng) > 0.995:
            pos += 0.2            # occasional injected jump
        sig = dict(
            current=14.0 * (next(rng) - 0.5) * 2.0,
            pos_meas=pos,
            omega_est=2.0 * (next(rng) - 0.5),
            drive_v=48.0 * (next(rng) - 0.5),
            pos_error=1.4 * (next(rng) - 0.5),
            monitoring_enabled=next(rng) > 0.1,
        )
        w_py = py.update(**sig)
        c_sig = CFaultSignals(sig["current"], sig["pos_meas"], sig["omega_est"],
                              sig["drive_v"], sig["pos_error"],
                              sig["monitoring_enabled"])
        w_c = librjc.rjc_fault_monitor_update(ctypes.byref(c_fm),
                                              ctypes.byref(c_sig))
        assert w_c == w_py, f"diverged at tick {k}: C={w_c:#x} PY={w_py:#x}"
