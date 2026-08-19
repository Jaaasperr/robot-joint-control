"""Unit tests for the fault monitors (mirrors tests/c/test_fault_monitor.c)."""

from python_sim.fault_monitor import (FAULT_ENCODER_FROZEN, FAULT_ENCODER_JUMP,
                                      FAULT_NONE, FAULT_OVERCURRENT,
                                      FAULT_STALL, FAULT_TRACKING,
                                      DebouncedMonitor, FaultMonitor,
                                      FaultMonitorConfig)


def healthy(**kw) -> dict:
    sig = dict(current=1.0, pos_meas=0.0, omega_est=0.5, drive_v=2.0,
               pos_error=0.01, monitoring_enabled=True)
    sig.update(kw)
    return sig


def test_debounce_below_threshold_no_trip():
    m = DebouncedMonitor(5)
    for _ in range(4):
        assert not m.update(True)
    assert not m.update(False)      # healthy sample resets the streak
    for _ in range(4):
        assert not m.update(True)


def test_debounce_trips_and_latches():
    m = DebouncedMonitor(3)
    m.update(True)
    m.update(True)
    assert m.update(True)
    assert m.update(False)          # condition clearing keeps the latch
    m.reset()
    assert not m.update(False)


def test_overcurrent_detection_and_transient_tolerance():
    cfg = FaultMonitorConfig()
    fm = FaultMonitor(cfg)
    sig = healthy(current=12.0)
    word = FAULT_NONE
    for k in range(cfg.overcurrent_ticks):
        sig["pos_meas"] += 0.001
        word = fm.update(**sig)
    assert word == FAULT_OVERCURRENT

    # A transient one tick shorter than the debounce must not trip.
    fm = FaultMonitor(cfg)
    sig = healthy(current=15.0)
    for k in range(cfg.overcurrent_ticks - 1):
        sig["pos_meas"] += 0.001
        fm.update(**sig)
    sig["current"] = 1.0
    sig["pos_meas"] += 0.001
    assert fm.update(**sig) == FAULT_NONE


def test_stall_detection():
    cfg = FaultMonitorConfig()
    fm = FaultMonitor(cfg)
    sig = healthy(drive_v=22.0, omega_est=0.0)
    word = FAULT_NONE
    for _ in range(cfg.stall_ticks):
        sig["pos_meas"] += 0.0001
        word = fm.update(**sig)
    assert word & FAULT_STALL


def test_frozen_encoder_detection():
    cfg = FaultMonitorConfig()
    fm = FaultMonitor(cfg)
    sig = healthy(pos_meas=0.7, drive_v=12.0, omega_est=1.0)
    word = FAULT_NONE
    for _ in range(cfg.frozen_ticks + 1):
        word = fm.update(**sig)
    assert word & FAULT_ENCODER_FROZEN


def test_frozen_not_tripped_when_parked():
    fm = FaultMonitor(FaultMonitorConfig())
    sig = healthy(pos_meas=0.7, drive_v=1.5)
    word = FAULT_NONE
    for _ in range(500):
        word = fm.update(**sig)
    assert word == FAULT_NONE


def test_encoder_jump_detection():
    fm = FaultMonitor(FaultMonitorConfig())
    fm.update(**healthy(pos_meas=0.5))
    assert fm.update(**healthy(pos_meas=0.0)) & FAULT_ENCODER_JUMP


def test_first_sample_not_a_jump():
    fm = FaultMonitor(FaultMonitorConfig())
    assert fm.update(**healthy(pos_meas=2.0)) == FAULT_NONE


def test_tracking_error_detection():
    cfg = FaultMonitorConfig()
    fm = FaultMonitor(cfg)
    sig = healthy(pos_error=0.8)
    word = FAULT_NONE
    for _ in range(cfg.tracking_ticks):
        sig["pos_meas"] += 0.001
        word = fm.update(**sig)
    assert word & FAULT_TRACKING


def test_monitoring_disabled_gates_detection():
    fm = FaultMonitor(FaultMonitorConfig())
    sig = healthy(current=50.0, monitoring_enabled=False)
    word = FAULT_NONE
    for _ in range(1000):
        word = fm.update(**sig)
    assert word == FAULT_NONE


def test_monitoring_disabled_breaks_partial_debounce_streak():
    cfg = FaultMonitorConfig(overcurrent_ticks=3)
    fm = FaultMonitor(cfg)
    sig = healthy(current=50.0)

    for _ in range(2):
        sig["pos_meas"] += 0.001
        assert fm.update(**sig) == FAULT_NONE
    assert fm.overcurrent.counter == 2

    sig["monitoring_enabled"] = False
    sig["pos_meas"] += 0.001
    assert fm.update(**sig) == FAULT_NONE
    assert fm.overcurrent.counter == 0

    sig["monitoring_enabled"] = True
    sig["pos_meas"] += 0.001
    assert fm.update(**sig) == FAULT_NONE


def test_reset_clears_latches():
    fm = FaultMonitor(FaultMonitorConfig())
    fm.update(**healthy(pos_meas=0.5))
    assert fm.update(**healthy(pos_meas=0.0)) & FAULT_ENCODER_JUMP
    fm.reset()
    assert fm.update(**healthy()) == FAULT_NONE
