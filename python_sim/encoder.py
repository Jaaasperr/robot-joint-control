"""Joint encoder model: quantisation, jitter and injectable failure modes.

The controller never sees the true joint angle; it sees the output of this
model. Failure modes are injected here so that the fault monitors can be
exercised against realistic symptoms:

    OK       : normal quantised reading (+/- 1 count jitter)
    FROZEN   : output stuck at the last healthy value (broken cable /
               firmware hang on the sensor node)
    DROPOUT  : output collapses to zero counts (power loss on the sensor)
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum

TWO_PI = 2.0 * math.pi


class EncoderMode(Enum):
    OK = 0
    FROZEN = 1
    DROPOUT = 2


@dataclass
class Encoder:
    counts_per_rev: int = 2 ** 17   # 17-bit absolute joint encoder
    jitter_counts: int = 1          # deterministic-seedable jitter amplitude
    mode: EncoderMode = EncoderMode.OK
    _last_counts: int = 0
    _rng_state: int = field(default=0x12345678, repr=False)

    def _next_jitter(self) -> int:
        # xorshift32: deterministic, seed-stable across runs and platforms.
        x = self._rng_state
        x ^= (x << 13) & 0xFFFFFFFF
        x ^= x >> 17
        x ^= (x << 5) & 0xFFFFFFFF
        self._rng_state = x
        return (x % (2 * self.jitter_counts + 1)) - self.jitter_counts

    def read_counts(self, theta_true: float) -> int:
        if self.mode is EncoderMode.FROZEN:
            return self._last_counts
        if self.mode is EncoderMode.DROPOUT:
            return 0
        counts = int(math.floor(theta_true / TWO_PI * self.counts_per_rev))
        counts += self._next_jitter()
        self._last_counts = counts
        return counts

    def counts_to_rad(self, counts: int) -> float:
        return counts * TWO_PI / self.counts_per_rev


@dataclass
class VelocityEstimator:
    """First-difference velocity estimate through a first-order low-pass.

    The raw finite difference of a quantised position is extremely noisy
    (one count of jitter at 1 kHz is ~0.05 rad/s of noise); the low-pass
    trades a few milliseconds of lag for a usable signal.
    """

    dt: float = 1e-3
    tau: float = 5e-3          # filter time constant [s]
    _prev_pos: float = 0.0
    _omega_f: float = 0.0
    _initialised: bool = False

    def update(self, pos: float) -> float:
        if not self._initialised:
            self._prev_pos = pos
            self._initialised = True
            return 0.0
        raw = (pos - self._prev_pos) / self.dt
        self._prev_pos = pos
        alpha = self.dt / (self.tau + self.dt)
        self._omega_f += alpha * (raw - self._omega_f)
        return self._omega_f

    def reset(self) -> None:
        self._prev_pos = 0.0
        self._omega_f = 0.0
        self._initialised = False
