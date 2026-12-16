"""Causal single-object tracker for voxel cluster centroids. Units: metres, seconds.

Call step once per window (also for empty windows) with the midpoint timestamp
and the entire ordered Decision.candidates sequence from uav_candidate.
Input ranks in the output are one-based and local to the current window.
"""
from dataclasses import dataclass
from math import log
from typing import Optional, Tuple

import numpy as np


@dataclass(frozen=True)
class TrackingSettings:
    measurement_std: float = 0.25
    acceleration_psd: float = 4.0
    initial_velocity_std: float = 3.0
    gate_squared: float = 9.0
    max_residual: float = 3.0
    max_gap: float = 2.1
    seed_gap: float = 0.75
    confirmation_hits: int = 3
    min_stability: float = 0.5
    seed_margin: float = 0.1
    cost_margin: float = 0.2

    def __post_init__(self):
        positive = (self.measurement_std, self.acceleration_psd, self.initial_velocity_std,
                    self.gate_squared, self.max_residual, self.max_gap, self.seed_gap)
        if not all(np.isfinite(v) and v > 0 for v in positive):
            raise ValueError("Noise scales, gates and time limits must be positive and finite")
        if not isinstance(self.confirmation_hits, int) or self.confirmation_hits < 2:
            raise ValueError("At least two consecutive hits are required")
        if not (0 <= self.seed_margin <= 1 and 0 <= self.min_stability <= 1
                and 0 <= self.cost_margin < float('inf') and self.seed_gap <= self.max_gap):
            raise ValueError("Invalid tracking thresholds")


@dataclass(frozen=True)
class Estimate:
    time: float
    status: str
    reason: str
    segment: Optional[int] = None
    rank: Optional[int] = None
    state: Optional[Tuple[float, ...]] = None
    prediction: Optional[Tuple[float, ...]] = None
    position_std: Optional[float] = None
    age_since_hit: Optional[float] = None
    eligible: int = 0
    gated: int = 0
    residual: Optional[float] = None
    distance_squared: Optional[float] = None


def motion(dt, psd):
    """Constant velocity with white acceleration of spectral density psd."""
    eye = np.eye(3)
    f = np.eye(6)
    f[:3, 3:] = dt * eye
    q = psd * np.kron([[dt**3 / 3, dt**2 / 2], [dt**2 / 2, dt]], eye)
    return f, q


class ClusterTracker:
    """Track one hypothesis. Only 'updated' and 'predicted' have a confirmed ID."""

    def __init__(self, settings=TrackingSettings()):
        self.settings = settings
        self._r = np.eye(3) * settings.measurement_std**2
        self._time = None
        self._serial = 0
        self._clear()

    def _clear(self):
        self._x = self._p = self._last_hit = self._segment = None
        self._hits = 0

    @property
    def covariance(self):
        return None if self._p is None else self._p.copy()

    def _start(self, t, observations, reason):
        self._clear()
        order = sorted(observations, key=lambda a: -a[2])
        if not order:
            return Estimate(t, "idle", reason)
        rank, xyz, score = order[0]
        if len(order) > 1:
            gap = (score - order[1][2]) / score
            if gap <= 0 or gap < self.settings.seed_margin:
                return Estimate(t, "idle", "ambiguous_seed", eligible=len(order))
        self._x = np.r_[xyz, np.zeros(3)]
        self._p = np.diag([self.settings.measurement_std**2] * 3 +
                          [self.settings.initial_velocity_std**2] * 3)
        self._last_hit, self._hits = t, 1
        return self._result(t, "tentative", reason, rank, None, len(order), 0)

    def _result(self, t, status, reason, rank, prior, eligible, gated, residual=None, d2=None):
        return Estimate(t, status, reason, self._segment, rank, tuple(self._x.tolist()),
                        prior, float(np.sqrt(self._p[0, 0])), t - self._last_hit,
                        eligible, gated, residual, d2)

    def step(self, timestamp, candidates):
        """Use actual elapsed time and return an estimate without revising past rows."""
        t = float(timestamp)
        if not np.isfinite(t) or (self._time is not None and t <= self._time):
            raise ValueError("Expected strictly increasing finite timestamps")
        cfg = self.settings
        obs = []
        for rank, c in enumerate(candidates, 1):
            xyz = np.asarray(c.xyz, dtype=float)
            if (xyz.shape != (3,) or not np.isfinite(xyz).all() or
                    not 0 <= c.score <= 1 or not 0 <= c.stability <= 1):
                raise ValueError("Invalid centroid, stability or score")
            if c.stability >= cfg.min_stability and c.score > 0:
                obs.append((rank, xyz, float(c.score)))

        prev, self._time = self._time, t
        if self._x is None:
            return self._start(t, obs, "seed" if obs else "no_stable_group")
        timeout = cfg.max_gap if self._segment is not None else cfg.seed_gap
        if t - self._last_hit > timeout:
            return self._start(t, obs, "timeout")

        f, q = motion(t - prev, cfg.acceleration_psd)
        self._x = f @ self._x
        self._p = f @ self._p @ f.T + q
        prior = tuple(self._x[:3].tolist())
        innovation_cov = self._p[:3, :3] + self._r
        options = []
        for rank, xyz, score in obs:
            delta = xyz - self._x[:3]
            residual = float(np.linalg.norm(delta))
            d2 = float(delta @ np.linalg.solve(innovation_cov, delta))
            if d2 <= cfg.gate_squared and residual <= cfg.max_residual:
                options.append((d2 - 2*log(score), rank, delta, residual, d2))
        options.sort(key=lambda x: x[0])
        reason = None
        if not options:
            reason = "outside_gate" if obs else "no_stable_group"
        elif len(options) > 1:
            separation = options[1][0] - options[0][0]
            if separation <= 0 or separation < cfg.cost_margin:
                reason = "ambiguous_match"
        if reason:
            if self._segment is None:
                return self._start(t, obs, "seed_rejected")
            return self._result(t, "predicted", reason, None, prior, len(obs), len(options))

        _, rank, delta, residual, d2 = options[0]
        gain = np.linalg.solve(innovation_cov, self._p[:3, :]).T
        self._x += gain @ delta
        # Joseph form. H selects the first three state components.
        a = np.eye(6)
        a[:, :3] -= gain
        self._p = a @ self._p @ a.T + gain @ self._r @ gain.T
        self._p = (self._p + self._p.T) / 2
        self._hits += 1
        self._last_hit = t
        if self._hits == cfg.confirmation_hits:
            self._serial += 1
            self._segment = self._serial
        status = "updated" if self._segment is not None else "tentative"
        return self._result(t, status, "matched", rank, prior, len(obs), len(options),
                            residual, d2)

