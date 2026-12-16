"""Frame-local geometric hypotheses for the stationary Livox experiment.

Input: one voxelized XYZ window (metres) and a ground plane ax+by+cz+d=0.
No timestamps, previous decisions or scene-specific coordinates enter the ranking.
"""
from dataclasses import dataclass
from typing import Optional, Tuple

import numpy as np
from sklearn.cluster import DBSCAN


@dataclass(frozen=True)
class Settings:
    height: float = 1.5
    perturbation: float = 0.1
    eps: float = 0.25
    min_samples: int = 5
    max_size: int = 500
    min_overlap: float = 0.5
    min_margin: float = 0.1

    def __post_init__(self):
        if not np.isfinite([self.height, self.perturbation, self.eps,
                            self.min_overlap, self.min_margin]).all():
            raise ValueError("Settings must be finite")
        if not (0 < self.perturbation < self.height and self.eps > 0):
            raise ValueError("Invalid height, perturbation or radius")
        if not (isinstance(self.min_samples, int) and isinstance(self.max_size, int)
                and 1 <= self.min_samples <= self.max_size):
            raise ValueError("Invalid cluster size limits")
        if not (0 < self.min_overlap <= 1 and 0 <= self.min_margin <= 1):
            raise ValueError("Invalid overlap or margin")


@dataclass(frozen=True)
class Candidate:
    indices: Tuple[int, ...]  # Positions in the caller's original cloud
    xyz: Tuple[float, float, float]
    height: float
    radius90: float
    overlap_low: float
    overlap_high: float
    score: float

    @property
    def stability(self):
        return min(self.overlap_low, self.overlap_high)


@dataclass(frozen=True)
class Decision:
    status: str
    selected: Optional[Candidate]
    candidates: Tuple[Candidate, ...]
    margin: Optional[float]


def _groups(points, levels, threshold, cfg):
    idx = np.flatnonzero(levels > threshold)
    if len(idx) < cfg.min_samples:
        return []
    # Canonical ordering makes DBSCAN border assignments independent of input order.
    idx = idx[np.lexsort(points[idx].T[::-1])]
    labels = DBSCAN(eps=cfg.eps, min_samples=cfg.min_samples,
                    algorithm="kd_tree", n_jobs=1).fit_predict(points[idx])
    return [frozenset(idx[labels == k].tolist()) for k in range(labels.max() + 1)]


def _best_overlap(group, others):
    return max((len(group & other) / len(group | other) for other in others),
               default=0.0)


def choose(candidates, cfg=Settings()):
    """Rank candidates, withholding coordinates on ties and unstable windows."""
    ranked = tuple(sorted(candidates, key=lambda c: (-c.score, c.xyz)))
    stable = [c for c in ranked if c.stability >= cfg.min_overlap]
    if not stable:
        return Decision("unstable" if ranked else "no_cluster", None, ranked, None)
    if len(stable) == 1:
        return Decision("selected", stable[0], ranked, None)
    margin = (stable[0].score - stable[1].score) / stable[0].score
    if margin <= 0 or margin < cfg.min_margin:
        return Decision("ambiguous", None, ranked, margin)
    return Decision("selected", stable[0], ranked, margin)


def select_candidate(xyz, plane, cfg=Settings()):
    """Select at most one candidate. A missing decision is never encoded as XYZ=0."""
    points = np.asarray(xyz, dtype=float)
    coeff = np.asarray(plane, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or not np.isfinite(points).all():
        raise ValueError("Expected a finite N x 3 array")
    if coeff.shape != (4,) or not np.isfinite(coeff).all():
        raise ValueError("Expected four finite plane coefficients")
    norm = np.linalg.norm(coeff[:3])
    if not np.isfinite(norm) or norm == 0 or abs(coeff[2]) <= 0.8 * norm:
        raise ValueError("Expected a near-horizontal ground plane")
    coeff = coeff * (np.sign(coeff[2]) / norm)
    levels = points @ coeff[:3] + coeff[3]
    groups = [g for g in _groups(points, levels, cfg.height, cfg)
              if cfg.min_samples <= len(g) <= cfg.max_size]
    if not groups:
        return choose((), cfg)
    lower = _groups(points, levels, cfg.height - cfg.perturbation, cfg)
    upper = _groups(points, levels, cfg.height + cfg.perturbation, cfg)
    candidates = []
    for group in groups:
        idx = np.array(sorted(group))
        p = points[idx]
        order = np.lexsort(p.T[::-1])
        center = p[order].mean(axis=0)
        r90 = float(np.quantile(np.linalg.norm(p - center, axis=1), .9))
        low = _best_overlap(group, lower)
        high = _best_overlap(group, upper)
        support = len(group) / (len(group) + cfg.min_samples)
        compactness = cfg.eps / (cfg.eps + r90)
        score = min(low, high) * support * compactness
        candidates.append(Candidate(tuple(idx.tolist()), tuple(center.tolist()),
                                    float(center @ coeff[:3] + coeff[3]), r90,
                                    low, high, score))
    return choose(candidates, cfg)

