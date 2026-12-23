"""Scenario-level stratified paired estimation, conditional on frozen seeds."""
from statistics import NormalDist

import numpy as np
from scipy.stats import binomtest

BOOTSTRAPS = 5000
BOOT_SEED = 206500000
PRACTICAL_PP = 2.
H4 = ("H4-101", "H4-102", "H4-103")


def bootstrap(deltas, categories, baseline=None):
    deltas = np.asarray(deltas, dtype=float)
    categories = np.asarray(categories)
    baseline = None if baseline is None else np.asarray(baseline, dtype=float)
    valid = np.isfinite(deltas)
    if baseline is not None:
        valid &= np.isfinite(baseline)
        baseline = baseline[valid]
    deltas, categories = deltas[valid], categories[valid]
    n = len(deltas)
    result = dict(n=n, estimate=None, sample_sd=None, ci95_low=None, ci95_high=None,
                  ci97_5_low=None, ci97_5_high=None, relative_pct=None,
                  relative_ci95_low=None, relative_ci95_high=None)
    if not n:
        return result
    result["estimate"] = float(deltas.mean())
    if n < 2:
        return result
    rng = np.random.default_rng(BOOT_SEED)
    selection = np.concatenate([
        rng.choice(indices, size=(BOOTSTRAPS, len(indices)), replace=True)
        for group in np.unique(categories) for indices in [np.flatnonzero(categories == group)]
    ], axis=1)
    means = deltas[selection].mean(axis=1)
    lo, hi, adjusted_lo, adjusted_hi = np.percentile(means, [2.5, 97.5, 1.25, 98.75])
    result.update(sample_sd=float(deltas.std(ddof=1)), ci95_low=float(lo), ci95_high=float(hi),
                  ci97_5_low=float(adjusted_lo), ci97_5_high=float(adjusted_hi))
    if baseline is not None and baseline.mean() > 0:
        result["relative_pct"] = float(100 * deltas.mean() / baseline.mean())
        ref = baseline[selection].mean(axis=1)
        if (ref > 0).all():
            lo, hi = np.percentile(100 * means / ref, [2.5, 97.5])
            result.update(relative_ci95_low=float(lo), relative_ci95_high=float(hi))
    return result


def wilson(success, n):
    z = NormalDist().inv_cdf(.975)
    p = success / n
    denominator = 1 + z * z / n
    center = (p + z * z / (2 * n)) / denominator
    half = z * np.sqrt((p * (1 - p) + z * z / (4 * n)) / n) / denominator
    return (0. if success == 0 else float(center - half),
            1. if success == n else float(center + half))


def discordance(ir, gazebo):
    added = int(np.sum((ir == 0) & (gazebo == 1)))
    removed = int(np.sum((ir == 1) & (gazebo == 0)))
    return dict(gazebo_only=added, ir_only=removed, matched=len(ir),
                p_mcnemar=float(binomtest(added, added + removed).pvalue) if added + removed else 1.)
