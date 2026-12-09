#!/usr/bin/env python3
"""Evaluate a raw 6x7 MoveIt Jacobian; default inputs are synthetic, not FR3 data."""

import argparse
from pathlib import Path

import numpy as np


def jacobian_metrics(jacobian, length=0.30, desired_sigma=0.10,
                     sigma_scale=0.10, epsilon=1e-6):
    """Match tracker metrics/penalties and report a separate numerical rank.

    Rows are [linear; angular], SI units, before characteristic-length scaling.
    Radians are dimensionless in this arithmetic. The rank tolerance is an
    arithmetic convention, not a process acceptance threshold.
    """
    raw = np.asarray(jacobian, dtype=float)
    if raw.shape != (6, 7) or not np.isfinite(raw).all():
        raise ValueError("Expected one finite, unscaled 6-by-7 TCP Jacobian")
    scales = np.asarray([length, desired_sigma, sigma_scale, epsilon])
    if not np.isfinite(scales).all() or np.any(scales <= 0):
        raise ValueError("Length, singular-value scales and epsilon must be positive")

    scaled = raw.copy()
    scaled[3:, :] *= length
    singular_values = np.linalg.svd(scaled, compute_uv=False)
    sigma_max, sigma_min = float(singular_values[0]), float(singular_values[-1])
    tolerance = max(scaled.shape) * np.finfo(float).eps * sigma_max
    return {
        "singular_values": singular_values,
        "sigma_min": sigma_min,
        "sigma_max": sigma_max,
        "condition_number": sigma_max / sigma_min if sigma_min > 0 else np.inf,
        "manipulability": float(np.prod(singular_values)),
        "reciprocal_cost": 1.0 / (sigma_min**2 + epsilon),
        "tracker_reciprocal_cost": sigma_scale**2 / (sigma_min**2 + epsilon),
        "margin_cost": max(0.0, 1.0 - sigma_min / desired_sigma)**2,
        "numerical_rank": int(np.count_nonzero(singular_values > tolerance)),
        "rank_tolerance": tolerance,
    }


def synthetic_raw_jacobian(spectrum, length=0.30):
    """Construct [diag(spectrum) | 0] after scaling; no FR3 FK is implied."""
    spectrum = np.asarray(spectrum, dtype=float)
    if spectrum.shape != (6,) or not np.isfinite(spectrum).all() or np.any(spectrum < 0):
        raise ValueError("Expected six finite, nonnegative synthetic singular values")
    if not np.isfinite(length) or length <= 0:
        raise ValueError("Length must be finite and positive")
    raw = np.column_stack((np.diag(spectrum), np.zeros(6)))
    raw[3:, :] /= length
    return raw


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--csv", type=Path, help="Headerless UNSCALED 6x7 Jacobian CSV")
    parser.add_argument("--length", type=float, default=0.30, help="Characteristic length in m")
    args = parser.parse_args()
    if args.csv:
        inputs = [(str(args.csv), np.loadtxt(args.csv, delimiter=","))]
    else:
        spectra = {
            "A: synthetic baseline": [1, .8, .6, .4, .3, .2],
            "B: synthetic weak direction": [1, .8, .6, .4, .3, .02],
            "C: synthetic uniform scaling of A": [.1, .08, .06, .04, .03, .02],
            "D: synthetic rank loss": [1, .8, .6, .4, .3, 0],
        }
        inputs = [(name, synthetic_raw_jacobian(s, args.length))
                  for name, s in spectra.items()]
    for name, raw in inputs:
        result = jacobian_metrics(raw, length=args.length)
        print(name)
        for key, value in result.items():
            print(f"  {key}: {value}")


if __name__ == "__main__":
    main()
