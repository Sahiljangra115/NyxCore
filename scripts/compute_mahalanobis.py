#!/usr/bin/env python3
"""
Compute Stage A Mahalanobis constants (mean + inverse covariance + thresholds)
from an ESP32 serial calibration log, for ONE topic.

Writes results into scripts/model_params.json (the single source of truth)
and regenerates main/model_params.h so firmware and evaluation scripts can
never drift apart.

Usage:
    python3 scripts/compute_mahalanobis.py <serial_log_file> --topic cmd_vel
"""

import argparse
import sys

import numpy as np

import wraith_common


def main():
    parser = argparse.ArgumentParser(description="Compute Mahalanobis model for one topic")
    parser.add_argument("logfile", help="ESP32 serial calibration log")
    parser.add_argument("--topic", required=True, choices=["cmd_vel", "scan", "odom"],
                        help="topic whose model to update")
    parser.add_argument("--dry-run", action="store_true",
                        help="print the model but do not update JSON/header")
    args = parser.parse_args()

    data = np.array(wraith_common.parse_serial_log(args.logfile))
    print(f"Loaded {len(data)} samples from {args.logfile}")

    if len(data) < 10:
        print("ERROR: Need at least 10 samples to compute covariance safely.")
        sys.exit(1)

    mean = np.mean(data, axis=0)
    print(f"\nComputed Mean Vector:")
    print(f"  Rate:    {mean[0]:.4f} Hz")
    print(f"  Jitter:  {mean[1]:.4f} ms")
    print(f"  Var:     {mean[2]:.4f} bytes")
    print(f"  Gap:     {mean[3]:.6f}")

    cov = np.cov(data, rowvar=False)

    # Regularization: add physically meaningful minimum variances to diagonal
    # Rate: 1.0 (std=1Hz), Jitter: 4.0 (std=2ms), Var: 100.0 (std=10bytes), Gap: 0.01 (std=10% loss)
    min_variances = np.array([1.0, 4.0, 100.0, 0.01])
    if cov.ndim == 0 or np.all(cov == 0):
        cov = np.diag(min_variances)
    else:
        cov += np.diag(min_variances)

    inv_cov = np.linalg.inv(cov)

    # Validate model on training data
    diffs = data - mean
    distances = np.sqrt(np.maximum(np.einsum("ij,jk,ik->i", diffs, inv_cov, diffs), 0.0))

    print(f"\nTraining distances info:")
    print(f"  Mean: {distances.mean():.4f}")
    print(f"  Std:  {distances.std():.4f}")
    print(f"  Max:  {distances.max():.4f}")

    # Thresholds: percentiles if the data has variance, fallback to 3.0 / 5.0.
    # NOTE: these come from the calibration log itself; the Phase R2 protocol
    # replaces this with a sweep on held-out clean data against a 1% FP budget.
    warn = float(np.percentile(distances, 95))
    error = float(np.percentile(distances, 99))
    if warn < 1e-4:
        warn = 3.0
    if error < 1e-4:
        error = 5.0

    print(f"\nModel Thresholds:")
    print(f"  WARN:  {warn:.4f}")
    print(f"  ERROR: {error:.4f}")

    if args.dry_run:
        print("\n--dry-run: JSON and header left untouched.")
        return

    models = wraith_common.load_models()
    models[args.topic] = {
        "mean": [float(v) for v in mean],
        "inv_cov": [[float(v) for v in row] for row in inv_cov],
        "warn_threshold": warn,
        "error_threshold": error,
    }
    wraith_common.save_models(models)
    wraith_common.write_model_header(models)

    print(f"\nUpdated {wraith_common.MODEL_JSON_PATH}")
    print(f"Regenerated {wraith_common.MODEL_HEADER_PATH}")
    print("Rebuild + flash the firmware to apply.")


if __name__ == '__main__':
    main()
