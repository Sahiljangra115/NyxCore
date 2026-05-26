#!/usr/bin/env python3
import sys
import re
import numpy as np

# Regular expression to match ANSI escape codes (colors)
ANSI_ESCAPE_RE = re.compile(r'\x1B(?:[@-Z\\-_]|\[[0-?]*[ -/]*[@-~])')

def parse_serial_log(filepath):
    """Parse Rate/Jitter/Var/Gap lines from ESP32 serial calibration log."""
    features = []
    with open(filepath, 'r') as f:
        for line in f:
            # Strip color escape codes first
            clean_line = ANSI_ESCAPE_RE.sub('', line)
            
            if 'wraith: Rate:' not in clean_line:
                continue
            parts = clean_line.strip().split('|')
            if len(parts) < 4:
                continue
            try:
                # Extract rate
                rate_part = parts[0].split('Rate:')[1].replace('Hz', '').strip()
                rate = float(rate_part)
                
                # Extract jitter
                jitter_part = parts[1].split('Jitter:')[1].replace('ms', '').strip()
                jitter = float(jitter_part)
                
                # Extract variance
                var_part = parts[2].split('Var:')[1].strip()
                var = float(var_part)
                
                # Extract gap rate
                gap_part = parts[3].split('Gap:')[1].strip()
                gap = float(gap_part)
                
                features.append([rate, jitter, var, gap])
            except (ValueError, IndexError) as e:
                continue
    return np.array(features)

def main():
    if len(sys.argv) < 2:
        print("Usage: python3 compute_mahalanobis.py <serial_log_file>")
        sys.exit(1)

    filepath = sys.argv[1]
    data = parse_serial_log(filepath)
    print(f"Loaded {len(data)} samples from {filepath}")

    if len(data) < 10:
        print("ERROR: Need at least 10 samples to compute covariance safely.")
        sys.exit(1)

    mean = np.mean(data, axis=0)
    print(f"\nComputed Mean Vector:")
    print(f"  Rate:    {mean[0]:.4f} Hz")
    print(f"  Jitter:  {mean[1]:.4f} ms")
    print(f"  Var:     {mean[2]:.4f} bytes")
    print(f"  Gap:     {mean[3]:.6f}")

    # Compute covariance matrix
    cov = np.cov(data, rowvar=False)
    
    # Regularization: add physically meaningful minimum variances to diagonal
    # Rate: 1.0 (std=1Hz), Jitter: 4.0 (std=2ms), Var: 100.0 (std=10bytes), Gap: 0.01 (std=10% loss)
    min_variances = np.array([1.0, 4.0, 100.0, 0.01])
    if cov.ndim == 0 or np.all(cov == 0):
        cov = np.diag(min_variances)
    else:
        cov += np.diag(min_variances)
    
    # Invert covariance matrix
    inv_cov = np.linalg.inv(cov)

    # Validate model on training data
    distances = []
    for sample in data:
        diff = sample - mean
        dist = np.sqrt(diff @ inv_cov @ diff)
        distances.append(dist)
    distances = np.array(distances)

    print(f"\nTraining distances info:")
    print(f"  Mean: {distances.mean():.4f}")
    print(f"  Std:  {distances.std():.4f}")
    print(f"  Max:  {distances.max():.4f}")

    # Set thresholds: use percentiles if data has variance, fallback to 3.0 / 5.0 (3-sigma/5-sigma)
    warn = np.percentile(distances, 95)
    error = np.percentile(distances, 99)
    if warn < 1e-4:
        warn = 3.0
    if error < 1e-4:
        error = 5.0
        
    print(f"\nModel Thresholds:")
    print(f"  WARN (3-sigma):  {warn:.4f}")
    print(f"  ERROR (5-sigma): {error:.4f}")

    # Generate C model struct initialization
    print("\n// ========== PASTE INTO WRAITH.C ==========")
    print("static const mahalanobis_model_t anomaly_model = {")
    print(f"    .mean = {{{mean[0]:.6f}f, {mean[1]:.6f}f, {mean[2]:.6f}f, {mean[3]:.6f}f}},")
    print("    .inv_cov = {")
    for i in range(4):
        row_values = ", ".join(f"{inv_cov[i][j]:.6f}f" for j in range(4))
        print(f"        {{{row_values}}},")
    print("    },")
    print(f"    .warn_threshold = {warn:.4f}f,")
    print(f"    .error_threshold = {error:.4f}f,")
    print("};")
    print("// ==========================================\n")

if __name__ == '__main__':
    main()
