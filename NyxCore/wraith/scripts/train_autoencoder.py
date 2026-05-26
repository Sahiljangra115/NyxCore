#!/usr/bin/env python3
import sys
import re
import numpy as np
import torch
import torch.nn as nn
import torch.optim as optim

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

class TinyAutoencoder(nn.Module):
    def __init__(self):
        super().__init__()
        # Encoder: 4 inputs -> 3 bottleneck
        self.encoder = nn.Linear(4, 3)
        # Decoder: 3 bottleneck -> 4 outputs
        self.decoder = nn.Linear(3, 4)

    def forward(self, x):
        z = torch.tanh(self.encoder(x))
        return self.decoder(z)

def main():
    if len(sys.argv) < 2:
        print("Usage: python3 train_autoencoder.py <serial_log_file>")
        sys.exit(1)

    filepath = sys.argv[1]
    raw_data = parse_serial_log(filepath)
    print(f"Loaded {len(raw_data)} samples from {filepath}")

    if len(raw_data) < 10:
        print("ERROR: Need at least 10 samples to train model.")
        sys.exit(1)

    # Robust physical normalization ranges to handle zero-variance calibration data:
    # Rate: norm to [0, 40] Hz (centered around 20)
    # Jitter: norm to [0, 20] ms (healthy is 1.5)
    # Var: norm to [0, 1000] (healthy is 0)
    # Gap: norm to [0, 1.0] (healthy is 0)
    mins = np.array([0.0, 0.0, 0.0, 0.0])
    ranges = np.array([40.0, 20.0, 1000.0, 1.0])

    # Normalize data
    data = (raw_data - mins) / ranges
    data = np.clip(data, 0.0, 1.0)

    # Convert to PyTorch Tensor
    data_t = torch.FloatTensor(data)

    # Train model
    model = TinyAutoencoder()
    optimizer = optim.Adam(model.parameters(), lr=0.01)
    criterion = nn.MSELoss()

    print("Training autoencoder...")
    for epoch in range(500):
        model.train()
        optimizer.zero_grad()
        output = model(data_t)
        loss = criterion(output, data_t)
        loss.backward()
        optimizer.step()

        if (epoch + 1) % 100 == 0:
            print(f"  Epoch {epoch+1}/500, Loss: {loss.item():.6f}")

    # Compute reconstruction errors
    model.eval()
    with torch.no_grad():
        reconstructions = model(data_t)
        # Sum squared errors per sample
        errors = torch.sum((data_t - reconstructions) ** 2, dim=1).numpy()

    # Determine thresholds using percentiles
    warn_threshold = np.percentile(errors, 95)
    error_threshold = np.percentile(errors, 99)

    # Safeguard thresholds if they are extremely close to zero
    if warn_threshold < 0.005:
        warn_threshold = 0.01
    if error_threshold < 0.01:
        error_threshold = 0.03

    print(f"\nModel Thresholds:")
    print(f"  WARN:  {warn_threshold:.6f}")
    print(f"  ERROR: {error_threshold:.6f}")

    # Extract weights & biases
    enc_w = model.encoder.weight.detach().numpy()
    enc_b = model.encoder.bias.detach().numpy()
    dec_w = model.decoder.weight.detach().numpy()
    dec_b = model.decoder.bias.detach().numpy()

    print("\n// ========== PASTE INTO AUTOENCODER.C ==========")
    print(f"static const float norm_min[4] = {{{mins[0]:.6f}f, {mins[1]:.6f}f, {mins[2]:.6f}f, {mins[3]:.6f}f}};")
    print(f"static const float norm_range[4] = {{{ranges[0]:.6f}f, {ranges[1]:.6f}f, {ranges[2]:.6f}f, {ranges[3]:.6f}f}};")
    print("")
    
    print("static const float enc_weights[3][4] = {")
    for i in range(3):
        row_str = ", ".join(f"{enc_w[i][j]:.6f}f" for j in range(4))
        print(f"    {{{row_str}}},")
    print("};")
    
    enc_bias_str = ", ".join(f"{enc_b[i]:.6f}f" for i in range(3))
    print(f"static const float enc_bias[3] = {{{enc_bias_str}}};")
    print("")

    print("static const float dec_weights[4][3] = {")
    for i in range(4):
        row_str = ", ".join(f"{dec_w[i][j]:.6f}f" for j in range(3))
        print(f"    {{{row_str}}},")
    print("};")

    dec_bias_str = ", ".join(f"{dec_b[i]:.6f}f" for i in range(4))
    print(f"static const float dec_bias[4] = {{{dec_bias_str}}};")
    print("")

    print(f"static const float AE_WARN_THRESHOLD = {warn_threshold:.6f}f;")
    print(f"static const float AE_ERROR_THRESHOLD = {error_threshold:.6f}f;")
    print("// ==============================================\n")

if __name__ == '__main__':
    main()
