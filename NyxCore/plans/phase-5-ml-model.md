# Phase 5 — ML Model (Tiny Autoencoder)

## Objective

Replace Mahalanobis distance with a tiny int8 autoencoder (4→3→4 neurons). Train offline on healthy traffic data, quantize weights, implement manual forward pass in C on ESP32. Compare anomaly detection quality against Mahalanobis baseline. Total model must stay under 8KB.

## Estimated Time: 7-10 days (stretch goal)

---

## Prerequisites

- Phase 4 complete (Mahalanobis working, anomaly detection validated)
- Collected at least 30 minutes of healthy traffic feature data
- Python + PyTorch + numpy on Ubuntu host

---

## Concepts You Need to Understand

### What is an Autoencoder?

An autoencoder learns to compress data and reconstruct it. If trained on "healthy" data, it reconstructs healthy data well but fails on anomalous data:

```
Input (4)         Bottleneck (3)         Output (4)
┌─────┐          ┌─────┐              ┌─────┐
│ 30.0│──┐   ┌──│     │──┐       ┌──│ 29.9│  ← good reconstruction
│  1.2│──┼──▶│  │ 3   │  │──▶───┼──│  1.1│     = healthy = low error
│  0.0│──┤   │  │nodes│  │      │  │  0.1│
│  0.0│──┘   └──│     │──┘      └──│  0.0│
└─────┘          └─────┘            └─────┘

  Encoder          Latent           Decoder
  (compress)       (representation) (reconstruct)

Anomaly score = reconstruction error = ||input - output||²
```

**Healthy input** → good reconstruction → low error → OK
**Anomalous input** → bad reconstruction → high error → WARN/ERROR

### Why 4→3→4?

- **4 inputs**: feature vector (rate, jitter, payload_var, gap_rate)
- **3 hidden**: bottleneck forces compression
- **4 outputs**: reconstruct input

Total parameters:
- Encoder: 4×3 weights + 3 biases = 15
- Decoder: 3×4 weights + 4 biases = 16
- **Total: 31 parameters**

At int8: **31 bytes** for weights. Plus scale factors: ~50 bytes total. Way under 8KB.

### What is Quantization?

Convert float32 (4 bytes) to int8 (1 byte):

```
Float32:  0.7342    → 4 bytes
Int8:     94        → 1 byte  (scale = 0.0078)
Recover:  94 * 0.0078 = 0.7332  (close enough)
```

### What is tanh?

Activation function, squishes values to [-1, 1]:

```
tanh(x):
  1 │         ___________
    │       /
  0 │──────/──────────────
    │    /
 -1 │___/
    └──────────────────────
       -3  -1   0   1   3
```

Bounded output (no exploding values on MCU), symmetric around 0.

---

## Step-by-Step Execution

### Step 5.1 — Collect Training Data

Run healthy traffic for 30+ minutes:

```bash
# Terminal 1: Agent
docker run -it --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888 -v6

# Terminal 2: Stable 30Hz publisher
ros2 topic pub /test_topic std_msgs/msg/Int32 "{data: 0}" --rate 30

# Terminal 3: Activate wraith
ros2 lifecycle set /wraith configure && ros2 lifecycle set /wraith activate

# Terminal 4: Capture serial log
idf.py -p /dev/ttyUSB0 monitor 2>&1 | tee ~/wraith_training_data.log
# Let run 30+ minutes. Ctrl+C when done.
```

### Step 5.2 — Write Training Script

Create `~/train_autoencoder.py`:

```python
import numpy as np
import torch
import torch.nn as nn
import torch.optim as optim
import sys

def parse_serial_log(filepath):
    features = []
    with open(filepath, 'r') as f:
        for line in f:
            if 'FEATURES' not in line:
                continue
            parts = line.strip().split('|')
            if len(parts) < 5:
                continue
            try:
                rate = float(parts[1].split('=')[1].replace('Hz', '').strip())
                jitter = float(parts[2].split('=')[1].replace('ms', '').strip())
                pvar = float(parts[3].split('=')[1].strip())
                gap = float(parts[4].split('=')[1].strip())
                features.append([rate, jitter, pvar, gap])
            except (ValueError, IndexError):
                continue
    return np.array(features)


class TinyAutoencoder(nn.Module):
    def __init__(self):
        super().__init__()
        self.encoder = nn.Linear(4, 3)
        self.decoder = nn.Linear(3, 4)

    def forward(self, x):
        z = torch.tanh(self.encoder(x))
        return self.decoder(z)


def quantize_weights(weight_tensor):
    w = weight_tensor.numpy().flatten()
    abs_max = np.abs(w).max()
    if abs_max == 0:
        return np.zeros_like(w, dtype=np.int8), 1.0
    scale = abs_max / 127.0
    quantized = np.round(w / scale).astype(np.int8)
    return quantized, scale


def train(data_path):
    raw_data = parse_serial_log(data_path)
    print(f"Loaded {len(raw_data)} samples")

    if len(raw_data) < 50:
        print("ERROR: Need at least 50 samples (ideally 300+)")
        sys.exit(1)

    # Normalize to [0, 1]
    mins = raw_data.min(axis=0)
    ranges = raw_data.max(axis=0) - mins
    ranges[ranges == 0] = 1.0
    data = (raw_data - mins) / ranges

    # Split 80/20
    np.random.seed(42)
    idx = np.random.permutation(len(data))
    split = int(0.8 * len(data))
    train_t = torch.FloatTensor(data[idx[:split]])
    val_t = torch.FloatTensor(data[idx[split:]])

    print(f"Train: {len(train_t)}, Val: {len(val_t)}")

    model = TinyAutoencoder()
    optimizer = optim.Adam(model.parameters(), lr=0.01)
    criterion = nn.MSELoss()

    best_val = float('inf')
    patience = 50
    wait = 0

    for epoch in range(1000):
        model.train()
        optimizer.zero_grad()
        loss = criterion(model(train_t), train_t)
        loss.backward()
        optimizer.step()

        model.eval()
        with torch.no_grad():
            val_loss = criterion(model(val_t), val_t)

        if epoch % 50 == 0:
            print(f"Epoch {epoch}: train={loss.item():.6f} val={val_loss.item():.6f}")

        if val_loss < best_val:
            best_val = val_loss
            wait = 0
            best_state = model.state_dict()
        else:
            wait += 1
            if wait >= patience:
                print(f"Early stop at epoch {epoch}")
                break

    model.load_state_dict(best_state)

    # Compute thresholds
    model.eval()
    with torch.no_grad():
        all_t = torch.FloatTensor(data)
        errors = torch.sum((all_t - model(all_t)) ** 2, dim=1).numpy()

    warn = np.percentile(errors, 95)
    error = np.percentile(errors, 99)
    print(f"\nThresholds: WARN={warn:.6f} ERROR={error:.6f}")

    # Quantize
    enc_w, enc_w_s = quantize_weights(model.encoder.weight.detach())
    enc_b, enc_b_s = quantize_weights(model.encoder.bias.detach())
    dec_w, dec_w_s = quantize_weights(model.decoder.weight.detach())
    dec_b, dec_b_s = quantize_weights(model.decoder.bias.detach())

    # Generate C code
    print("\n// ========== PASTE INTO autoencoder.c ==========")
    print(f"static const float norm_min[4] = {{{mins[0]:.6f}f, {mins[1]:.6f}f, {mins[2]:.6f}f, {mins[3]:.6f}f}};")
    print(f"static const float norm_range[4] = {{{ranges[0]:.6f}f, {ranges[1]:.6f}f, {ranges[2]:.6f}f, {ranges[3]:.6f}f}};")

    enc_wr = enc_w.reshape(3, 4)
    print(f"\nstatic const float enc_w_scale = {enc_w_s:.8f}f;")
    print("static const int8_t enc_weights[3][4] = {")
    for i in range(3):
        print(f"    {{{', '.join(str(int(v)) for v in enc_wr[i])}}},")
    print("};")

    print(f"static const float enc_b_scale = {enc_b_s:.8f}f;")
    print(f"static const int8_t enc_bias[3] = {{{', '.join(str(int(v)) for v in enc_b)}}};")

    dec_wr = dec_w.reshape(4, 3)
    print(f"\nstatic const float dec_w_scale = {dec_w_s:.8f}f;")
    print("static const int8_t dec_weights[4][3] = {")
    for i in range(4):
        print(f"    {{{', '.join(str(int(v)) for v in dec_wr[i])}}},")
    print("};")

    print(f"static const float dec_b_scale = {dec_b_s:.8f}f;")
    print(f"static const int8_t dec_bias[4] = {{{', '.join(str(int(v)) for v in dec_b)}}};")

    print(f"\nstatic const float AE_WARN_THRESHOLD = {warn:.6f}f;")
    print(f"static const float AE_ERROR_THRESHOLD = {error:.6f}f;")
    print("// ================================================")

    total = 31 + 6*4 + 8*4  # weights + scales + normalization
    print(f"\nTotal model size: {total} bytes")

if __name__ == '__main__':
    if len(sys.argv) < 2:
        print("Usage: python train_autoencoder.py <serial_log>")
        sys.exit(1)
    train(sys.argv[1])
```

### Step 5.3 — Train

```bash
pip3 install torch numpy
python3 ~/train_autoencoder.py ~/wraith_training_data.log
```

### Step 5.4 — Implement Forward Pass in C

Create `main/autoencoder.h`:

```c
#ifndef AUTOENCODER_H
#define AUTOENCODER_H

#include "feature_extract.h"

float autoencoder_score(const feature_vector_t *fv);
int autoencoder_level(float score);

#endif
```

Create `main/autoencoder.c`:

```c
#include "autoencoder.h"
#include <math.h>

// REPLACE these with output from train_autoencoder.py
static const float norm_min[4] = {25.0f, 0.5f, 0.0f, 0.0f};
static const float norm_range[4] = {10.0f, 3.0f, 1.0f, 0.01f};

static const float enc_w_scale = 0.01f;
static const int8_t enc_weights[3][4] = {
    {50, -20, 10, 5},
    {-30, 60, -15, 8},
    {20, 10, 40, -25}
};
static const float enc_b_scale = 0.01f;
static const int8_t enc_bias[3] = {5, -3, 2};

static const float dec_w_scale = 0.01f;
static const int8_t dec_weights[4][3] = {
    {45, -25, 15},
    {-20, 55, 10},
    {10, -10, 35},
    {5, 8, -20}
};
static const float dec_b_scale = 0.01f;
static const int8_t dec_bias[4] = {3, -2, 1, 0};

static const float AE_WARN_THRESHOLD = 0.05f;
static const float AE_ERROR_THRESHOLD = 0.15f;

static float fast_tanh(float x)
{
    if (x > 3.0f) return 1.0f;
    if (x < -3.0f) return -1.0f;
    float x2 = x * x;
    return x * (27.0f + x2) / (27.0f + 9.0f * x2);
}

float autoencoder_score(const feature_vector_t *fv)
{
    float input[4];

    // Normalize to [0, 1]
    input[0] = (fv->rate_hz - norm_min[0]) / norm_range[0];
    input[1] = (fv->jitter_ms - norm_min[1]) / norm_range[1];
    input[2] = (fv->payload_var - norm_min[2]) / norm_range[2];
    input[3] = (fv->gap_rate - norm_min[3]) / norm_range[3];

    for (int i = 0; i < 4; i++) {
        if (input[i] < 0.0f) input[i] = 0.0f;
        if (input[i] > 1.0f) input[i] = 1.0f;
    }

    // Encoder: hidden = tanh(W * input + b)
    float hidden[3];
    for (int i = 0; i < 3; i++) {
        float sum = (float)enc_bias[i] * enc_b_scale;
        for (int j = 0; j < 4; j++) {
            sum += (float)enc_weights[i][j] * enc_w_scale * input[j];
        }
        hidden[i] = fast_tanh(sum);
    }

    // Decoder: output = W * hidden + b
    float output[4];
    for (int i = 0; i < 4; i++) {
        float sum = (float)dec_bias[i] * dec_b_scale;
        for (int j = 0; j < 3; j++) {
            sum += (float)dec_weights[i][j] * dec_w_scale * hidden[j];
        }
        output[i] = sum;
    }

    // Reconstruction error
    float error = 0.0f;
    for (int i = 0; i < 4; i++) {
        float diff = input[i] - output[i];
        error += diff * diff;
    }

    return error;
}

int autoencoder_level(float score)
{
    if (score >= AE_ERROR_THRESHOLD) return 2;
    if (score >= AE_WARN_THRESHOLD) return 1;
    return 0;
}
```

### Step 5.5 — Integrate and Compare Both Models

Update `wraith.c`:

```c
#include "anomaly.h"
#include "autoencoder.h"

void feature_timer_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)last_call_time;
    if (!monitoring_active) return;

    feature_vector_t fv = topic_monitor_compute(&monitor);

    float maha_score = mahalanobis_distance(&anomaly_model, &fv);
    int maha_level = anomaly_level(&anomaly_model, maha_score);

    float ae_score = autoencoder_score(&fv);
    int ae_level = autoencoder_level(ae_score);

    const char *lvl[] = {"OK", "WARN", "ERROR"};

    ESP_LOGI(TAG, "COMPARE | maha=%.3f(%s) ae=%.4f(%s) | rate=%.1f jitter=%.2f",
             maha_score, lvl[maha_level], ae_score, lvl[ae_level],
             fv.rate_hz, fv.jitter_ms);

    // Choose primary model for diagnostics output
    // (pick whichever performs better in testing)
}
```

Update CMakeLists.txt:
```cmake
idf_component_register(
    SRCS "wraith.c" "feature_extract.c" "anomaly.c" "autoencoder.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES micro_ros_espidf_component
)
```

### Step 5.6 — Optional: Flash Partition for Weights

Add to `partitions.csv`:
```csv
# Name,   Type, SubType, Offset,  Size
nvs,      data, nvs,     0x9000,  0x6000
phy_init, data, phy,     0xf000,  0x1000
factory,  app,  factory, 0x10000, 1M
model,    data, 0x40,    0x110000, 0x1000
```

Load weights in `on_configure()`:
```c
#include "esp_partition.h"

const esp_partition_t *part = esp_partition_find_first(
    ESP_PARTITION_TYPE_DATA, 0x40, "model");
if (part) {
    esp_partition_read(part, 0, &model_weights, sizeof(model_weights));
}
```

### Step 5.7 — Verify Model Size

```bash
idf.py size-components
# autoencoder.o should be well under 8KB
# 31 int8 weights + scales + normalization ≈ 87 bytes
```

---

## Success Criteria

- [ ] Autoencoder trained on 30+ minutes healthy data
- [ ] Validation loss converges (< 0.01)
- [ ] Quantized to int8 with acceptable accuracy
- [ ] Forward pass runs on ESP32
- [ ] Healthy → low error → OK
- [ ] Degraded → high error → WARN/ERROR
- [ ] Side-by-side comparison with Mahalanobis logged
- [ ] Total model < 8KB (should be ~100 bytes)

---

## Troubleshooting

### Training loss won't converge
- Check data for NaN/outliers. Lower learning rate to 0.001. More epochs.

### Quantized model much worse
- 31 params is very few — quantization error significant. Consider keeping float32 (only 124 bytes).

### Autoencoder worse than Mahalanobis
Normal for small models. Mahalanobis optimal for Gaussian distributions. Keep Mahalanobis as primary if it wins.

### fast_tanh inaccurate
Padé approximation good in [-3, 3]. For better accuracy, use `tanhf()` — ESP32-S3 has FPU, fast enough.
