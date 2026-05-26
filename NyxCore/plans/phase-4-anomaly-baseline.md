# Phase 4 — Anomaly Baseline (Mahalanobis Distance)

## Objective

Implement the first real anomaly detection: Mahalanobis distance. Compute mean and inverse covariance from healthy data offline (Python), hardcode into firmware, score live traffic on-device. Threshold to OK/WARN/ERROR. This is where the project starts detecting real anomalies.

## Estimated Time: 5-7 days

---

## Prerequisites

- Phase 3 complete (diagnostics publishing, calibration data collected)
- Calibration log from Phase 3 (~5 minutes of healthy traffic)
- Python + numpy on Ubuntu host

---

## Concepts You Need to Understand

### What is Mahalanobis Distance?

Imagine you measured height and weight of 100 healthy adults:

```
Weight
  │     ╭──────╮
  │    ╱  ●●●●  ╲        ● = healthy sample
  │   │  ●●●●●●  │       ★ = new sample to evaluate
  │    ╲  ●●●●  ╱
  │     ╰──────╯
  │                    ★ ← far from cluster = anomalous
  └──────────────────── Height
```

**Euclidean distance** = straight line from center. Ignores correlations.
**Mahalanobis distance** = accounts for the shape (ellipse) of the distribution. "How many standard deviations away, considering correlations?"

For our 4 features `[rate, jitter, payload_var, gap_rate]`:
1. Compute **mean** of each feature from healthy data
2. Compute **covariance matrix** (4x4) — captures correlations
3. **Invert** covariance matrix
4. Distance = `sqrt((x - mean)^T * inv_cov * (x - mean))`

High distance = anomaly.

### Why Mahalanobis Over Z-Scores?

Z-score: each feature independent. Mahalanobis: "rate dropping WHILE jitter rising" is more alarming than either alone. Catches correlated anomalies.

### Storage on ESP32

```
Mean vector:        4 floats  = 16 bytes
Inverse covariance: 4x4       = 64 bytes
Thresholds:         2 floats  =  8 bytes
                    Total:    ~88 bytes
```

Tiny. Well under 1KB.

---

## Step-by-Step Execution

### Step 4.1 — Collect Healthy Baseline Data

If not done in Phase 3:

```bash
# Terminal 1: Agent
docker run -it --rm --net=host microros/micro-ros-agent:jazzy udp4 --port 8888 -v6

# Terminal 2: Healthy 30Hz publisher
ros2 topic pub /test_topic std_msgs/msg/Int32 "{data: 0}" --rate 30

# Terminal 3: Activate wraith
ros2 lifecycle set /wraith configure && ros2 lifecycle set /wraith activate

# Terminal 4: Capture serial log (5-10 minutes)
idf.py -p /dev/ttyUSB0 monitor 2>&1 | tee ~/wraith_calibration.log
```

### Step 4.2 — Compute Statistics Offline (Python)

Create `~/compute_mahalanobis.py`:

```python
import numpy as np
import sys

def parse_serial_log(filepath):
    """Parse FEATURES lines from ESP32 serial log."""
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

def main():
    if len(sys.argv) < 2:
        print("Usage: python compute_mahalanobis.py <serial_log_file>")
        sys.exit(1)

    data = parse_serial_log(sys.argv[1])
    print(f"Loaded {len(data)} samples")

    if len(data) < 10:
        print("ERROR: Need at least 10 samples")
        sys.exit(1)

    mean = np.mean(data, axis=0)
    print(f"\nMean: rate={mean[0]:.4f} jitter={mean[1]:.4f} pvar={mean[2]:.4f} gap={mean[3]:.6f}")

    cov = np.cov(data, rowvar=False)
    cov += np.eye(4) * 1e-6  # regularization

    inv_cov = np.linalg.inv(cov)

    # Validate on training data
    distances = []
    for sample in data:
        diff = sample - mean
        dist = np.sqrt(diff @ inv_cov @ diff)
        distances.append(dist)
    distances = np.array(distances)

    print(f"\nTraining distances: mean={distances.mean():.4f} std={distances.std():.4f} max={distances.max():.4f}")

    warn = np.percentile(distances, 95)
    error = np.percentile(distances, 99)
    print(f"Suggested thresholds: WARN={warn:.4f} ERROR={error:.4f}")

    # Generate C code
    print("\n// ========== PASTE INTO firmware ==========")
    print(f"static const mahalanobis_model_t anomaly_model = {{")
    print(f"    .mean = {{{mean[0]:.6f}f, {mean[1]:.6f}f, {mean[2]:.6f}f, {mean[3]:.6f}f}},")
    print(f"    .inv_cov = {{")
    for i in range(4):
        vals = ", ".join(f"{inv_cov[i][j]:.6f}f" for j in range(4))
        print(f"        {{{vals}}},")
    print(f"    }},")
    print(f"    .warn_threshold = {warn:.4f}f,")
    print(f"    .error_threshold = {error:.4f}f,")
    print(f"}};")
    print("// ==========================================")

if __name__ == '__main__':
    main()
```

Run:
```bash
pip3 install numpy
python3 ~/compute_mahalanobis.py ~/wraith_calibration.log
```

### Step 4.3 — Add Anomaly Module to Firmware

Create `main/anomaly.h`:

```c
#ifndef ANOMALY_H
#define ANOMALY_H

#include "feature_extract.h"

typedef struct {
    float mean[4];
    float inv_cov[4][4];
    float warn_threshold;
    float error_threshold;
} mahalanobis_model_t;

float mahalanobis_distance(const mahalanobis_model_t *model, const feature_vector_t *fv);
int anomaly_level(const mahalanobis_model_t *model, float distance);

#endif
```

Create `main/anomaly.c`:

```c
#include "anomaly.h"
#include <math.h>

float mahalanobis_distance(const mahalanobis_model_t *model, const feature_vector_t *fv)
{
    float diff[4];
    diff[0] = fv->rate_hz - model->mean[0];
    diff[1] = fv->jitter_ms - model->mean[1];
    diff[2] = fv->payload_var - model->mean[2];
    diff[3] = fv->gap_rate - model->mean[3];

    float result = 0.0f;
    for (int i = 0; i < 4; i++) {
        float row_sum = 0.0f;
        for (int j = 0; j < 4; j++) {
            row_sum += model->inv_cov[i][j] * diff[j];
        }
        result += diff[i] * row_sum;
    }

    return sqrtf(result > 0.0f ? result : 0.0f);
}

int anomaly_level(const mahalanobis_model_t *model, float distance)
{
    if (distance >= model->error_threshold) return 2;
    if (distance >= model->warn_threshold) return 1;
    return 0;
}
```

### Step 4.4 — Integrate into wraith.c

Add at top of wraith.c:
```c
#include "anomaly.h"

// PASTE the generated struct from Python script here:
static const mahalanobis_model_t anomaly_model = {
    .mean = {29.8f, 1.2f, 0.0f, 0.0f},  // REPLACE with your values
    .inv_cov = {
        {0.1f, 0.0f, 0.0f, 0.0f},       // REPLACE with your values
        {0.0f, 1.0f, 0.0f, 0.0f},
        {0.0f, 0.0f, 1.0f, 0.0f},
        {0.0f, 0.0f, 0.0f, 1.0f},
    },
    .warn_threshold = 3.0f,              // REPLACE
    .error_threshold = 5.0f,             // REPLACE
};
```

Update timer callback:
```c
void feature_timer_callback(rcl_timer_t *timer, int64_t last_call_time)
{
    (void)last_call_time;
    if (!monitoring_active) return;

    feature_vector_t fv = topic_monitor_compute(&monitor);
    float score = mahalanobis_distance(&anomaly_model, &fv);
    int level = anomaly_level(&anomaly_model, score);

    const char *level_str[] = {"OK", "WARN", "ERROR"};
    const char *msg_str[] = {"nominal", "degraded", "critical"};

    ESP_LOGI(TAG, "ANOMALY | score=%.3f | level=%s | rate=%.1f jitter=%.2f pvar=%.1f gap=%.3f",
             score, level_str[level], fv.rate_hz, fv.jitter_ms, fv.payload_var, fv.gap_rate);

    diag_msg.level = level;
    diag_msg.message.data = (char*)msg_str[level];
    diag_msg.message.size = strlen(msg_str[level]);
    diag_msg.message.capacity = diag_msg.message.size + 1;

    static diagnostic_msgs__msg__KeyValue kv[5];
    static char val_bufs[5][16];
    const char *keys[] = {"anomaly_score", "rate_hz", "jitter_ms", "payload_var", "gap_rate"};
    float vals[] = {score, fv.rate_hz, fv.jitter_ms, fv.payload_var, fv.gap_rate};

    for (int i = 0; i < 5; i++) {
        kv[i].key.data = (char*)keys[i];
        kv[i].key.size = strlen(keys[i]);
        kv[i].key.capacity = kv[i].key.size + 1;
        snprintf(val_bufs[i], sizeof(val_bufs[i]), "%.3f", vals[i]);
        kv[i].value.data = val_bufs[i];
        kv[i].value.size = strlen(val_bufs[i]);
        kv[i].value.capacity = kv[i].value.size + 1;
    }

    diag_msg.values.data = kv;
    diag_msg.values.size = 5;
    diag_msg.values.capacity = 5;

    RCSOFTCHECK(rcl_publish(&diag_publisher, &diag_msg, NULL));
}
```

### Step 4.5 — Update CMakeLists.txt

```cmake
idf_component_register(
    SRCS "wraith.c" "feature_extract.c" "anomaly.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES micro_ros_espidf_component
)
```

### Step 4.6 — Test Anomaly Detection

```bash
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

**Test 1: Healthy (expect OK)**
```bash
ros2 topic pub /test_topic std_msgs/msg/Int32 "{data: 0}" --rate 30
```
Expected: score near 0, level OK.

**Test 2: Rate drop (expect WARN/ERROR)**
```bash
ros2 topic pub /test_topic std_msgs/msg/Int32 "{data: 0}" --rate 15
```
Expected: score rises, level WARN or ERROR.

**Test 3: Complete silence**
Stop publisher. Expected: score very high, ERROR.

**Test 4: Recovery**
Restart 30Hz. Expected: score back to ~0 within 3-5 seconds.

---

## Success Criteria

- [ ] Mahalanobis constants generated from real calibration data
- [ ] Distance computation runs on ESP32
- [ ] Healthy traffic → score near 0 → OK
- [ ] Rate degradation → score rises → WARN
- [ ] Severe degradation → ERROR
- [ ] Recovery detected within 3-5 seconds
- [ ] Model < 100 bytes in flash
- [ ] No latency impact on 1Hz timer

---

## Troubleshooting

### Score always 0
Check mean and inv_cov aren't all zero. Print diff[] values.

### Score is NaN/Inf
Singular covariance → increase regularization in Python (`1e-4` instead of `1e-6`).

### Thresholds too sensitive/loose
Re-run with more data. Adjust manually: WARN ~2-3 sigma, ERROR ~4-5 sigma.

### Score doesn't change with degradation
Features might not be updating. Verify Phase 2 still works.
