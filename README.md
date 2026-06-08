```text
 _   _            _____
| \ | |          /  __ \
|  \| |_   ___  _| /  \/ ___  _ __ ___
| . ` | | | \ \/ / |    / _ \| '__/ _ \
| |\  | |_| |>  <| \__/\ (_) | | |  __/
\_| \_/\__, /_/\_\\____/\___/|_|  \___|
        __/ |
       |___/
 _    _______  ___  _____ _____ _   _
| |  | | ___ \/ _ \|_   _|_   _| | | |
| |  | | |_/ / /_\ \ | |   | | | |_| |
| |/\| |    /|  _  | | |   | | |  _  |
\  /\  / |\ \| | | |_| |_  | | | | | |
 \/  \/\_| \_\_| |_/\___/  \_/ \_| |_/

  TinyML Middleware Watchdog · ESP32-S3 · micro-ROS · XRCE-DDS
```

# NyxCore / Wraith

**On-Device TinyML Anomaly Detection for XRCE-DDS Topic-Stream Health Monitoring on Resource-Constrained Microcontrollers**

<p align="left">
  <img alt="Platform" src="https://img.shields.io/badge/platform-ESP32--S3-blue">
  <img alt="Framework" src="https://img.shields.io/badge/framework-micro--ROS%20%7C%20ESP--IDF-orange">
  <img alt="RTOS" src="https://img.shields.io/badge/RTOS-FreeRTOS-green">
  <img alt="License" src="https://img.shields.io/badge/license-BSD--3--Clause-lightgrey">
  <img alt="Status" src="https://img.shields.io/badge/status-research%20prototype-yellow">
</p>

> Research artifact, IEEE-style framing. Target platform: **ESP32-S3 (Xtensa LX7, dual-core)** · micro-ROS · FreeRTOS · Micro XRCE-DDS.

---

## Abstract

Health supervision in ROS 2 robotic stacks is predominantly binary: a node is reported as *alive* or *dead*. This model is blind to the degradation regime that precedes most hard failures, where a node is alive but behaviorally unhealthy, publishing at a drifting rate, with growing inter-message jitter, unstable payload sizes, or silent message loss. These degraded states do not crash the system; they silently corrupt its model of reality until a physical fault occurs.

**Wraith** is a compact embedded watchdog that runs as an *independent* micro-ROS lifecycle node on an ESP32-S3 microcontroller. It observes the *behavioral metadata* of Micro XRCE-DDS topic streams (publish rate, jitter, payload variance, and sequence-gap rate) rather than message content, and infers middleware health in real time. Detection runs entirely on the MCU with no host dependency, and the device publishes a continuous anomaly score to `/diagnostics`. Because the watchdog sits outside the host system with its own clock, power, and scheduler, it is structurally resistant to the same conditions that degrade the middleware it monitors.

**Core thesis:** ROS 2 middleware degradation is detectable from its own behavioral signatures *before* it manifests as a hard failure, and that detection is feasible within a sub-8 KB model footprint on a microcontroller-class device.

**Index Terms** — TinyML, embedded anomaly detection, micro-ROS, Micro XRCE-DDS, ROS 2 middleware reliability, on-device inference, behavioral monitoring, fault detection.

---

## 1. Motivation and Problem Statement

ROS 2 nodes communicate over DDS topics. The standard health infrastructure distinguishes only liveness from death. There is no conventional mechanism to detect that a node is alive yet *behaviorally sick*.

Degraded-but-alive states produce real failures:

- stale sensor data fed to a controller,
- corrupted velocity estimates from irregular timing,
- a detector emitting garbage that downstream nodes treat as valid.

None of these throw an error. They corrupt the system's understanding of reality until something goes physically wrong. Wraith targets exactly this pre-failure zone, the gap between "fully working" and "crashed", by monitoring the *texture* of traffic rather than its payload.

### 1.1 Why learning over fixed thresholds

A per-signal z-score watches each feature in isolation. A learned model captures the *correlation structure* across features. The joint event "rate dropping while jitter rises simultaneously" is more diagnostic than either signal alone. That joint structure is the substantive argument for a learned detector over independent statistical thresholds.

---

## 2. Key Contributions

1. **Behavioral telemetry as an anomaly-input domain.** We formalize a 4-dimensional per-topic feature vector (rate, jitter, payload variance, gap rate) derived from XRCE-DDS stream metadata, requiring no access to message content.
2. **Dual on-device scoring path.** A deterministic Mahalanobis-distance baseline for explainable, low-overhead detection, plus an offline-trained tiny autoencoder with hand-written C inference for learned, correlation-aware scoring.
3. **Lifecycle-managed deployment.** The detector is a micro-ROS managed node (`configure → activate → deactivate → cleanup`), allowing remote start/stop/reconfigure over the network without reflashing.
4. **Multi-topic aggregation with a silence watchdog.** Per-topic scores are aggregated with worst-case diagnostic leveling, and a silence timeout escalates an unresponsive topic to a warning state.
5. **Reproducible fault-injection evaluation.** A scripted fault campaign induces controlled degradation and measures detector response, included in this repository for reproducibility.

---

## 3. System Architecture

```text
┌──────────────────────────────────────────┐
│               ROS 2 Host                  │
│  /wraith/features/cmd_vel                 │
│  /wraith/features/scan        ─────►  micro-ROS Agent (UDP)
│  /wraith/features/odom                    │
└──────────────────────────────────────────┘
                                            │ WiFi / UDP
                                  ┌─────────▼───────────────┐
                                  │  ESP32-S3 (Xtensa LX7)  │
                                  │      Wraith Node        │
                                  │  - Feature ingestion    │
                                  │  - Anomaly scoring      │
                                  │  - Silence watchdog     │
                                  │  - /diagnostics publish │
                                  └─────────┬───────────────┘
                                            │
                                  /diagnostics → nominal | degraded | critical
```

The MCU is not merely the compute platform; it is the *independent observer*. Its separation from the host is the structural property that makes the watchdog trustworthy under host-side degradation.

---

## 4. Hardware Platform

**Target:** ESP32-S3 (Xtensa LX7, dual-core).

| Spec | Value | Project relevance |
|---|---|---|
| MCU | ESP32-S3 | Xtensa LX7, mature micro-ROS support |
| Architecture | Dual-core Xtensa LX7 @ up to 240 MHz | Vector (SIMD) extensions available; ample headroom for tiny inference |
| SRAM | 512 KB internal | Tight but workable (see budget below) |
| Flash / PSRAM | External QSPI flash, optional PSRAM | Firmware + model-weight partition |
| Wireless | WiFi 4 (802.11 b/g/n, 2.4 GHz) + BLE 5 | UDP transport to the micro-ROS Agent |
| USB | USB-OTG / USB-Serial-JTAG | Flashing and serial monitoring |

> **Note on the platform change.** Earlier design iterations targeted the ESP32-C6 (RISC-V). The current target is the ESP32-S3, which is **Xtensa LX7, not RISC-V**, and is **WiFi 4, not WiFi 6**. Architecture-specific claims in this document reflect the S3. See Section 8 for one consequence of this change.

### 4.1 Approximate SRAM budget

| Component | ~Usage |
|---|---|
| FreeRTOS kernel + task stacks | ~40 KB |
| micro-ROS runtime (rcl/rclc) | ~80–100 KB |
| XRCE-DDS session + buffers | ~30 KB |
| WiFi stack | ~60–80 KB |
| Application (features, model, scratch) | ~80–100 KB budget |

512 KB is sufficient but leaves no slack; every buffer size is a design decision.

---

## 5. Methodology

### 5.1 Feature vector (4-D, per monitored topic)

Computed over a rolling window (~1 s):

| # | Feature | Symbol | Unit | Definition |
|---|---|---|---|---|
| 1 | Publish rate | `rate_hz` | Hz | messages received per second in the window |
| 2 | Inter-message jitter | `jitter_ms` | ms | standard deviation of inter-arrival times |
| 3 | Payload variance | `payload_var` | bytes² | variance of serialized message sizes |
| 4 | Sequence gap rate | `gap_rate` | fraction [0,1] | fraction of missing sequence numbers (0 = no drops) |

Features are normalized against bounds established during a calibration pass before inference.

### 5.2 Anomaly scoring

**Stage A — Mahalanobis baseline (deterministic).**
Mean vector and inverse covariance are computed offline from healthy traffic and stored as a small constant block in flash. On-device scoring is a single matrix multiply yielding a scalar distance. No on-device training, fully deterministic, easy to debug, sub-1 KB footprint.

**Stage B — Tiny autoencoder (learned).**
A 4 → 3 → 4 autoencoder with tanh activations and int8 weights (~100 parameters, < 512 B). Trained offline on collected healthy traffic, quantized, and written to flash. Reconstruction error is the anomaly score. The forward pass is implemented manually in C; no inference framework is required at this scale.

Stage A validates the end-to-end pipeline; Stage B upgrades scoring quality once real traffic data is available. Total model footprint stays under 8 KB.

### 5.3 Lifecycle state machine

```text
Unconfigured
   │ configure()    load model weights from flash into RAM
   ▼
Inactive
   │ activate()     start feature-extraction timer, begin monitoring
   ▼
Active             continuous inference, publishing anomaly score
   │ deactivate()   stop timer, freeze state
   ▼
Inactive
```

### 5.4 Diagnostic output

Wraith publishes `diagnostic_msgs/msg/DiagnosticStatus` on `/diagnostics` at ~1 Hz. The aggregate level is the worst per-topic level, with silence timeouts escalating to a warning.

| Level | Message |
|---|---|
| `OK` | `nominal` |
| `WARN` | `degraded` |
| `ERROR` | `critical` |

This integrates with existing ROS 2 diagnostic infrastructure without modification.

---

## 6. Experimental Setup and Fault-Injection Campaign

Reproducible evaluation lives in [`scripts/`](scripts/):

| Script | Role |
|---|---|
| `mock_telemetry_publisher.py` | Synthetic healthy/anomalous telemetry generator |
| `generate_fault_campaign_csv.py` | Builds the structured fault schedule (`fault_campaign.csv`) |
| `live_fault_campaign_publisher.py` | Replays the campaign as live ROS 2 traffic |
| `analyze_rosbag_live.py` | Live analysis of recorded traffic |
| `compute_mahalanobis.py` | Computes mean + inverse covariance for Stage A |
| `train_autoencoder.py` | Trains and quantizes the Stage B autoencoder |
| `evaluate_detector.py` | Scores detector output against ground truth |
| `evaluate_fault_campaign.py` | Aggregates campaign-level detection metrics |

The campaign injects controlled degradation (rate reduction, induced jitter, message drops, silent topics) and measures whether the on-device score crosses the WARN threshold within the response window. Intended success criterion: degradation detected within ~2–3 s of onset, with no crash and no error thrown.

---

## 7. Repository Structure

```text
.
├── README.md
├── LICENSE                      # BSD-3-Clause
├── CITATION.cff
├── CONTRIBUTING.md
├── CMakeLists.txt               # ESP-IDF top-level
├── sdkconfig                    # build configuration
├── main/                        # firmware (ESP-IDF component)
│   ├── wraith.c                 # lifecycle node entry point
│   ├── anomaly.c / .h           # Mahalanobis baseline
│   ├── autoencoder.c / .h       # tiny int8 autoencoder inference
│   └── multi_monitor.c / .h     # multi-topic aggregation + silence watchdog
├── scripts/                     # offline training + evaluation (host-side)
│   ├── mock_telemetry_publisher.py
│   ├── live_fault_campaign_publisher.py
│   ├── generate_fault_campaign_csv.py
│   ├── analyze_rosbag_live.py
│   ├── compute_mahalanobis.py
│   ├── train_autoencoder.py
│   ├── evaluate_detector.py
│   └── evaluate_fault_campaign.py
└── components/
    └── micro_ros_espidf_component/   # micro-ROS client (third-party)
```

---

## 8. Known Issue (RISC-V only, not applicable to ESP32-S3)

A confirmed defect in `rmw_microxrcedds` affects **RISC-V** targets (e.g. ESP32-C3 / C6). A float cast in `rmw_wait.c` triggers an illegal-instruction *Guru Meditation* crash because the FPU is inactive in that execution context:

```c
// problematic on RISC-V targets
int32_t per_session_timeout = (int32_t)((float)timeout.i32 / (float)available_contexts);
// integer-only fix
int32_t per_session_timeout = timeout.i32 / available_contexts;
```

The current target, **ESP32-S3, is Xtensa, not RISC-V**, so this specific crash does not apply. The note is retained for anyone porting Wraith back to a RISC-V ESP32. Verify your `rmw_microxrcedds` revision before long stability runs regardless.

---

## 9. Quick Start

### 9.1 Build and flash

```bash
# from repository root
idf.py set-target esp32s3
idf.py build
idf.py flash monitor
```

### 9.2 Start the micro-ROS Agent

```bash
docker run -it --rm --net=host microros/micro-ros-agent:kilted udp4 --port 8888 -v6
```

### 9.3 Publish test telemetry

```bash
python3 scripts/mock_telemetry_publisher.py
```

Inject scenarios:

```bash
python3 scripts/mock_telemetry_publisher.py --anomaly-topic scan
python3 scripts/mock_telemetry_publisher.py --silent-topic odom
```

### 9.4 Observe diagnostics

```bash
ros2 topic echo /diagnostics
```

---

## 10. Toolchain and Dependencies

| Tool | Purpose |
|---|---|
| ESP-IDF v5.2+ | Firmware build system |
| `micro_ros_espidf_component` | micro-ROS client library |
| micro-ROS Agent (Docker) | Host-side DDS bridge |
| ROS 2 (Jazzy / Kilted) | Topic inspection, lifecycle management |
| Python + numpy + PyTorch | Offline training and quantization |
| `idf.py monitor` | Serial debugging |

---

## 11. Reproducing the Results

1. Build and flash the firmware (Section 9.1), or run the host-side pipeline standalone.
2. Compute the Stage A statistics: `python3 scripts/compute_mahalanobis.py`.
3. (Optional) Train Stage B: `python3 scripts/train_autoencoder.py`.
4. Run the fault campaign: `python3 scripts/live_fault_campaign_publisher.py`.
5. Score the run: `python3 scripts/evaluate_fault_campaign.py`.

---

## 12. Security Notes

- Never hardcode WiFi credentials, API tokens, or secrets in firmware or scripts.
- Use environment variables / shell exports for local configuration.
- Audit staged diffs and commit history for accidental secret leakage before pushing.

---

## 13. Project Status

| Component | Status |
|---|---|
| Lifecycle node integration | done |
| Multi-topic monitoring | done |
| Silence watchdog + aggregation | done |
| Mahalanobis baseline (Stage A) | done |
| Tiny autoencoder path (Stage B) | done |
| Threshold / field calibration for deployment | ongoing |

---

## 14. Citation

If you use this work, please cite it via [`CITATION.cff`](CITATION.cff) or:

```bibtex
@misc{jangra2026wraith,
  author = {Jangra, Sahil},
  title  = {{NyxCore/Wraith}: On-Device TinyML Anomaly Detection for
            XRCE-DDS Topic-Stream Health Monitoring on Microcontrollers},
  year   = {2026},
  howpublished = {\url{https://github.com/Sahiljangra115/NyxCore}}
}
```

---

## 15. Contributing

Contributions are welcome. See [`CONTRIBUTING.md`](CONTRIBUTING.md).

## 16. License

Released under the **BSD-3-Clause** license. See [`LICENSE`](LICENSE).

<!--
SEO metadata (hidden in rendered Markdown):
ESP32-S3 anomaly detection
micro-ROS watchdog
XRCE-DDS health monitoring
ROS 2 middleware diagnostics
TinyML on microcontroller
FreeRTOS anomaly scoring
Mahalanobis embedded inference
ROS2 jitter detection
embedded ROS2 anomaly detector
microcontroller middleware reliability
DDS topic stream anomaly detection
-->
