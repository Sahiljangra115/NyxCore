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

**Wraith** is a compact embedded watchdog that runs as a micro-ROS lifecycle node on an ESP32-S3 microcontroller. It scores the *behavioral metadata* of Micro XRCE-DDS topic streams (publish rate, jitter, payload variance, and sequence-gap rate) rather than message content, and infers middleware health in real time. Anomaly **scoring** runs entirely on the MCU with no host-side inference, and the device publishes a continuous anomaly score to `/diagnostics`.

> **Scope of the independence claim (read this before citing it).** In the current implementation, feature *extraction* is host-side: a ROS 2 node computes the 4-D vectors and publishes them on `/wraith/features/*`, which the MCU subscribes to. The MCU is an independent *scorer*, not yet an independent *observer*. Its own clock, power, and scheduler do make it survive host CPU starvation or a kernel panic, but in that case what it observes is the resulting silence, via the heartbeat watchdog, rather than a degradation signature. Moving feature extraction onto the device (sniffing the XRCE-DDS session directly) is the open work that would make the full independence claim true. Do not state "no host dependency" without this qualification.

**Core thesis:** ROS 2 middleware degradation is detectable from its own behavioral signatures *before* it manifests as a hard failure, and that detection is feasible within a sub-8 KB model footprint on a microcontroller-class device.

**Index Terms** - TinyML, embedded anomaly detection, micro-ROS, Micro XRCE-DDS, ROS 2 middleware reliability, on-device inference, behavioral monitoring, fault detection.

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
2. **Dual on-device scoring path.** A deterministic Mahalanobis-distance baseline for explainable, low-overhead detection, plus an offline-trained tiny autoencoder with hand-written C inference for learned scoring. Both run per message on the MCU; per-topic scores from both stages are published in `/diagnostics` key-values, so the Stage A vs Stage B ablation falls out of the logs.
3. **Lifecycle-managed deployment.** The detector is a micro-ROS managed node (`configure → activate → deactivate → cleanup`), allowing remote start/stop/reconfigure over the network without reflashing.
4. **Multi-topic aggregation with a silence watchdog.** Per-topic scores are aggregated with worst-case diagnostic leveling, and a 3 s silence timeout escalates an unresponsive topic straight to `ERROR` (`critical`), overriding its last score.
5. **Reproducible fault-injection harness.** A scripted, seeded fault campaign induces controlled degradation and replays it against the detector. See the honesty note in Section 6 on what its numbers currently do and do not measure.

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

> **Platform status (honest).** The **paper target is the ESP32-S3** (Xtensa LX7, WiFi 4, not WiFi 6). Development and testing currently run on the hardware at hand: a **plain ESP32** (Xtensa LX6, `sdkconfig` presently targets `esp32`) and an **ESP32-C6** (RISC-V, requires the `rmw_microxrcedds` patch in Section 8, applied in this tree). The firmware is target-portable ESP-IDF C with no architecture-specific code; all S3-specific numbers reported in a paper (latency, footprint, power) must be measured on an S3 before submission. Earlier design iterations targeted the C6 exclusively; the S3 was chosen for its maturity in micro-ROS support.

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

Features are computed **host-side** over a rolling window and published on `/wraith/features/<topic>` as a `std_msgs/Float32MultiArray` of exactly 4 elements; the device subscribes and scores. They are normalized on-device against per-topic bounds compiled into the firmware.

> **Calibration status.** `compute_mahalanobis.py` and `train_autoencoder.py` both consume an ESP32 serial calibration log, parsed by `wraith_common.parse_serial_log()`, which expects lines of the form `wraith: Rate: … | Jitter: … | Var: … | Gap: …`. **The firmware does not currently emit those lines**, so the calibration path has no live input and every constant in `model_params.json` / `ae_params.h` is a hand-set synthetic placeholder. Either the firmware must log the received feature vectors in that format, or the calibration scripts must be pointed at recorded bags. Until then, no constant in this repository is derived from measured traffic.

### 5.2 Anomaly scoring

**Stage A: Mahalanobis baseline (deterministic).**
Mean vector and inverse covariance are computed offline from healthy traffic and compiled into the firmware as constants (`main/model_params.h`, generated from `scripts/model_params.json`). On-device scoring is a single matrix multiply yielding a scalar distance. No on-device training, fully deterministic, easy to debug, sub-1 KB footprint. Current constants are synthetic placeholders with a diagonal covariance; real off-diagonal covariance lands with field calibration.

**Stage B: Tiny autoencoder (learned).**
A 4 → 3 → 4 autoencoder, `tanh` on the bottleneck and a linear decoder, float32 weights: **31 parameters, 124 B** (12 + 3 encoder, 12 + 4 decoder). Compiled into the firmware as constants (`main/ae_params.h`). Weights are float32 throughout; **nothing here is quantized**. Reconstruction error is the anomaly score. The forward pass is implemented manually in C; no inference framework is required at this scale. Weights are shared across topics; each topic normalizes its features into a common [0,1] space by standardizing every feature against that topic's own mean and sigma (healthy → 0.5, ±6σ → [0,1]). All three topics therefore present an identical healthy point to the shared model, which is the property that makes one set of weights valid across topics: measured healthy reconstruction error is the same 3.72e-05 for `cmd_vel`, `scan` and `odom`. Both stages run on-device per message, and both scores are published per topic in `/diagnostics` key-values, giving the built-in A/B ablation for free. **Caveat:** current weights are a synthetic placeholder drawn from the model's own distribution (the header records this in a `PROVENANCE` line); real-data retraining is the open calibration task.

Stage A validates the end-to-end pipeline; Stage B upgrades scoring quality once real traffic data is available. Total compiled model footprint is ~400 B (three Stage A models at 88 B each, plus the 124 B autoencoder), comfortably inside the sub-8 KB budget in the thesis.

### 5.3 Lifecycle state machine

```text
Unconfigured
   │ configure()    hook reserved for runtime model loading (constants are compiled in)
   ▼
Inactive
   │ activate()     reset monitor state, begin scoring and publishing
   ▼
Active             continuous inference, publishing anomaly score
   │ deactivate()   stop timer, freeze state
   ▼
Inactive
```

### 5.4 Diagnostic output

Wraith publishes `diagnostic_msgs/msg/DiagnosticStatus` on `/diagnostics` at ~1 Hz. The aggregate level is the worst per-topic level across both stages. A topic silent for more than 3 s is forced to `ERROR`, and its published scores are replaced by the sentinel `999.0` so a stale score cannot read as healthy.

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
| `compute_mahalanobis.py` | Computes mean + inverse covariance for Stage A (needs a calibration log; see Section 5.1) |
| `train_autoencoder.py` | Trains the Stage B autoencoder in PyTorch and writes `ae_params.h` (float32, no quantization) |
| `evaluate_detector.py` | Synthetic self-test of the scoring code, both stages (not an evaluation) |
| `evaluate_fault_campaign.py` | Replays `fault_campaign.csv` and reports label agreement |

The campaign injects controlled degradation (rate reduction, induced jitter, message drops, silent topics) and replays it against the detector. Intended success criterion: degradation detected within ~2–3 s of onset, with no crash and no error thrown.

> **What the current numbers do and do not mean.** Both evaluation scripts print a caveat before their results, and it is not boilerplate:
>
> - `evaluate_detector.py` generates its samples from the same means the detector uses, with fault sizes chosen relative to the detector's own thresholds. It is a regression check on the arithmetic. Its ~99.6% figure is for **Stage A alone**; the dual-stage path the firmware actually runs scores ~94.5% on the same samples, the difference being the placeholder autoencoder escalating WARN cases to ERROR. Both arms are printed so the gap stays visible.
> - `evaluate_fault_campaign.py` scores against `true_level` labels that `generate_fault_campaign_csv.py` derives by comparing the injected magnitude against Stage A's warn/error thresholds. Ground truth is a function of the detector, so its aggregate figure is a Stage-A vs Stage-A+B disagreement rate, not detection performance.
>
> **No number in this repository is a defensible detector-accuracy result yet.** That requires labels fixed by the injection design rather than by detector thresholds, and traffic that is not generated from the model's own means. Both are open work.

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
│   ├── autoencoder.c / .h       # tiny float32 autoencoder inference
│   ├── model_params.h           # generated from scripts/model_params.json
│   ├── ae_params.h              # generated by scripts/train_autoencoder.py
│   └── multi_monitor.c / .h     # multi-topic aggregation + silence watchdog
├── scripts/                     # offline training + evaluation (host-side)
│   ├── wraith_common.py         # shared parsing + model loading + header codegen
│   ├── fault_schedule.py        # single source of truth for campaign timelines
│   ├── model_params.json        # single source of truth for Stage A models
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

## 8. Known Issue (RISC-V targets, patched in this tree)

A confirmed defect in `rmw_microxrcedds` affects **RISC-V** targets (e.g. ESP32-C3 / C6). A float cast in `rmw_wait.c` triggers an illegal-instruction *Guru Meditation* crash because the FPU is inactive in that execution context:

```c
// problematic on RISC-V targets
int32_t per_session_timeout = (int32_t)((float)timeout.i32 / (float)available_contexts);
// integer-only fix (applied in this repository)
int32_t per_session_timeout = timeout.i32 / (int32_t)available_contexts;
```

The fix ships as a tracked patch file, `patches/0001-rmw_wait-riscv-integer-division.patch`, because the file it modifies cannot be committed directly: `micro_ros_src/` is gitignored by the `micro_ros_espidf_component` submodule and downloaded during the first build, so an in-place edit does not survive a fresh clone or an `idf.py fullclean`.

**If you are flashing a RISC-V target, apply it after the first build:**

```bash
idf.py build            # fetches micro_ros_src/
./patches/apply.sh      # idempotent; prints "applied" or "already"
idf.py build            # rebuild with the patch in libmicroros
```

Xtensa targets (ESP32, ESP32-S3) are unaffected either way; the fix is semantically identical there, so applying it unconditionally is harmless.

---

## 9. Quick Start

### 9.1 Build and flash

```bash
# from repository root
# pick the board you are flashing: esp32 | esp32c6 | esp32s3
# (set-target switches force a libmicroros rebuild for that architecture)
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

The host-side pipeline runs standalone; no board is needed for steps 1 and 2.

**Offline replay campaign (no hardware):**

```bash
python3 scripts/generate_fault_campaign_csv.py   # writes scripts/fault_campaign.csv (seeded)
python3 scripts/evaluate_fault_campaign.py       # replays it, prints per-topic + aggregate
python3 scripts/evaluate_detector.py             # synthetic self-test, both stages
```

**Live campaign against a board:**

```bash
# terminal 1: agent, then flash and activate the node (Sections 9.1-9.2)
# terminal 2: record
ros2 bag record -o scripts/bags/live_fault_test \
  /wraith/features/cmd_vel /wraith/features/scan /wraith/features/odom /diagnostics
# terminal 3: drive the 140 s campaign
python3 scripts/live_fault_campaign_publisher.py
# afterwards, grade the recorded bag
python3 scripts/analyze_rosbag_live.py
```

`evaluate_fault_campaign.py` scores the CSV campaign only. The live campaign is a different 140 s timeline and is graded by `analyze_rosbag_live.py`.

**Recalibrating the models** (both scripts require a positional calibration log and `--topic`, and see the calibration-status note in Section 5.1 before relying on the result):

```bash
python3 scripts/compute_mahalanobis.py <serial_log> --topic cmd_vel   # regenerates model_params.json + model_params.h
python3 scripts/train_autoencoder.py  <serial_log> --topic cmd_vel    # regenerates ae_params.h
```

Until that log exists, `--synthetic N` regenerates **placeholder** Stage B weights by drawing N healthy samples from the topic's own model. This is what the committed weights are, and the generated header records it in a `PROVENANCE` line. It exists so the weights can be regenerated when the normalization changes; it is not a substitute for calibration.

```bash
python3 scripts/train_autoencoder.py --topic cmd_vel --synthetic 4000
idf.py build                                       # constants are compiled in
```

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
| Mahalanobis baseline (Stage A) | done (active on device; constants are synthetic placeholders) |
| Tiny autoencoder path (Stage B) | done (active on device; sigma-standardized per-topic normalization, verified to put all three topics on one healthy point; weights are synthetic placeholders) |
| On-device feature extraction | **not started** (features are computed host-side; see the scope note in the Abstract) |
| Calibration pipeline wired to real traffic | **blocked** (firmware emits no parseable feature log; see Section 5.1) |
| Evaluation with detector-independent ground truth | **not started** (see Section 6) |
| Threshold / field calibration for deployment | ongoing |
| S3 hardware measurements for paper | pending (currently testing on ESP32 + C6) |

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
