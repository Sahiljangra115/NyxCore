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

  TinyML Middleware Watchdog · ESP32-C6 · micro-ROS · XRCE-DDS
```

# NyxCore / Wraith

**TinyML-Based Anomaly Detection for XRCE-DDS Topic Stream Health Monitoring on Microcontrollers**

> IEEE-style research project framing · ESP32-C6 · micro-ROS · FreeRTOS · XRCE-DDS

---

## Overview

Wraith is a compact embedded watchdog running as an **independent micro-ROS lifecycle node** on **ESP32-C6 (RISC-V)**. It monitors behavioral telemetry from topic streams (publish rate, jitter, payload variance, sequence gap rate) and infers middleware health in real time.

**Core thesis:** ROS 2 middleware degradation can be detected from its own behavioral signatures *before* hard failures occur.

---

## Research Motivation

Most health checks in robotic stacks are effectively binary: node alive vs node dead.
But many failures emerge as gradual middleware degradation first:

- timing drift,
- burst jitter,
- silent message loss,
- unstable payload behavior.

Wraith focuses on this pre-failure zone.

### Why this is different

1. **Monitoring target is middleware behavior, not physical sensor values.**
2. **Detector runs on an independent MCU watchdog node,** reducing self-corruption risk from host-side degradation.

---

## Key Contributions

- **XRCE-DDS behavioral telemetry as anomaly input domain** (rate/jitter/variance/gap signatures).
- **Dual on-device anomaly scoring path:**
  - Mahalanobis baseline (deterministic, low overhead)
  - Tiny autoencoder path (offline-trained, C inference)
- **Lifecycle-managed deployment model** (`configure → activate → deactivate → cleanup`).
- **Multi-topic aggregation with silence watchdog** and worst-case diagnostic leveling.
- **Resource-constrained TinyML focus** suitable for microcontroller-class systems.

---

## System Architecture

```text
┌──────────────────────────────────────────┐
│              ROS 2 Host                  │
│  /wraith/features/cmd_vel                │
│  /wraith/features/scan        ──────►  micro-ROS Agent (UDP)
│  /wraith/features/odom                   │
└──────────────────────────────────────────┘
                                            │ WiFi / UDP
                                  ┌─────────▼──────────────┐
                                  │    ESP32-C6 (RISC-V)   │
                                  │      Wraith Node       │
                                  │  - Feature ingestion   │
                                  │  - Anomaly scoring     │
                                  │  - Silence watchdog    │
                                  │  - /diagnostics pub    │
                                  └─────────┬──────────────┘
                                            │
                                  /diagnostics → nominal | degraded | critical
```

---

## Feature Vector (4D per topic)

| # | Feature | Unit |
|---|---|---|
| 1 | Publish rate | Hz |
| 2 | Inter-message jitter | ms |
| 3 | Payload size variance | bytes² |
| 4 | Sequence gap rate | fraction [0,1] |

---

## Monitored Topics

- `/wraith/features/cmd_vel`
- `/wraith/features/scan`
- `/wraith/features/odom`

---

## Anomaly Detection Logic

### 1) Mahalanobis baseline
- Deterministic distance-to-nominal approach.
- Very lightweight and explainable.
- Good first-stage baseline for embedded deployment.

### 2) Tiny autoencoder path
- Trained offline, exported to C.
- On-device reconstruction error used as anomaly score.
- Designed for constrained MCU memory budgets.

---

## Diagnostic Output

Wraith currently publishes `diagnostic_msgs/msg/DiagnosticStatus` on `/diagnostics` with:

- `nominal`
- `degraded`
- `critical`

Aggregate level is derived from per-topic anomaly level and silence timeout behavior.

---

## Repository Structure

```text
.
├── README.md
├── plans/
│   ├── phase-0-environment-setup.md
│   ├── phase-1-lifecycle-node.md
│   ├── phase-2-feature-extraction.md
│   ├── phase-3-pipeline-verification.md
│   ├── phase-4-anomaly-baseline.md
│   ├── phase-5-ml-model.md
│   ├── phase-6-multi-topic-hardening.md
│   └── todo.md
└── wraith/
    ├── main/
    │   ├── wraith.c
    │   ├── anomaly.c
    │   ├── anomaly.h
    │   ├── autoencoder.c
    │   ├── autoencoder.h
    │   ├── multi_monitor.c
    │   └── multi_monitor.h
    └── scripts/
        ├── mock_telemetry_publisher.py
        ├── live_fault_campaign_publisher.py
        ├── evaluate_detector.py
        ├── evaluate_fault_campaign.py
        └── train_autoencoder.py
```

---

## Tech Stack

| Layer | Technology |
|---|---|
| Firmware | ESP-IDF, FreeRTOS, ESP32-C6 |
| ROS middleware | micro-ROS, Micro XRCE-DDS, ROS 2 |
| ML/Math | Mahalanobis distance, tiny autoencoder |
| Tooling | Python (`numpy`, `torch`, `rclpy`), Docker |

---

## Quick Start

### 1) Build + flash

```bash
cd wraith
idf.py build
idf.py flash monitor
```

### 2) Start micro-ROS Agent

```bash
docker run -it --rm --net=host microros/micro-ros-agent:kilted udp4 --port 8888 -v6
```

### 3) Publish test telemetry

```bash
python3 wraith/scripts/mock_telemetry_publisher.py
```

Inject scenarios:

```bash
python3 wraith/scripts/mock_telemetry_publisher.py --anomaly-topic scan
python3 wraith/scripts/mock_telemetry_publisher.py --silent-topic odom
```

### 4) Observe diagnostics

```bash
ros2 topic echo /diagnostics
```

---

## Known Issue (RISC-V / rmw_microxrcedds)

A float-cast behavior in some `rmw_wait.c` paths on RISC-V targets can trigger Guru Meditation crashes if unpatched in certain component revisions.

Patch notes and rationale are documented in project notes. Verify your component revision before long stability runs.

---

## Security Notes

- Never hardcode WiFi credentials, API tokens, or secrets in firmware/scripts.
- Use `.env` + shell exports for local configuration.
- Audit staged diffs and commit history for accidental secret leakage.

---

## Project Status (high level)

- Lifecycle node integration: **done**
- Multi-topic monitoring: **done**
- Silence watchdog + aggregation: **done**
- Mahalanobis baseline: **done**
- Tiny autoencoder path: **done**
- Threshold/field calibration for deployment: **ongoing**

---

<!--
SEO metadata (hidden in rendered Markdown):
ESP32 anomaly detection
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

---

## License

Apache-2.0
