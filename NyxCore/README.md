# NyxCore (Wraith)

**TinyML-powered ROS 2 middleware anomaly detection on ESP32 (micro-ROS + FreeRTOS + XRCE-DDS).**

NyxCore/Wraith is an embedded watchdog that runs on an **ESP32-C6** as an independent micro-ROS lifecycle node. It monitors behavior-level telemetry from ROS 2 topic streams (rate, jitter, payload variance, sequence gaps) and publishes anomaly status to `/diagnostics`.

> Core idea: detect **"alive but unhealthy"** middleware behavior before hard failures happen.

---

## Why this project matters

Traditional health checks often detect only binary failures (node up/down). Real-world robots fail in softer ways first:
- timing drift,
- burst jitter,
- silent packet drops,
- inconsistent payload behavior.

Wraith targets that gray zone using a compact on-device detector designed for constrained MCU environments.

---

## Key capabilities

- **Runs on ESP32-C6** (RISC-V) with micro-ROS + FreeRTOS.
- **Lifecycle-managed node** (`configure`, `activate`, `deactivate`, `cleanup`).
- **Multi-topic monitoring** (currently 3 streams):
  - `/wraith/features/cmd_vel`
  - `/wraith/features/scan`
  - `/wraith/features/odom`
- **Feature vector (4D):**
  1. publish rate (Hz)
  2. jitter (ms)
  3. payload variance (bytes)
  4. sequence gap rate (fraction)
- **Dual anomaly logic:**
  - Mahalanobis baseline (on-device, deterministic)
  - Tiny autoencoder support (trained offline, manual C inference)
- **Heartbeat silence watchdog** with aggregate worst-case leveling.
- **Diagnostic output** via ROS 2 `/diagnostics` (`nominal`, `degraded`, `critical`).

---

## System architecture

```mermaid
graph TD
    Host[ROS 2 Host] <-->|DDS| Agent[micro-ROS Agent]
    Agent <-->|UDP/WiFi| MCU[ESP32-C6 Wraith Node]
    MCU -->|Monitors| Features[rate/jitter/variance/gaps]
    MCU -->|Publishes| Diag[/diagnostics]
```

Wraith is intentionally deployed as an **independent observer** so it is less likely to be affected by the same host-side degradation it detects.

---

## Repository map

- `wraith/main/wraith.c` — lifecycle node, subscriptions, timer, diagnostics publishing
- `wraith/main/anomaly.c` + `anomaly.h` — Mahalanobis scoring
- `wraith/main/autoencoder.c` + `autoencoder.h` — tiny autoencoder scoring
- `wraith/main/multi_monitor.c` + `multi_monitor.h` — multi-topic aggregation + silence detection
- `wraith/scripts/mock_telemetry_publisher.py` — 3-topic synthetic feature publisher
- `wraith/scripts/live_fault_campaign_publisher.py` — time-based live fault campaign
- `wraith/scripts/evaluate_detector.py` — synthetic evaluation harness
- `wraith/scripts/evaluate_fault_campaign.py` — CSV replay evaluator
- `ANOMALY_EVAL_REPORT.md` — benchmark summary and interpretation
- `LIVE_TEST_RESULTS.md` — rosbag-based live test analysis
- `plans/` — phase-wise implementation roadmap

---

## Tech stack

- **Embedded:** ESP-IDF, FreeRTOS, ESP32-C6
- **ROS middleware:** micro-ROS, Micro XRCE-DDS, ROS 2
- **ML/Math:** Mahalanobis distance, tiny autoencoder
- **Host tooling:** Python (`numpy`, `torch`, `rclpy`), Docker (micro-ROS agent)

---

## Quick start (high-level)

## 1) Prerequisites

- ESP-IDF (v5.2+ recommended)
- ROS 2 environment on host
- Docker (for micro-ROS agent)
- Python dependencies for scripts

Ubuntu helper script:
- `setup_ubuntu2204.sh`

## 2) Build firmware

From repo root:

```bash
cd wraith
idf.py build
idf.py flash monitor
```

## 3) Start micro-ROS Agent (host)

```bash
docker run -it --rm --net=host microros/micro-ros-agent:kilted udp4 --port 8888 -v6
```

## 4) Publish test telemetry (host)

```bash
python3 wraith/scripts/mock_telemetry_publisher.py
```

Inject behavior:

```bash
python3 wraith/scripts/mock_telemetry_publisher.py --anomaly-topic scan
python3 wraith/scripts/mock_telemetry_publisher.py --silent-topic odom
```

## 5) Observe diagnostics

```bash
ros2 topic echo /diagnostics
```

---

## Evaluation snapshot

From current reports:

- **Synthetic detector benchmark:** very high per-topic classification metrics in controlled generation.
- **Live ROS bag campaign:** high internal consistency with recomputed logic, but moderate coarse truth match due to aggressive thresholds in some scenarios.

See:
- `ANOMALY_EVAL_REPORT.md`
- `LIVE_TEST_RESULTS.md`
- `TESTING_PLAYBOOK.md`

> Important: synthetic results are useful for regression, not final production claims.

---

## Known issue (important for ESP32-C6 RISC-V)

There is a documented `rmw_microxrcedds` float-cast issue in some RISC-V contexts (`rmw_wait.c`) that can trigger Guru Meditation crashes. This project documents a patch workflow in:

- `NyxCore.md`
- `mistakes.md`

Apply/verify this before concluding runtime stability testing.

---

## Security and configuration hygiene

- **Never hardcode secrets** (WiFi credentials, tokens, API keys) in source.
- Use environment-driven configuration (`.env` and local shell exports) and keep secret files out of git.
- Audit logs before publishing artifacts to ensure no credential leakage.

---

## Current status

Latest progress logs indicate:
- lifecycle integration completed,
- multi-topic monitoring active,
- silence timeout and aggregate anomaly reporting functional,
- stress tests and replay/live evaluation workflows available.

Reference docs:
- `progress.md`
- `PROJECT_STATUS.md`

---

## Search keywords (for discoverability)

`ESP32 anomaly detection`, `micro-ROS diagnostics`, `ROS 2 health monitoring`, `XRCE-DDS watchdog`, `FreeRTOS TinyML`, `embedded anomaly detection`, `Mahalanobis on microcontroller`, `robot middleware reliability`, `ROS2 DDS jitter detection`.

---

## License

Apache-2.0
