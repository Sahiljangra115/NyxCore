# NyxCore (Wraith): On-Device TinyML Watchdog for ROS 2 / Micro-XRCE-DDS

**Research project. An ESP32-S3 edge node that scores the health of a robot's DDS communication streams from off-host, using hand-written C inference (no ML runtime). ~2,350 lines of C and Python.**

## Overview

Distributed robotic middleware can degrade silently: publishers slow down, jitter creeps in, topics go quiet, and the primary compute node may be too busy (or already crashed) to notice. NyxCore addresses this by placing an independent watchdog on a secondary ESP32-S3, deliberately off-host. Because it runs on separate silicon and a separate network link, it stays alive through CPU starvation or a kernel panic on the main robot, and it watches the *behavior* of the communication streams rather than the meaning of the payloads.

The watchdog scores per-topic telemetry against learned baselines, aggregates a system-wide health level, and publishes it on the standard ROS 2 `/diagnostics` topic.

## Core Technical Work

* **Two-stage anomaly scoring, written from scratch in C.** No TensorFlow Lite, no inference framework on the device.
  * **Stage A (Mahalanobis distance).** An explainable statistical score: subtract the learned mean from the incoming feature vector, multiply by a precomputed inverse covariance matrix, take the square root. Implemented as an explicit 4x4 matrix multiply loop in ~37 lines of C. Fast and interpretable.
  * **Stage B (tiny autoencoder).** A small autoencoder (4 to 3 to 4) whose forward pass is hand-coded in C using `tanhf` on the bottleneck and a linear decoder, scoring anomalies by reconstruction error. Weights are trained offline in PyTorch and baked into the firmware as static arrays: 31 float32 parameters, 124 bytes. Runs on-device per message alongside Stage A, with per-topic normalization (rate range = 2x healthy baseline) so one shared model serves all three topics; both scores are published per topic in `/diagnostics` key-values.

* **Multi-topic monitoring with a silence watchdog.** Each monitored topic (`cmd_vel`, `scan`, `odom`) is scored independently, then aggregated to a worst-case system health level (nominal / degraded / critical). A heartbeat timeout escalates a topic straight to critical if it goes silent for more than three seconds. This silence-detection path is a genuine strength: it catches the failure mode where a publisher simply stops, which the statistical scorers alone would miss.

* **micro-ROS lifecycle node on FreeRTOS.** The watchdog is a proper managed lifecycle node (configure, activate, deactivate, cleanup callbacks implemented), built on `micro_ros_espidf_component`, publishing `diagnostic_msgs/DiagnosticStatus` at 1 Hz.

* **Offline training pipeline.** A PyTorch script trains the autoencoder on calibration telemetry and exports the weights; a companion script computes the Mahalanobis mean and inverse covariance. Both sets of model parameters are committed to the repo, not generated at runtime.

* **Fault-injection harness.** A Python framework (11 scripts) deterministically replays fault campaigns against the watchdog: rate reduction, induced jitter, message drops, and silent topics. It is a reproducible regression check on the scoring code. It is not yet an accuracy measurement, because the campaign's ground-truth labels are themselves derived from Stage A's thresholds (see the caveat blocks in `evaluate_fault_campaign.py` and `evaluate_detector.py`).

## Tech Stack

| Domain | Technology |
|--------|-----------|
| Firmware | C, FreeRTOS, ESP-IDF v5.2+, ESP32-S3 (Xtensa LX7 dual-core) |
| Robotics middleware | ROS 2 (Jazzy/Kilted), micro-ROS, Micro-XRCE-DDS |
| Offline ML | PyTorch (training), NumPy (covariance), custom C inference engine |
| Evaluation | Python fault-injection harness |

## Scope

~630 lines of device firmware across four `.c` files (`wraith.c`, `anomaly.c`, `autoencoder.c`, `multi_monitor.c`), ~815 counting headers, plus ~1,540 lines of Python training and evaluation tooling across 11 scripts. Early-stage research project; field threshold calibration is ongoing.

## Interview Defense Notes (read before claiming, not for the resume)

* **Feature extraction (rate, jitter, payload variance, sequence-gap rate over a rolling window) runs host-side, not on the ESP32-S3.** The device subscribes to pre-computed 4-D feature vectors on `/wraith/features/*`. Do not claim on-device rolling-window statistics. The honest claim is "on-device anomaly scoring," which is fully true.
* **Do not quote any accuracy number as detector accuracy.** The 99.6% synthetic figure is Stage A only, on samples drawn from the detector's own means with fault sizes picked relative to its own thresholds. The deployed dual-stage path scores ~94.5% on those same samples. The campaign figure (73% aggregate) is scored against labels derived from Stage A's thresholds, so it is a Stage-A vs Stage-A+B disagreement rate. The honest claim is "the scoring pipeline is verified end to end and regression-tested; accuracy measurement against independent ground truth is the open work."
* The weights are **float32**, hardcoded into the firmware. **They are not INT-8 quantized.** Do not say INT-8. "Hand-written C inference, no ML framework, sub-1KB model" is accurate and still impressive.
* Mahalanobis means and covariances, and the autoencoder weights, are **compiled-in static arrays** generated from training scripts (`main/model_params.h`, `main/ae_params.h`), not loaded from flash at runtime.
* **Autoencoder weights are currently trained on synthetic mock traffic.** Both stages run on-device, but do not claim real-data-trained models until the calibration phase retrains them on real bags.
* **Hardware truth: the paper target is ESP32-S3, current test boards are a plain ESP32 (sdkconfig target) and an ESP32-C6.** Do not claim S3 measurements exist yet.
* This is a research project, not a deployed product. Frame it as such; threshold calibration for real deployment is still open.
