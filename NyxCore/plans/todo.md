# NyxCore (Wraith) — Master Task List

All tasks sequential. Complete each before moving to next.

---

## Phase 0 — Environment Setup & Toolchain Validation
**Time:** 3-5 days | **Priority:** CORE

- [ ] Verify ESP-IDF v5.2+ (`idf.py --version`)
- [ ] Order ESP32-S3-DevKitC-1 (N16R8) if not owned
- [ ] Install ROS 2 Jazzy on Ubuntu (`sudo apt install ros-jazzy-desktop`)
- [ ] Install Docker (`sudo apt install docker.io`)
- [ ] Pull and test micro-ROS agent Docker image
- [ ] Create test project (`idf.py create-project wraith_test`)
- [ ] Clone micro_ros_espidf_component into `components/`
- [ ] Write int32_publisher test code
- [ ] Configure menuconfig (WiFi, agent IP, port 8888)
- [ ] Build and flash to ESP32-S3
- [ ] Start agent on host, verify `ros2 topic list` shows test topic
- [ ] Verify `ros2 topic echo` shows incrementing integers
- [ ] **GATE: Stable 60+ seconds without crash**

---

## Phase 1 — Lifecycle Node Skeleton
**Time:** 3-4 days | **Priority:** CORE

- [ ] Create new project `wraith`
- [ ] Write lifecycle node with 4 callbacks
- [ ] Build and flash
- [ ] Verify `ros2 node list` shows `/wraith`
- [ ] Test `ros2 lifecycle get /wraith` returns correct state
- [ ] Test all 4 transitions from host
- [ ] Verify log messages on ESP32 serial
- [ ] Stress test: cycle states 5x rapidly
- [ ] **GATE: No crashes, 60s stable in Active**

---

## Phase 2 — Feature Extraction
**Time:** 5-7 days | **Priority:** CORE

- [ ] Create test publisher on host (30Hz)
- [ ] Write `feature_extract.h` — structs + function signatures
- [ ] Write `feature_extract.c` — circular buffer, rate, jitter, payload_var, gap_rate
- [ ] Integrate into wraith.c — subscription + 1Hz timer
- [ ] Update CMakeLists.txt
- [ ] Build, flash, activate
- [ ] Verify serial shows reasonable features
- [ ] Test: rate change reflected
- [ ] Test: stop publisher → rate drops
- [ ] Test: restart → rate recovers
- [ ] **GATE: Features correct for all degradation tests, 5 min stable**

---

## Phase 3 — Pipeline Verification
**Time:** 3-4 days | **Priority:** CORE

- [ ] Add diagnostic_msgs (or string fallback)
- [ ] Add DiagnosticStatus publisher
- [ ] Publish features as key-value pairs at 1Hz
- [ ] Verify `ros2 topic echo /diagnostics` format
- [ ] Test A: Rate drop (30→10 Hz)
- [ ] Test B: Complete silence → ERROR
- [ ] Test C: Burst traffic (100Hz)
- [ ] Test D: Simulated drops (Python) → gap_rate ~15%
- [ ] Run 5-min calibration pass, save log
- [ ] **GATE: All tests pass, calibration data saved**

---

## Phase 4 — Anomaly Baseline (Mahalanobis)
**Time:** 5-7 days | **Priority:** CORE

- [ ] Install numpy
- [ ] Write `compute_mahalanobis.py`
- [ ] Run on calibration data → get C constants
- [ ] Write `anomaly.h` + `anomaly.c`
- [ ] Paste constants into firmware
- [ ] Update timer callback for anomaly scoring
- [ ] Build, flash, test
- [ ] Healthy traffic → OK
- [ ] Rate degradation → WARN
- [ ] Severe degradation → ERROR
- [ ] Recovery → back to OK
- [ ] Verify model < 100 bytes
- [ ] **GATE: Correctly classifies healthy vs degraded**

---

## Phase 5 — ML Model (Autoencoder)
**Time:** 7-10 days | **Priority:** STRETCH

- [ ] Collect 30+ min healthy data
- [ ] Install PyTorch
- [ ] Write `train_autoencoder.py`
- [ ] Train 4→3→4 autoencoder
- [ ] Quantize to int8
- [ ] Generate C constants
- [ ] Write `autoencoder.h` + `autoencoder.c`
- [ ] Integrate — run both models, log comparison
- [ ] Healthy → low error → OK
- [ ] Degraded → high error → WARN/ERROR
- [ ] Compare vs Mahalanobis
- [ ] Verify total < 8KB
- [ ] **GATE: Runs on-device, comparison logged**

---

## Phase 6 — Multi-Topic & Hardening
**Time:** 7-10 days | **Priority:** BONUS

- [ ] Write `multi_monitor.h` + `multi_monitor.c`
- [ ] Refactor wraith.c for N subscriptions
- [ ] Create 3+ test publishers (different rates)
- [ ] Calibrate each topic separately
- [ ] Implement heartbeat / silent detection
- [ ] Implement max aggregation
- [ ] Test: stop one publisher → aggregate WARN/ERROR
- [ ] Add heap monitoring
- [ ] 8-hour stress test
- [ ] Verify heap stable (no leak)
- [ ] Test WiFi dropout + recovery
- [ ] **GATE: 8+ hours stable, multi-topic working**

---

## Research Deliverables (parallel)

- [ ] Document architecture decisions
- [ ] Record calibration data + threshold choices
- [ ] Mahalanobis vs autoencoder comparison results
- [ ] Measure degradation-to-WARN latency
- [ ] Measure resource usage (RAM, flash, CPU)
- [ ] Write project report/paper

---

## Timeline

| Week | Phase | Priority |
|------|-------|----------|
| 1 | Phase 0 + order board | CORE |
| 2 | Phase 1 | CORE |
| 3 | Phase 2 | CORE |
| 4 | Phase 3 | CORE |
| 5-6 | Phase 4 | CORE |
| 7-8 | Phase 5 | STRETCH |
| 8+ | Phase 6 | BONUS |
