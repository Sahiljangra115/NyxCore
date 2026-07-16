# NyxCore Decision Log

Purpose: every non-obvious change below has a reason. Read the reason before
reverting or "simplifying" any of these. If a reason no longer holds, note it
here and then change the code.

Format: what / why / when it would be OK to change.

---

## 2026-07-04, Code review fixes + Stage B activation (firmware unfrozen by owner)

### D1. Single source of truth for model constants

**What:** `scripts/model_params.json` is the only place Stage A models live.
`main/model_params.h` is generated from it (`compute_mahalanobis.py` or
`wraith_common.write_model_header`). AE weights live only in
`main/ae_params.h`, written by `train_autoencoder.py` and parsed back by
Python (`wraith_common.load_ae_params`), never copied.

**Why:** constants used to be hand-duplicated in 4 files (wraith.c +
3 evaluation scripts). During calibration you WILL rebake constants; updating
one copy and forgetting another makes the consistency checker validate
against stale values while reporting green. That failure is silent and
poisons paper numbers.

**Change only if:** you build a proper package/config system that preserves
the one-source property. Never go back to hand-pasting.

### D2. Per-topic AE normalization, rate range = 2x healthy baseline

**What:** one shared autoencoder, but each topic normalizes features with its
own bounds (`ae_norm_t` in model_params.h, derived from the topic's mean
rate). Healthy rate always lands at 0.5.

**Why:** a single fixed range (old: 40 Hz) saturated healthy odom (50 Hz) at
1.0 permanently, the AE was mathematically blind to odom rate drops. 2x
baseline puts every topic's healthy point at the same spot in input space,
which is what makes ONE shared model across topics defensible in the paper.

**Change only if:** you move to per-topic AE models (then per-topic ranges
can be anything), or real calibration shows a better normalization. Do not
revert to one global range; that reintroduces the saturation bug.

### D3. Both stages run on-device; per-topic level = max(Stage A, Stage B)

**What:** callback scores every message with Mahalanobis AND autoencoder.
`/diagnostics` publishes 8 key-values (agg + per-topic, both stages).
Aggregate level considers both stages.

**Why:** the paper needs the ablation "Stage A alone vs B alone vs both".
Publishing both raw scores per topic means one recorded bag yields all three
ablation arms offline, no firmware variants, no re-runs. Max-aggregation is
the conservative watchdog choice: either detector complaining is worth a WARN.

**Change only if:** calibration proves max() too aggressive AND you have data
showing a better combiner (e.g. Stage B gates Stage A). Decide with confusion
matrices, not by feel. Never remove the per-stage key-values; the ablation
depends on them.

### D4. RCCHECK reboots instead of killing the task

**What:** unrecoverable RCL error → log, wait 5 s, `esp_restart()`.
Previously `vTaskDelete(NULL)`, board sat dead forever.

**Why:** the whole thesis is "the watchdog stays alive when other things
fail". A watchdog whose own failure mode is silent death contradicts the
paper's core claim. Reboot-loop = self-recovery when the agent comes back.

**Change only if:** you add a smarter reconnect (ping agent + session
re-init without reboot). Never go back to silent task death.

### D5. `multi_monitor_reset()` on lifecycle activate

**What:** activate clears scores, silence flags, timestamps.

**Why:** without it, deactivate → (topic dies) → activate inherits stale
silence sentinel (score 999, level 2) and publishes a false critical for up
to one timer tick. Bug found in review, fix is 10 lines.

**Change only if:** never. This is a correctness fix.

### D6. One shared subscription callback with context index

**What:** `feature_callback(msg, context)` via
`rclc_executor_add_subscription_with_context`; topic index in context.
Replaced three copy-pasted callbacks.

**Why:** three copies drift; a scoring change edited in two of three
callbacks is a silent per-topic inconsistency. rclc provides the context API
exactly for this.

**Change only if:** topics ever need genuinely different scoring logic (then
per-topic functions are honest again).

### D7. Silence logs on transition only; per-tick logs at DEBUG

**What:** `ESP_LOGW` once when a topic enters silence; per-topic per-second
score lines demoted to `ESP_LOGD`; aggregate level logged only on change.

**Why:** 3+ INFO lines/sec forever = serial bandwidth burned and real events
buried. Level *changes* are the events; steady state is noise. Also serial
log parsing (calibration) gets cheaper.

**Change only if:** debugging a specific run, flip log level to DEBUG at
runtime, do not re-add INFO spam.

### D8. Tutorial TODO comments stripped

**What:** learning-scaffold comments ("TODO 1: ... Hint: use sqrtf()")
removed from anomaly.c / autoencoder.c / multi_monitor.c.

**Why:** repo is presented to IEEE reviewers and recruiters. Scaffold
comments read as unfinished homework and undermine credibility. The learning
value is preserved in git history.

**Change only if:** never in this repo. Keep learning scaffolds in a
separate practice repo.

### D9. Vendored rmw_wait.c patched (RISC-V float-cast bug)

**What:** integer-only division in
`components/micro_ros_espidf_component/.../rmw_wait.c` (marked "NyxCore
patch"). Semantically identical on Xtensa; prevents illegal-instruction crash
on RISC-V (C6 is an active test board).

**Why:** C6 crashes with Guru Meditation without it. Patch applies when
libmicroros rebuilds (any `set-target` switch).

**Change only if:** upstream micro-ROS fixes it and you re-vendor. When
updating the component, RE-CHECK this file, a component update will
silently revert the patch.

### D10. sdkconfig still targets plain esp32 (not changed to s3)

**What:** left `CONFIG_IDF_TARGET="esp32"` as-is.

**Why:** that is the board on hand and the committed `libmicroros.a` is
built for it; flipping target invalidates the prebuilt lib and can't be
verified without S3 hardware. Paper story documented in README Section 4:
S3 = paper target, ESP32 + C6 = current testbeds.

**Change when:** S3 board arrives → `idf.py set-target esp32s3`, let
libmicroros rebuild, measure everything again on S3 before quoting numbers.

### D11. AE thresholds from held-out validation split

**What:** `train_autoencoder.py` does 80/20 split, thresholds = 95th/99th
percentile of VALIDATION reconstruction error.

**Why:** old code took percentiles of training error → thresholds overfit
low → over-aggressive detector (the live-test 52.6% symptom had this as one
cause). Thresholds must come from data the model never saw.

**Change only if:** you implement the full R2 sweep (thresholds picked
against a 1% clean-FP budget), which supersedes percentiles entirely.

### D12. Ground truth is per-second and drift escalates WARN→ERROR

**What:** `fault_schedule.py` is the single schedule module for both
campaigns; `live_expected_level()` escalates drift at progress ≥ 0.7,
matching the injection math.

**Why:** old analyzer labeled the whole drift window flat WARN while the
injector degraded past ERROR severity, the detector was punished for being
right. Part of the 52.6% "failure" was mislabeled truth. Schedules were also
duplicated per script and synced by comment; now impossible to drift.

**Change only if:** you redesign the campaign, then change the schedule
module, never a single consumer script.

### D13. evaluate_detector.py numbers are a sanity check, not results

**What:** docstring states the circularity: samples generated from the same
means the detector uses, fault sizes chosen relative to thresholds.

**Why:** ~99.6% synthetic accuracy is close to self-fulfilling. Citing it as
detector accuracy in the paper would be indefensible under review.

**Change only if:** never. Real numbers come from the fault campaign.

### D14. Firmware feature freeze: lifted narrowly, not abolished

**What:** owner unfroze firmware to wire Stage B (2026-07-04). That work is
done. The freeze intent from PLAN.md still applies to NEW features.

**Why:** remaining risk is scope creep; every remaining paper task is data,
calibration, measurement, writing.

**Change only if:** a reviewer or the calibration data demands a firmware
capability. Log it here first.
