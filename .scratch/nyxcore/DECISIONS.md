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

**Superseded 2026-07-25 (D2a): sigma-standardize ALL four features, not just
the rate.**

The claim above ("healthy rate always lands at 0.5", therefore the shared
model is defensible) was only true for feature 0. Jitter, payload variance
and gap rate kept fixed physical ranges (20 / 1000 / 1), so healthy jitter
normalized to 0.075 / 0.100 / 0.025 for cmd_vel / scan / odom. The three
topics sat at three different points in input space and hit three different
reconstruction regimes. Measured healthy AE scores were 1.4e-12, 7.3e-4 and
2.9e-3, the last being 29% of the WARN threshold on perfectly healthy
traffic. odom was one mild disturbance from a false WARN while cmd_vel had
twelve orders of magnitude of headroom. "One shared model" was nominal.

Now `ae_norm_for()` sets `norm_min = mean - 6*sigma` and
`norm_range = 12*sigma` per feature, with sigma from the inverse covariance
diagonal. Healthy maps to exactly 0.5 in all four dimensions for every
topic, so all three now produce an identical healthy score (3.72e-05) and
both stages agree on the WARN and ERROR bands. The 6-sigma span puts Stage
A's 5-sigma error line inside the window, so the clamp only saturates where
the verdict is already unambiguous. `wraith_common.py`'s self-check asserts
both properties, so a future normalization change that breaks equalization
fails loudly.

This invalidated the old AE weights (they scored 0.65 on the new healthy
point, 65x the error threshold, i.e. everything healthy would have read as
critical). Weights were regenerated; see D2b.

**Change only if:** you move to per-topic AE models. Do not reintroduce
fixed physical ranges for a subset of features; that is exactly the bug.

### D2b. `train_autoencoder.py --synthetic N`

**What:** the trainer can draw N Gaussian healthy samples from a topic's
model instead of parsing a serial log. Header records the provenance.

**Why:** the weights had to be regenerated for D2a, and the calibration log
the trainer expects does not exist (the firmware emits no parseable feature
line, see PLAN.md gap 1). Without this flag the weights could not be
regenerated at all, which is how a normalization change would have shipped
with weights trained against the old one. Default `--epochs` also went 500
-> 4000; 500 stalled at loss 0.005 against a ~0.0017 floor, and an
undertrained model inflates the validation percentiles that set the
thresholds.

**Change only if:** real calibration data arrives, at which point use the
log path and never quote a synthetic run as a result. The generated header
carries a PROVENANCE line specifically so this cannot be forgotten.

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

**Change only if:** debugging a specific run, do not re-add INFO spam.

**Correction (2026-07-25):** the original wording said "flip log level to
DEBUG at runtime". That is not possible in this build. `sdkconfig` sets
`CONFIG_LOG_MAXIMUM_LEVEL=3` (INFO), which compiles every `ESP_LOGD` out of
the binary, so the per-topic score lines in `multi_monitor_compute()` can
never be emitted regardless of runtime log level. Seeing them requires
raising `CONFIG_LOG_MAXIMUM_LEVEL` to DEBUG and rebuilding. Left as-is
deliberately: the compiled-out lines cost nothing, and raising the maximum
level inflates the binary for a debug convenience nobody currently needs.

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

**Correction (2026-07-25):** the patch was NOT in the repository. It existed
only in one working tree. `components/micro_ros_espidf_component` is a git
submodule, and inside it `micro_ros_src/` is gitignored and fetched at build
time, so the edited `rmw_wait.c` was tracked by nothing. Anyone cloning this
repo and flashing a C6 got the Guru Meditation crash while README Section 8
told them the fix was "already applied in this repository". Now fixed
properly: the hunk lives in `patches/0001-rmw_wait-riscv-integer-division.patch`
and `patches/apply.sh` reapplies it idempotently after the fetch.

**Rule going forward:** any change to a build-time-fetched vendor tree must
land as a file under `patches/`. Editing `micro_ros_src/` in place is
equivalent to not making the change at all.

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

**Change only if:** never.

**Extended 2026-07-25 (D13a):** "real numbers come from the fault campaign"
was itself too generous. `generate_fault_campaign_csv.py` labels every row
by comparing the injected sigma magnitude against Stage A's own
`warn_threshold` / `error_threshold`, so campaign ground truth is a function
of the detector too. Per-topic campaign accuracy is near-tautological for
Stage A, and Stage B is penalised by construction for escalating where
Stage A does not. The aggregate figure is a Stage-A vs Stage-A+B
disagreement rate. Both evaluators now print this before their numbers.
A defensible result needs labels fixed by the injection design (scenario +
declared severity), independent of any detector threshold.

**Fixed same day:** `fault_schedule.py` now owns `CAMPAIGN_WARN_SIGMA = 3.0`
and `CAMPAIGN_ERROR_SIGMA = 5.0` as campaign design constants, and
`campaign_level_for_sigma()` labels from those. The generator no longer
reads the model's thresholds at all; `fault_schedule.py`'s self-check greps
it to keep that true. The constants equal today's Stage A thresholds, so the
CSV regenerates byte-identical, but they are now decoupled: recalibrating
the detector cannot move the answer key. Changing the CAMPAIGN_ constants
means you designed a new campaign and every previously reported number
refers to the old one.

**Still open, and not fixable in the generator:** the traffic is Gaussian
noise around the model's own mean, so the campaign still tests the detector
against a distribution it defined. Only real recorded bags fix that.

**Also fixed 2026-07-25 (D13b):** `evaluate_detector.py` scored with
`level_for` (Stage A only) while the firmware runs `max(Stage A, Stage B)`.
The quoted 99.6% therefore described a detector that is not deployed; the
dual-stage path scores ~94.5% on identical samples, the placeholder
autoencoder escalating roughly a quarter of WARN cases to ERROR. The script
now reports both arms so the gap cannot be quoted away.

### D14. Firmware feature freeze: lifted narrowly, not abolished

**What:** owner unfroze firmware to wire Stage B (2026-07-04). That work is
done. The freeze intent from PLAN.md still applies to NEW features.

**Why:** remaining risk is scope creep; every remaining paper task is data,
calibration, measurement, writing.

**Change only if:** a reviewer or the calibration data demands a firmware
capability. Log it here first.
