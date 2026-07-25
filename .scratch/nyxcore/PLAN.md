# NyxCore (Wraith) Research Plan and Pipeline

Status: Active research project. Highest priority of the four flagships.
Owner: Sahil. Written 2026-07-03.

## 1. One-line thesis

A sub-8 KB learned anomaly detector on a $5 microcontroller can detect
pre-failure degradation (timing drift, jitter bursts, silent loss) in
ROS 2 / XRCE-DDS topic streams, acting as an independent observer that
stays trustworthy even when the host robot computer is the thing failing.

That thesis is what gets published. Everything in this plan either
strengthens the evidence for it or gets cut.

## 2. Where the project actually stands (honest audit)

Done and real (updated 2026-07-04, see DECISIONS.md for rationale):
- Full firmware pipeline: micro-ROS lifecycle node, Stage A Mahalanobis,
  Stage B tiny autoencoder (4-3-4, 31 params / 124 B, hand-rolled C forward
  pass, no inference framework), multi-topic aggregation, silence
  watchdog. Phases 0 through 6 complete.
- 2026-07-04 review fixes: Stage B now WIRED ON-DEVICE with per-topic
  normalization (rate range = 2x baseline); both stages' scores published
  per topic in /diagnostics (ablation comes free from bags); RCCHECK
  reboots instead of dying silently; lifecycle activate resets monitor
  state; single source of truth for constants (model_params.json ->
  generated headers); shared fault-schedule module; per-second ground
  truth with drift escalation; AE thresholds from held-out split;
  vendored rmw_wait.c patched for RISC-V (C6 testing).
- Hardware truth: paper target is ESP32-S3; sdkconfig currently targets
  plain esp32; test boards on hand are ESP32 + C6. All S3 numbers must be
  measured on S3 before submission (README Section 4).
- Synthetic benchmark: ~99.6% 3-class accuracy per topic for Stage A
  alone, ~94.5% for the dual-stage path the firmware actually runs,
  31/31 on silence scenarios. Read all three as regression checks, not
  results: the samples come from the detector's own means, the fault
  sizes are chosen relative to its own thresholds, and the silence
  scenario checks a Python helper against a hand-written expectation
  rather than the firmware C. See DECISIONS.md D13/D13a/D13b.
- Live test exists: 96.2% internal consistency but only 52.6% exact
  match against coarse ground truth. Detector is over-aggressive,
  escalates warn-level disturbance to error.

Not done (updated 2026-07-25; the audit found three gaps, not one):

1. No real-data calibration. Model constants and thresholds come from
   synthetic distributions. The 52.6% number is the symptom. Worse, the
   calibration path has no live input at all: compute_mahalanobis.py and
   train_autoencoder.py parse serial lines of the form
   "wraith: Rate: ... | Jitter: ... | Var: ... | Gap: ..." and the
   firmware emits no such line. Either add that log line to the feature
   callback, or repoint both scripts at recorded bags. Until one of the
   two happens, calibration is not merely un-run, it is un-runnable.
   Partial mitigation 2026-07-25: `train_autoencoder.py --synthetic N`
   can regenerate PLACEHOLDER weights without a log, which is what
   unblocked the D2a normalization fix. Stage A has no equivalent and
   still cannot be regenerated at all. This does not close the gap.
2. CLOSED 2026-07-25. Campaign labels now come from fixed design bands
   (`fault_schedule.CAMPAIGN_WARN_SIGMA` / `CAMPAIGN_ERROR_SIGMA`), not
   from the model's live thresholds, so recalibration no longer rewrites
   ground truth. A self-check greps the generator to keep the coupling
   from returning. See DECISIONS.md D13a. What REMAINS open: the traffic
   is still Gaussian noise around the model's own mean, so the campaign
   tests the detector against a distribution it defined. Only real bags
   fix that.
3. No on-device feature extraction. The MCU is an independent scorer,
   not an independent observer; the host computes the 4-D vectors and
   publishes them. The full "structurally resistant to host degradation"
   claim in the paper depends on closing this. Until then the honest
   claim is on-device scoring plus a silence watchdog.

Also outstanding: no latency and memory numbers on S3 hardware, no
baseline comparison, no paper draft.

Conclusion: the build phase is over. NyxCore is now an experiments and
writing project. Do not write more firmware features. Every remaining
task is: collect data, calibrate, measure, compare, write.

## 3. Research pipeline (end to end)

```
[Data collection]
  Gazebo TurtleBot3 sim + (optional) real ESP32-on-robot runs
  -> clean baseline bags (>= 10 min each, multiple motion profiles)
  -> fault bags (node kill, CPU stress, tc netem latency/loss,
     malformed bursts, sensor jitter)
        |
[Calibration]                      offline, scripts/ already exist
  clean bags -> feature stats -> mean + inv covariance (Stage A)
             -> retrain autoencoder on real features (Stage B)
             -> threshold sweep on held-out clean data
                (pick thresholds by target false-positive budget,
                 not by eyeballing)
        |
[Bake + flash]
  constants -> C headers -> rebuild firmware -> flash S3
        |
[Fault campaign on hardware]
  replay/live faults -> /diagnostics log + ground-truth label log
  -> confusion matrix, per-fault-class detection latency,
     false positive rate on clean runs
        |
[System measurements]
  inference latency (us), RAM/flash footprint, power if measurable,
  detection latency vs host-side monitoring baseline
        |
[Comparison baselines]
  1) fixed-threshold rules (the thing the paper argues against)
  2) Stage A alone vs Stage B alone vs both (built-in ablation)
  3) host-side monitor (ros2 topic hz + liveness checks) to support
     the independent-observer claim
        |
[Paper]
  IEEE-style draft -> internal red-team pass against the
  TESTING_PLAYBOOK honesty checklist -> submit
```

## 4. Phased plan

### Phase R1: Housekeeping and truth (1 weekend)

Docs currently contradict each other. A reviewer or recruiter reading
the repo will notice. Fix once:
- Target MCU: standardize on ESP32-S3 everywhere. Add one line noting
  the C6 (RISC-V) origin and why you migrated (the rmw_microxrcedds
  RISC-V bug is a legitimate, citable reason).
- ESP-IDF version: state the version the repo actually builds against.
  Keep the v6.x porting pain in mistakes.md, it is good material.
- Version: pick one (suggest 0.2.0-rc, "1.0.0-stable" is overclaiming
  while calibration is open). Sync CITATION.cff and PROJECT_STATUS.
- CITATION.cff TODOs: fill author affiliation (DCRUST, Sonipat) and
  make an ORCID (free, 5 minutes, needed for submission anyway).

Definition of done: grep for C6, RISC-V, version strings returns only
intentional mentions.

### Phase R2: Real-data calibration (2 to 3 weeks, the core work)

This kills the 52.6% problem. Follow real_robot_test.md, it is already
a good protocol.

1. Stand up Gazebo + TurtleBot3 + micro-ROS agent. Record clean bags:
   idle, slow teleop, fast teleop, obstacle-heavy run. At least 10 min
   each, 3 seeds each.
2. Compute real feature distributions. Pseudo-code for the calibration
   decision, the one piece of new logic:

   ```
   for each candidate threshold pair (warn_t, err_t):
       fp_rate  = fraction of clean windows flagged >= warn
       miss     = fraction of injected-fault windows flagged nominal
       latency  = median windows until first correct flag after fault onset
   pick pair minimizing miss subject to fp_rate <= 1% on clean data
   ```

   The 1% clean false-positive budget is the design choice to defend in
   the paper. Over-aggressive was the live-test failure mode, so the
   budget constrains exactly that.
3. Retrain autoencoder on real clean features, int8 quantize, rebake.
4. Re-run the live consistency test. Gate: exact-match against ground
   truth must move from 52.6% to at least 85% before Phase R3. If it
   does not, the feature vector is the suspect (investigate window
   size and normalization bounds before touching model size).
   Precondition added 2026-07-25: this gate is only meaningful once
   gap 2 above is closed. Chasing 85% against labels derived from the
   detector's own thresholds tunes the detector to agree with itself.

### Phase R3: Fault campaign and measurements (2 weeks)

- Fault matrix, each cell = fault type x intensity x 3 repeats:
  node kill (silence), CPU stress on host, netem latency 50/200/500 ms,
  netem loss 5/20%, payload corruption bursts.
- Log both /diagnostics output and scripted ground truth with shared
  timestamps. evaluate_fault_campaign.py already exists, extend rather
  than rewrite.
- Hardware numbers (reviewers always ask): per-inference microseconds
  for Stage A and Stage B (esp_timer around the calls), static RAM,
  flash footprint of model constants, detection latency from fault
  onset to first correct /diagnostics message.
- Run the three baselines from the pipeline diagram. The fixed-threshold
  baseline must be implemented fairly (tuned on the same clean data),
  otherwise the comparison is a strawman and reviewers will see it.

### Phase R4: Paper (3 to 4 weeks, overlaps R3)

Structure maps to artifacts you already have or will produce:

| Section | Source material |
|---|---|
| Intro + motivation | README research motivation, pre-failure zone argument |
| Related work | TinyML anomaly detection, ROS 2 diagnostics, DDS monitoring surveys |
| System design | ARCHITECTURE.md, feature vector rationale, lifecycle node |
| Models | Stage A math, Stage B architecture, why no inference framework |
| Calibration method | Phase R2 threshold procedure |
| Evaluation | R3 confusion matrices, latency, footprint, ablation, baselines |
| Limitations | synthetic-to-real gap history, single-robot scope, WiFi transport |

Venue targets, in order of fit:
1. IEEE Embedded Systems Letters (short format suits the scope)
2. IEEE Sensors Letters
3. ICRA or IROS workshop on robot safety / dependability (workshop
   deadlines are friendlier for a first paper and give feedback)
4. arXiv preprint immediately regardless, it is citable and linkable
   from resume and portfolio.

Honesty gates before any submission (from TESTING_PLAYBOOK, promoted
to hard rules): no accuracy claim without a confusion matrix behind it,
synthetic and real results always labeled separately, the 52.6% story
told as motivation for the calibration method, not hidden.

### Phase R5: Publicity (1 week, after submission)

- Blog post: "I put a 512-byte neural network on a $5 chip to watch my
  robot's nervous system." Walk the whole pipeline. This is the single
  best interview artifact of all four projects.
- Portfolio entry update, arXiv link, pinned repo.

## 5. Risks

| Risk | Mitigation |
|---|---|
| Gazebo features differ from real robot features | State sim-first scope honestly, real-robot run is a stretch goal |
| Calibration does not fix over-aggression | Investigate feature window before model, document as negative result if unfixable, negative results are publishable in workshops |
| Time collision with placement season | R2 is the only must-do, R3/R4 can compress, arXiv has no deadline |
| Scope creep back into firmware | Feature freeze declared above, new firmware ideas go to a someday.md |

## 6. What NOT to do

- No new model architectures until real-data calibration is done.
- No dashboard/UI work, /diagnostics plus rqt is enough for the paper.
- No multi-robot claims, single observer per host is the scope.
- Hardware targets: ESP32 + C6 for testing, S3 for paper numbers. No
  fourth target.
- Firmware freeze status: lifted once on 2026-07-04 to wire Stage B
  (done). Freeze re-applies to NEW features; anything else goes through
  DECISIONS.md first (see D14).
- Do not revert anything listed in DECISIONS.md without reading its
  "change only if" condition. In particular: do not re-duplicate model
  constants, do not remove per-stage diagnostics keys, do not restore
  single global AE normalization, and re-check the rmw_wait.c patch
  after any micro-ROS component update (D9).
