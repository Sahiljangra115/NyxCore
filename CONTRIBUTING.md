# Contributing to NyxCore / Wraith

Thanks for your interest. This is a research artifact, so contributions that
improve correctness, reproducibility, and clarity are especially welcome.

## Ways to contribute

- Report a bug or unexpected detector behavior via a GitHub issue.
- Improve the fault-injection campaign or add new degradation scenarios.
- Tighten the on-device inference (memory, latency, numerical stability).
- Improve documentation, build instructions, or reproducibility steps.

## Development setup

- Firmware: ESP-IDF v5.2+. Set the target with `idf.py set-target esp32s3`.
- Host tooling: Python 3 with `numpy`, `torch`, and a ROS 2 distribution
  (Jazzy or Kilted) for the `scripts/` pipeline.

## Pull request guidelines

1. Open an issue first for anything non-trivial so the approach can be discussed.
2. Keep changes focused; one logical change per pull request.
3. Match the existing code style in `main/` (C) and `scripts/` (Python).
4. Describe what you changed and how you verified it. For detector changes,
   include before/after results from the fault campaign where relevant.
5. Do not commit secrets. No WiFi credentials, tokens, or keys in firmware,
   scripts, or config. Check your staged diff before pushing.

## Reporting issues

Include: target board, ESP-IDF version, micro-ROS / `rmw_microxrcedds`
revision, host ROS 2 distribution, and steps to reproduce.

## License

By contributing, you agree that your contributions are licensed under the
BSD-3-Clause license that covers this project.
