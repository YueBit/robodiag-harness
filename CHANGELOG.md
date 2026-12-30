# Changelog

All notable changes to RoboDiag Harness are documented here.
The format follows [Keep a Changelog](https://keepachangelog.com/), and the
project uses [semantic versioning](https://semver.org/).

## [0.5.0] — 2026-12-30

### Added

- `INCONCLUSIVE` overall verdict and diagnostic coverage
  (`evaluated` / `applicable` / `percent`). A run with no `PASS`, `WARN` or
  `FAIL` checks is no longer reported as `PASS`.
- `/doctor` environment self-check: ROS distribution, Python, `ROS_DOMAIN_ID`,
  RMW, ROS graph, robot discovery, RDCD compatibility, message packages, and
  a dynamic TF clock-offset check.
- Non-interactive batch mode: `--healthcheck` with `--json`, `--report md|html`,
  `--report-path` and `--device-id`. Exit codes: `0` PASS, `1` WARN,
  `2` execution/configuration error, `3` FAIL, `4` INCONCLUSIVE.
- History, trend, alert and baseline isolation by `robot_id`, `device_id` and
  `session_id`. The device defaults to `domain-<ROS_DOMAIN_ID>` and can be set
  with `--device-id` or `ROBODIAG_DEVICE_ID`. Pre-0.5 rows are kept with NULL
  identity fields and excluded from scoped views.
- `/report` uses only the current session's latest result per test.
- `/healthcheck` progress display with current test, elapsed time and latest
  result; write-enabled plugins and the `system_health` composite are excluded.
- `ROBODIAG_RATE_WARN_RATIO` (default `0.8`) and `ROBODIAG_RATE_FAIL_RATIO`
  (default `0.5`) to score observed vs expected rates.
- `--no-banner` / `ROBODIAG_NO_BANNER=1`, a new startup animation, and a
  startup summary that shows the active robot and RDCD.
- ROS adapter CLI regression tests (`tests/test_cli.py`).

### Changed

- `velocity_command_health` now reports the measurement
  ("No velocity commands observed during the sampling window.") instead of
  asserting the robot is at rest.
- A declared `expected_rate_hz` now drives the verdict: `PASS` at ≥ 80%,
  `WARN` below 80%, `FAIL` below 50% of the expected received rate.
- Cross-sensor comparisons sample in a shared window and match by timestamps
  instead of running serially.
- Receive rate is measured before downsampling and reported separately from
  the retained sample rate.
- Repository layout: Python modules moved to `src/`, tests to `tests/`, RDCD
  files to `src/rdcd/` and bundled report assets to `src/robodiag_assets/`.
  Packaging, launcher, CI and documentation paths were updated accordingly.
- README rewritten; detailed reference lives in `docs/reference.md`.

### Fixed

- A silent velocity-command topic no longer yields `PASS` when odometry shows
  motion; `cmd_vel_vs_motion` returns `WARN`, or `SKIP` without odometry.
- High-rate topics were under-counted because frequency was derived from
  retained samples; frequency baselines from the old sampling behaviour no
  longer contaminate alerts.
- The joint-frequency query no longer hard-codes a topic.
- Execute/list errors in batch mode set exit status `2` and include an `error`
  field in JSON output.

## [0.4.0] — 2026-12-13

### Added

- `/healthcheck` command: runs every read-only test and prints one summary with
  an overall verdict. `SKIP` and `N/A` do not degrade the verdict.
- Non-standard robot interface support (QYRO Q1 `aimdk_msgs`) normalized by
  RDCD message type, with `qyro_q1` and `qyro_q1_live` configurations.
- Branded HTML reports (XiMaiTi title, Comfortaa, RoboDiag logo) and Studio
  theme alignment.

### Fixed

- `battery_health` waits briefly for a slow battery sample.
- `/rosout` `Log` field handling.
- Proxy scheme normalization (`socks://` → `socks5://`).
- Clearer `graph_health` wording.

## [0.3.0] — 2026-11-26

### Added

- `/report` Markdown/HTML export, `/trend` degradation alerts, and `/bag`
  offline rosbag2 health analysis.
- `tf_health` test (frame tree, stale transforms, clock sync).
- `--profile` per-robot threshold profiles.
- Host resource checks (disk, thermal) and stricter host-question handling.
- `robodiag_config.py` split for environment and profile resolution.
- Ruff lint and coverage gate in CI.

### Fixed

- Reports no longer mix stale results from older sessions.
- Jev pauses on soft errors instead of staying disabled.
- Profile error handling.

## [0.2.1] — 2026-11-21

### Added

- RDCD (Robot Diagnostic Capability Description) v0.1, with runtime switching
  (`/rdcd <id|path>`), `/rdcd off`, `/rdcd-guess` and REPL completion.
- `battery_health` and Tier-1 sensor tests: `imu_health`, `odometry_health`,
  `velocity_command_health`, `declared_capability_check`.
- Drift baselines and cross-sensor checks.
- Required-evidence tracking and explicit `/verify` continuation rounds.
- REPL command results fed into the next AI turn.
- `/version` command and aligned `/help` output.
- Unit test suite and a pytest CI workflow; PyPI publishing gated on tests
  and version tags.
- `rdcd/*.yaml` included in wheel and sdist.

### Fixed

- Baseline cross-robot sharing, zero-variance false failures, and drift
  self-learning.
- RDCD validation rejects invalid `schema_version` and rate values.
- Sensor-name topic resolution in chat queries.

## [0.2.0] — 2026-09-22

### Changed

- Split deterministic core and Jev routing into ROS-free modules
  (`robodiag_core.py`, `robodiag_jev.py`) with unit tests, so they can run
  without ROS 2.
- Documentation and screenshot refresh.

## [0.1.2] — 2026-09-14

### Added

- Tag-triggered PyPI publishing workflow.
- REPL and banner screenshots for the README.

## [0.1.1] — 2026-09-14

### Added

- Pip-installable packaging and a bash launcher that resolves symlinks and
  fails loudly on a missing ROS distro or workspace.
- Forwarded ROS arguments.

### Fixed

- Safety Gate is fail-closed when evidence is missing.

## [0.1.0] — 2026-09-14

### Added

- Initial release: ROS 2 diagnostic harness with persistent topic collectors,
  deterministic health tests, live REPL with completion, and optional
  LLM/Jev integration.
