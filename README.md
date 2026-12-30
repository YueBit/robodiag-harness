<p align="center">
  <img src="src/robodiag_assets/brand/robodiag-mark.png" width="106" alt="">
</p>

# RoboDiag

**Diagnose robots, not just topics.**

RoboDiag is a terminal tool for ROS 2. Run repeatable health checks, compare
sensor readings, and share a report with the measurements behind each finding.
**AI-assisted diagnostics** let you ask follow-up questions, gather additional
measurements, and explore what might explain a warning.

[![Tests](https://github.com/YueBit/robodiag-harness/actions/workflows/test.yml/badge.svg)](https://github.com/YueBit/robodiag-harness/actions/workflows/test.yml)
[![PyPI](https://img.shields.io/pypi/v/robodiag-harness)](https://pypi.org/project/robodiag-harness/)
![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E)
[![Apache 2.0](https://img.shields.io/badge/license-Apache_2.0-blue)](LICENSE)

[Quick start](#quick-start) · [Supported robots](#supported-robots) · [AI-assisted diagnostics](#ai-assisted-diagnostics) · [Reference](docs/reference.md) · [Website](https://robodiag.cn)

An IMU topic appears in `ros2 topic list`. Is it actually sending data?
Here's what a check might look like on a Q1 using the workshop configuration
(`--rdcd qyro_q1_live`), which expects that IMU:

```text
> /healthcheck

Check                  Result          Summary
battery_health         PASS            Battery telemetry is fresh
joint_states_health    NOT_SUPPORTED   No joint stream expected in this configuration
imu_health             FAIL            No IMU samples received in 2 seconds

Overall: FAIL · Coverage: 100% (2/2) · 1 PASS · 1 NOT_SUPPORTED · 1 FAIL
```

*Illustrative excerpt, shortened for clarity.* The missing joint stream is
expected. The silent IMU needs investigation. Start by checking its publisher
and the robot's operating mode before assuming the sensor is broken.

## Quick start

For live checks, use **ROS 2 Humble and Python 3.10** with the robot's nodes
running. In the same terminal, source any workspace that provides custom
messages. Confirm `ros2 topic list -t` shows the robot's topics.

```bash
source /opt/ros/humble/setup.bash
python3 -m pip install robodiag-harness
robodiag
```

At the RoboDiag prompt, run:

```text
/graph
/healthcheck
/report html
```

`/graph` shows what ROS can discover. `/healthcheck` runs the individual tests
and prints a summary. `/report html` saves the latest result for each test in
this session under `~/.robodiag/reports/` and prints the path.

**No live robot?** [Check a recorded bag](#offline-analysis) without ROS 2.
**No robot topics?** Run `/doctor` to inspect the ROS environment,
discovery, message packages, RDCD compatibility, and TF clock offsets.

<details>
<summary>Run the current source instead of the PyPI release</summary>

```bash
git clone https://github.com/YueBit/robodiag-harness.git
cd robodiag-harness
source /opt/ros/humble/setup.bash
python3 -m pip install -e .
bash ./robodiag
```

Run `robodiag --version` or type `/version` at the prompt to check which version
is running. The batch commands below require 0.5.0 or later.

</details>

## Automated checks

Run once from your shell, without the interactive prompt or AI agent:

```bash
robodiag --healthcheck
robodiag --rdcd mini_pupper_2 --device-id lab-01 --healthcheck --json
robodiag --rdcd qyro_q1 --device-id q1-02 --healthcheck --report html --report-path q1.html
```

Exit codes: `0` PASS, `1` WARN, `2` execution error, `3` FAIL, `4` INCONCLUSIVE.
Use a stable `--device-id` when multiple robots of the same model share a ROS
domain. This separates local history, not ROS network traffic.
[CLI and history settings](docs/reference.md#cli-options)

## From a symptom to a report

| What you need to know | At the RoboDiag prompt |
|---|---|
| Which interfaces are visible, and which were expected? | `/graph` and `/rdcd` |
| Is a sensor sending plausible values? | `/topic /imu/data` then `/sample /imu/data 5 10` |
| Do the IMU and odometry agree? | `/run odometry_vs_imu` |
| Did a controller stop? | `/control` and `/timeline` |
| Is a failure recurring? | `/history` and `/trend` |
| What can I send to the maintainer? | `/report md` or `/report html` |

Substitute the topic names from your robot. Use `/tests` for the test catalog
and `/help` for the [full command list](docs/reference.md#repl-commands).

### Reading the verdict

- **`PASS`** — the check passed for the evidence it evaluated.
- **`WARN` / `FAIL`** — inspect the summary and measurements before diagnosing a cause.
- **`SKIP`** — there wasn't enough evidence to decide, or a prerequisite was missing.
- **`NOT_SUPPORTED`** (N/A) — the robot configuration doesn't declare this capability.
- **`INCONCLUSIVE`** — no applicable check returned a verdict.

Coverage counts checks with a `PASS`, `WARN`, or `FAIL` verdict out of all
applicable checks. **Read the skipped checks
even when the summary says `PASS`.** A health report is not clearance to move.

## Supported robots

<table>
  <tr>
    <td><img src="assets/robodiag.jpg" alt="Mini Pupper 2 quadruped" width="420"></td>
    <td><img src="assets/qyro_q1.jpg" alt="QYRO Q1 humanoid" width="420"></td>
  </tr>
  <tr>
    <td align="center">Mini Pupper 2</td>
    <td align="center">QYRO Q1</td>
  </tr>
</table>

| Robot | Start from your shell | What to expect |
|---|---|---|
| Other ROS 2 robots | `robodiag` | Generic discovery, no configuration required |
| [Mini Pupper 2](docs/reference.md#mini-pupper-2) | `robodiag --rdcd mini_pupper_2` | Standard ROS messages; no battery telemetry expected |
| [QYRO Q1](docs/reference.md#qyro-q1) | `robodiag --rdcd qyro_q1` | SDK interfaces, including native `aimdk_msgs` |
| [Q1 workshop configuration](src/rdcd/qyro_q1_live.yaml) | `robodiag --rdcd qyro_q1_live` | Head IMU topic; no full-body joint stream expected |

**Q1:** Source the workspace containing `aimdk_msgs` and compare the live graph
with the [Q1 setup guide](docs/reference.md#qyro-q1). The default `/stop`
publishes a Twist command that Q1 does **not** consume. Use the hardware emergency stop.

### Add your robot

A **Robot Diagnostic Capability Description (RDCD)** is a YAML file that maps
capabilities to topics and message types. For example, the
[Mini Pupper 2 configuration](src/rdcd/mini_pupper_2.yaml) omits battery telemetry.
RoboDiag therefore treats it as unsupported, not as a failed battery.

Start in generic mode, run `/rdcd-guess my_robot`, and review the suggested
mappings against your hardware. Use the [RDCD guide](docs/reference.md#robot-capabilities)
to write a YAML file, then load it with `/rdcd path/to/my_robot.yaml`.
New vendor message layouts may also need a decoder.

## Two checks worth trying

### Is the robot moving without a command?

`/run velocity_command_health` checks the command stream. It cannot establish
that the robot is stationary. For that, run `/run cmd_vel_vs_motion`.

In a local ROS 2 Humble simulation, the command topic was silent while
odometry reported **0.50 m/s**. The cross-check returned:

```text
WARN  Odometry shows motion without a meaningful velocity command.
```

That finding describes the measurements, not the cause. Check for other command
sources and verify the odometry. Without odometry, a silent command stream
leaves the result `SKIP`.

### Is the sensor slow, or are you sampling slowly?

```text
/sample /joint_states 3 10
```

The last argument limits the samples kept for statistics. A subscriber
receiving 500 messages per second can still retain just 10 samples per second. The **receive rate** measures arrivals here, not what
the publisher sent. See [sampling and time alignment](docs/reference.md#topic-sampling).
With a declared `expected_rate_hz`, the default thresholds are `WARN` below
80% and `FAIL` below 50% of the expected rate.

## Offline analysis

With the Python package installed, inspect the timing of a rosbag2 SQLite
recording without a running robot or ROS 2:

```bash
python3 -m robodiag_bag ./recording --expect /imu/data --expect /odom
```

Pass a bag directory or a `.db3` file. The analyzer checks rates, gaps, jitter,
and missing topics. It does not decode message contents or read MCAP files.

## AI-assisted diagnostics

```bash
python3 -m pip install "robodiag-harness[agent]"
```

[Configure an OpenAI-compatible endpoint](docs/reference.md#configuration) and restart `robodiag`.
After a check, ask a question in the same session:

```text
/check
Which readings explain the warning, and what is still unverified?
```

The model can request measurements and explain results. The tests determine
the verdicts. Review the evidence yourself, and check what telemetry may be
sent to your configured provider before enabling AI.

## Safety and limitations

RoboDiag is an experimental diagnostic tool, not a certified safety system.
It can assess only what the robot exposes. `/stop` requests a software stop
over ROS; it cannot replace a physical emergency stop.
[Read the safety model](docs/reference.md#safety-model).

## Documentation and contributing

[Reference guide](docs/reference.md) · [Health tests](docs/reference.md#deterministic-health-tests) · [Thresholds](docs/reference.md#health-thresholds) · [Architecture](docs/reference.md#how-it-works) · [Testing](docs/reference.md#testing) · [Changelog](CHANGELOG.md) · [Releases](https://github.com/YueBit/robodiag-harness/releases)

New robot configurations, reproducible failures, and diagnostic tests are
welcome. When [reporting an issue](https://github.com/YueBit/robodiag-harness/issues),
include the robot model, ROS distribution, `/version`, command, and expected
and actual results. Remove credentials and private telemetry first.

[Apache License 2.0](LICENSE). ROS and ROS 2 are trademarks of Open Robotics.
This project is not affiliated with or endorsed by Open Robotics or Intrinsic.
