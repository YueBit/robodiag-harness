# RoboDiag Harness 🩺🤖

**A diagnostic harness for ROS 2 robots.**

[![License: Apache 2.0](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble-22314E)
![Python](https://img.shields.io/badge/Python-3.10-blue)

**Official website:** <https://robodiag.cn>

<table>
  <tr>
    <td><img src="assets/robodiag.jpg" alt="Mini Pupper 2" width="420"></td>
    <td><img src="assets/qyro_q1.jpg" alt="QYRO Q1" width="420"></td>
  </tr>
  <tr>
    <td align="center"><sub>Mini Pupper 2</sub></td>
    <td align="center"><sub>QYRO Q1</sub></td>
  </tr>
</table>

Your robot is connected. But is it *healthy*?

Is telemetry arriving at the rate it should? Are the joints reporting sane values? Are the controllers actually running? And when something goes wrong, what evidence should you gather before you reach for a screwdriver?

RoboDiag puts robot telemetry, deterministic health checks, diagnostic history, and AI-assisted investigation into one terminal window.

The whole idea fits on one line:

```text
Robot → Evidence → Tests → Diagnosis
```

AI can help you decide what to look at and explain what the evidence means. But the measured data and the deterministic code stay the source of truth.

## What's new in 0.4

* `/healthcheck` runs every test and prints one summary table with an overall verdict.
* Non-standard robot interfaces (QYRO Q1's `aimdk_msgs`) normalize by RDCD message type — no bridge node. Ships `qyro_q1` + `qyro_q1_live` RDCDs.
* HTML reports match the Robodiag brand (喜脉体 title, Comfortaa, logo); `SKIP` no longer pulls Overall below `PASS`.
* Fixes: battery waits for slow BMS, `/rosout` field, proxy scheme normalisation.

## What's new in 0.3

* `/report` exports Markdown/HTML reports; `/trend` flags degrading tests; `/bag` checks rosbag2 offline.
* New `tf_health` test (frame tree + clock sync); `--profile` per-robot thresholds.
* Stricter host-resource questions, disk/thermal info; Jev pauses on soft errors instead of staying off.
* Config split into `robodiag_config.py`; ruff and coverage gate in CI.

## What RoboDiag does

RoboDiag can look at the live ROS 2 graph, read standard `/diagnostics`, sample any topic over time, run deterministic health tests, and remember every result in SQLite.

On top of that sits an optional diagnostic agent that uses the *same* tools to gather evidence and explain it.

You can use it to:

* check whether important robot interfaces are alive
* inspect `/diagnostics`, joint states, and controller status
* sample sensor data over time
* chase intermittent or weird behavior
* run repeatable health checks
* look back at previous test results
* give an AI assistant controlled access to diagnostic tools

No AI model? No problem. The command-line interface works fine on its own.

## Every robot is different

Different robots expose different diagnostic information.

A mobile robot may publish battery state and `/cmd_vel`. A manipulator may run `ros2_control`. A quadruped may publish joint states, IMU, and odometry — but no battery telemetry through ROS at all.

So how does RoboDiag know what to *expect* from a particular robot? It uses **RDCD** — Robot Diagnostic Capability Description — a small, machine-readable description of which diagnostic capabilities apply to a specific robot.

RDCD is written by RoboDiag, not by the robot. The robot doesn't even know it exists; it just publishes its normal interfaces. RDCD is the harness's way of saying: "for *this* robot, I expect these signals."

Here's the current Mini Pupper 2 RDCD:

```yaml
capabilities:

  diagnostics:
    topic: /diagnostics
    message_type: diagnostic_msgs/msg/DiagnosticArray

  joint_states:
    topic: /joint_states
    message_type: sensor_msgs/msg/JointState

  imu:
    topic: /imu/data
    message_type: sensor_msgs/msg/Imu

  odometry:
    topic: /odom
    message_type: nav_msgs/msg/Odometry

  velocity_command:
    topic: /cmd_vel
    message_type: geometry_msgs/msg/Twist
```

There is no `battery` entry, because Mini Pupper 2 doesn't currently expose battery telemetry to RoboDiag.

That one omission changes everything, and it's worth understanding why:

```text
Capability not declared
        ↓
Not supported for this robot
        ↓
The test is N/A

Capability declared
        ↓
Expected at runtime
        ↓
Missing data is a real finding
```

Because battery isn't declared, RoboDiag does **not** go hunting for battery telemetry, does **not** run a battery health test, and does **not** require battery evidence before allowing motion. The battery test simply shows up as `N/A`, not as a fault.

Mini Pupper 2 is the first RDCD reference robot.

RDCD documents accept `schema_version` `0.1` or `0.2`. Version 0.2 adds an
optional `required_for_motion` flag per capability — the Safety Gate only
requires marked capabilities before motion — plus optional `expected_rate_hz`
and `description`. Mini Pupper 2 marks `diagnostics` and `joint_states`, so
missing battery telemetry never blocks motion. Use `/rdcd-guess` to draft a new
RDCD from the live graph, and add custom tests via `robodiag.tests` entry
points.

## Getting started

### 1. Prepare ROS 2

Simplest setup: run RoboDiag on the same computer as the robot's ROS 2 software.

Make sure ROS 2 is installed and the robot nodes are running.

RoboDiag can also run on another machine. In that case, both machines need compatible ROS 2 environments and working DDS discovery across the network. Match `ROS_DOMAIN_ID` on both sides.

If your robot uses custom message packages, source its workspace before starting RoboDiag.

### 2. Clone the repository

```bash
git clone https://github.com/YueBit/robodiag-harness.git
cd robodiag-harness
```

### 3. Start RoboDiag

Plain generic ROS 2 mode:

```bash
bash ./robodiag
```

With a workspace overlay:

```bash
ROBODIAG_WS=~/robot_ws bash ./robodiag
```

With the Mini Pupper 2 RDCD:

```bash
bash ./robodiag --rdcd mini_pupper_2
```

Or load an RDCD straight from a YAML file:

```bash
bash ./robodiag --rdcd path/to/robot.yaml
```

No `--rdcd`? RoboDiag stays in generic mode and keeps the existing interface-discovery behavior.

## Mini Pupper 2

Mini Pupper 2 is the first robot with a RoboDiag RDCD. Its declared capabilities:

| Capability | ROS 2 interface |
|---|---|
| Diagnostics | `/diagnostics` |
| Joint states | `/joint_states` |
| IMU | `/imu/data` |
| Odometry | `/odom` |
| Velocity command | `/cmd_vel` |
| Battery telemetry | Not supported |

Start it with:

```bash
bash ./robodiag --rdcd mini_pupper_2
```

Then type `/rdcd` to inspect the active capability description.

You can switch RDCDs at runtime, no restart needed:

```text
/rdcd mini_pupper_2
/rdcd path/to/other_robot.yaml
/rdcd off
```

`/rdcd off` returns to generic mode.

RoboDiag checks each declared capability against the live ROS graph and reports one of:

```text
AVAILABLE
MISSING
TYPE_MISMATCH
```

Capabilities the RDCD doesn't declare are simply "not supported" for that robot.

## REPL commands

![RoboDiag REPL commands](assets/repl-commands.jpg)

```text
/graph                         ROS graph summary
/diagnostics                   Standard /diagnostics status
/control                       ros2_control status
/check                         Composite read-only health check
/healthcheck                   Run every diagnostic test and print a summary
/topic <topic>                 Snapshot one message from a topic
/sample <topic> [sec] [Hz]     Sample a topic over time
/tests                         Test catalog
/run <test_id>                 Run a deterministic health test
/history [n]                   Recent test runs
/baseline [reset]              Show (or clear) the rolling drift baseline
/safety                        Show the motion Safety Gate
/timeline [n]                  Recent /rosout log timeline (time-aligned)
/stop                          Request a software stop
/trend                         Per-test result history and degradation alerts
/report [md|html] [path]       Export a diagnostic report (results, evidence, diagnosis, host, alerts)
/bag <path>                    Offline health check of a rosbag2 recording (no robot needed)
/profile                       List threshold profiles / show the active one
/rdcd [robot|path|off]         Show or switch the active RDCD
/rdcd-guess [robot-id]         Guess an RDCD from the live ROS graph
/verify                        Continue the last diagnosis with more read-only checks
/jev                           Show Jev routing status
/version                       Show version, source file and git commit in use
/help                          Help
/quit                          Quit
```

Anything else you type can be handled as natural language, if AI is configured.

After a diagnosis, the agent offers to keep going: `/verify` (or saying "continue verify") runs another planner-driven round of read-only checks against the same diagnosis and prints an updated report. If there's nothing left worth measuring, it says so — instead of suggesting checks the harness can't actually run.

Slash-command results feed back into the next natural-language turn. Run `/check`, then ask the agent about what it reported, without repeating yourself.

Examples:

```text
What is the battery level?

Are there any diagnostic errors?

Why are the joints behaving strangely?

Check whether the robot looks healthy.
```

## Deterministic health tests

Built-in tests:

| Test | Purpose |
|---|---|
| `graph_health` | Is the ROS graph alive, and are core robot signals present? |
| `diagnostics_health` | Inspect `/diagnostics` status and freshness |
| `battery_health` | Check BatteryState percentage, voltage, freshness, validity |
| `joint_states_health` | Sample joint states; check rate, values, stream health |
| `ros2_control_health` | Inspect controllers, hardware, interfaces |
| `imu_health` | Sample the IMU; check finite values, quaternion norm, gravity plausibility, covariance |
| `odometry_health` | Sample odometry; check finite pose/twist, quaternion norm, covariance |
| `velocity_command_health` | Observe the velocity-command topic; flag non-finite or out-of-bounds commands |
| `odometry_vs_imu` | Cross-check odometry pose/twist against IMU orientation/angular-rate; disagreement indicates sensor fault, calibration error or slip |
| `cmd_vel_vs_motion` | Compare velocity commands against observed odometry twist; flags stalled/blocked or slipped motion |
| `tf_health` | Sample `/tf` + `/tf_static`: single connected tree, no duplicate parents/cycles, no stale dynamic transforms, header stamps consistent with the clock (clock-sync check) |
| `baseline_health` | Compare current joint-state rate and IMU attitude against the rolling baseline; flags drift beyond 3σ (WARN) / 5σ (FAIL) |
| `declared_capability_check` | Verify every RDCD-declared capability is present with the declared message type |
| `system_health` | Run the applicable tests and combine the result |

Normal results:

```text
PASS
WARN
FAIL
SKIP
```

When an RDCD is active and a test's required capability isn't declared, the result is:

```text
N/A
```

Internally that's `NOT_SUPPORTED`. It never drags down overall health. Mini Pupper 2 doesn't declare battery or `ros2_control`, so those checks simply don't count against it.

`velocity_command_health` is special: it passes when the velocity-command topic is silent (robot at rest), and warns when commands exceed the platform limits (`MAX_CMD_VEL_LINEAR` / `MAX_CMD_VEL_ANGULAR` in `robodiag_core.py`). `declared_capability_check` is a meta-test that cross-checks the active RDCD against the live graph, so a declared-but-missing topic (e.g. an unplugged IMU) is reported as a real finding.

`/healthcheck` runs every test in the catalog except the `system_health` composite (which re-runs its sub-tests), prints one table, and reports an overall verdict. `N/A` (not declared for this robot) never counts against the verdict, and `SKIP` (not enough evidence yet) does not degrade it either — only `WARN` and `FAIL` do.

But a declared capability that *should* exist and is missing at runtime is different — that's a real finding.

Every test run lands in SQLite; review it with `/history`.

## Safety model

RoboDiag keeps two things strictly apart: *diagnostic reasoning* and *action safety*.

The rule:

> AI may request evidence and tests. Deterministic code decides what is true and what is allowed.

The Safety Gate is plain code, not an LLM.

No RDCD? The existing generic safety assumptions apply. With an RDCD, only the capabilities declared for that robot count as required safety evidence.

```text
Mini Pupper 2 RDCD
    diagnostics      supported
    joint_states     supported
    battery          not supported
```

So the Safety Gate checks diagnostics and joint-state evidence, but doesn't block Mini Pupper 2 just because battery telemetry doesn't exist.

Missing evidence for a capability the active robot config *expects* still fails closed.

`/stop` sends a software stop through the configured velocity topic, and can optionally call a `std_srvs/Trigger` service.

A software stop is not a replacement for a physical e-stop.

## AI-assisted diagnosis

Two routing modes.

### Classic function calling

With an OpenAI-compatible model configured, the model can request read-only RoboDiag tools, inspect the results, and write a diagnosis. It speaks the OpenAI chat/functions format, so the official OpenAI API, DeepSeek, DashScope, and any other OpenAI-compatible endpoint all work. DeepSeek is the default; point `LLM_BASE_URL` (or `OPENAI_BASE_URL`) at any compatible endpoint.

### Jev routing

Configure `JEV_API_KEY` and Jev becomes a fast decision layer with one job:

```text
User request
    ↓
QUERY / DIAGNOSIS / ACTION / CHAT
```

For a diagnosis, Jev picks which read-only evidence tool to call next.

But before a diagnosis can finalize, deterministic code insists the evidence include **at least one deterministic health test and at least one live measurement**. If Jev tries to stop early, the harness runs the missing check itself — it doesn't hand the operator a to-do list.

After the first explanation, a verification planner compares the draft against the evidence and proposes up to four read-only checks that would close the gaps. The proposal is re-validated against a deterministic allowlist, executed by the harness, and then the explainer runs again on the new evidence. This repeats a bounded number of rounds — so a diagnosis reports the *result* of a check, not a *recommendation* to run one. Checks the harness genuinely can't run stay under "Still unverified."

Responsibilities stay clean:

| Component | Responsibility |
|---|---|
| Deterministic tools | Measure robot state |
| Jev | Decide what evidence to collect next |
| LLM | Explain the collected evidence |
| Safety Gate | Decide whether an action is permitted |

Jev never executes motion or write operations.

## Diagnostic tools

| Tool | Purpose |
|---|---|
| `inspect_graph` | Inspect nodes, topics, services, types |
| `get_diagnostics` | Read cached standard diagnostics |
| `inspect_ros2_control` | Inspect controllers and hardware |
| `get_topic_snapshot` | Read one message from any discovered topic |
| `sample_topic` | Sample a topic over a time window |
| `list_tests` | List deterministic health tests |
| `run_test` | Run one health test |
| `query_history` | Read previous test results |
| `check_motion_safety` | Evaluate the deterministic Safety Gate |
| `emergency_stop` | Request the software stop path |

Tool results come back as structured data, not free-form text.

## Topic sampling

RoboDiag can dynamically load the message type of a discovered ROS 2 topic.

```text
/sample /joint_states 3 10
```

The sampler computes numeric statistics:

```text
min
max
mean
std
range
```

Handy for investigating sensor variation, intermittent behavior, and shifting telemetry.

Note: sampling here is meant for *diagnostic evidence gathering*, not high-frequency data acquisition.

## Configuration

AI configuration precedence:

```text
CLI flags
environment variables
~/.robodiag.env
built-in defaults
```

Example `~/.robodiag.env`:

```bash
# LLM — any OpenAI-compatible API
LLM_API_KEY=sk-...
LLM_BASE_URL=https://api.deepseek.com
LLM_MODEL=deepseek-chat

# Jev (System 1 router)
JEV_API_KEY=apikey_...
JEV_BASE_URL=https://api.typesafe.ai
JEV_MODEL=jev-latest
```

The LLM also accepts the OpenAI SDK's own `OPENAI_API_KEY` /
`OPENAI_BASE_URL` / `OPENAI_MODEL`, plus the older `DEEPSEEK_*` names. Jev
accepts the older `TYPESAFE_*` names. Within each group the precedence is
`LLM_*` → `OPENAI_*` → `DEEPSEEK_*` and `JEV_*` → `TYPESAFE_*`.

If you set only `OPENAI_API_KEY` (no base URL or model), RoboDiag defaults to
the official OpenAI endpoint (`https://api.openai.com/v1`) and `gpt-4o-mini`.
For every other LLM key name it keeps the DeepSeek defaults.

Examples:

```bash
# Any OpenAI-compatible endpoint via environment variables
export LLM_API_KEY=sk-...
export LLM_BASE_URL=https://api.openai.com/v1
export LLM_MODEL=gpt-4o-mini
./robodiag

# Or use the OpenAI SDK-style names
export OPENAI_API_KEY=sk-...
./robodiag --model gpt-4o-mini

./robodiag --model deepseek-reasoner

./robodiag \
  --base-url https://dashscope.aliyuncs.com/compatible-mode/v1 \
  --model qwen-max

./robodiag --api-key-file ~/.deepseek.key
```

`--api-key` / `--jev-api-key` can leak through shell history or process listings. Prefer environment variables (`LLM_API_KEY` / `JEV_API_KEY`), `~/.robodiag.env`, or key files.

## CLI options

| Option | Default | Purpose |
|---|---|---|
| `--rdcd` | none | Robot ID or RDCD YAML path |
| `--controller-manager` | `/controller_manager` | ros2_control manager namespace |
| `--cmd-vel-topic` | `/cmd_vel` | Fallback software-stop Twist topic |
| `--estop-service` | none | Optional Trigger stop service |
| `--db` | `~/.robodiag_ros2.db` | SQLite history path |
| `--model` | `deepseek-chat` | LLM model (overrides `LLM_MODEL`/`OPENAI_MODEL`) |
| `--base-url` | `https://api.deepseek.com` | OpenAI-compatible endpoint (overrides `LLM_BASE_URL`/`OPENAI_BASE_URL`) |
| `--api-key-file` | none | Read LLM API key from a file |
| `--jev-model` | `jev-latest` | Jev model (overrides `JEV_MODEL`) |
| `--jev-base-url` | `https://api.typesafe.ai` | Jev endpoint (overrides `JEV_BASE_URL`) |
| `--jev-api-key-file` | none | Read Jev API key from a file |

## Health thresholds

| Variable | Default | Purpose |
|---|---|---|
| `ROBODIAG_MIN_BATTERY_PCT` | `0.10` | Minimum battery percentage when battery applies |
| `ROBODIAG_MIN_BATTERY_V` | `0.0` | Minimum battery voltage when configured |
| `ROBODIAG_MAX_DIAG_AGE_S` | `5.0` | Maximum diagnostics age |
| `ROBODIAG_MAX_BATTERY_AGE_S` | `5.0` | Maximum battery-state age |
| `ROBODIAG_MAX_JOINT_STATE_AGE_S` | `1.0` | Maximum joint-state age |
| `ROBODIAG_TF_MAX_STAMP_OFFSET_S` | `0.5` | Max `/tf` header-stamp vs receive-time offset |
| `ROBODIAG_TF_STALE_S` | `2.0` | A dynamic transform silent this long is stale |
| `ROBODIAG_DB` | `~/.robodiag_ros2.db` | History database |

### Per-robot profiles

Put `ROBODIAG_*` thresholds in `~/.robodiag/profiles/<name>.env` (same `KEY=VALUE` format as `~/.robodiag.env`) and start with `robodiag --profile <name>` (or `ROBODIAG_PROFILE=<name>`). Profile values are defaults: a variable already set in the real environment wins.

## Robot integration — QYRO Q1

`rdcd/qyro_q1.yaml` describes the QYRO Q1 humanoid, which publishes the `aimdk_msgs`
message family rather than the standard `sensor_msgs` topics the tests used to assume.
The health tests normalize non-standard message shapes by declared type, so — with
the RDCD loaded — `joint_states_health`, `battery_health`, `velocity_command_health` and
`graph_health` read the QYRO interfaces directly (no bridge node required).

Two RDCDs are shipped because the documented interfaces and a real unit do not fully
agree:

| RDCD | Use it when |
|---|---|
| `qyro_q1` | Following the SDK documentation / interfaces page |
| `qyro_q1_live` | Running against a robot whose topics differ from the docs (see below) |

Documented interfaces (`qyro_q1`):

| Capability | QYRO interface |
|---|---|
| joint_states | `/aima/hal/joint/state` — `aimdk_msgs/msg/JointStateArray` (500 Hz, best-effort) |
| battery | `/aima/hal/bms/state` — `aimdk_msgs/msg/Bms` (mV/mA/%, temperature, status bits) |
| imu | `/aima/hal/imu/state` — `sensor_msgs/msg/Imu` |
| velocity_command | `/aima/mc/locomotion/velocity` — `aimdk_msgs/msg/McLocomotionVelocity` |
| touch | `/aima/hal/touch/state` — `aimdk_msgs/msg/TouchState` |

Observed on a workshop unit in **standard mode** (`qyro_q1_live`):

- **IMU is at `/aima/hal/imu/imu_head`** (not `/aima/hal/imu/state`), and it had **no
  publisher** until low-level motion mode was considered — `imu_health` correctly
  reports FAIL for a declared-but-silent stream.
- **No `/aima/hal/joint/state`** is published; `/aima/hal/motor/state` only carries
  `motor_enable`, and `/aima/hal/servo/state` only the head servo angle. `qyro_q1_live`
  therefore does not declare `joint_states`, so `joint_states_health` shows N/A instead
  of a false FAIL.
- Battery publishes at **1 Hz** with `TRANSIENT_LOCAL` durability; `battery_health`
  waits a few seconds for the first sample.

Always confirm against the live graph with `ros2 topic list -t` before trusting an RDCD.

Prerequisites:

1. The robot must be in **developer mode** (and **low-level motion mode** for joint/IMU
data) — see the QYRO SDK quick-start guide. In standard mode the network port is
closed and the ROS graph is not visible.
2. Build at least `aimdk_msgs` (`colcon build --packages-select aimdk_msgs`) and point
the launcher at that workspace so the message types can be imported:
`ROBODIAG_WS=<sdk-install> ./robodiag --rdcd qyro_q1`.
3. Match `ROS_DOMAIN_ID` with the robot and apply the SDK's FastDDS profile + kernel
UDP buffer tuning on the host, otherwise the 500 Hz joint stream drops frames.
4. When running the harness **on the robot** (recommended when DDS is bound to the
robot's internal interface), also export the `aimdk_msgs` Python package and native
libraries, e.g.
`PYTHONPATH=/robot/software/audio_manager/local/lib/python3.10/dist-packages` and
`LD_LIBRARY_PATH=/robot/software/audio_manager/lib`.

Note: the software E-stop still publishes `geometry_msgs/Twist` to `/cmd_vel`, which
QYRO does not consume. Treat it as **not effective on QYRO** until a `SetMcAction`
(DAMPING_DEFAULT) stop backend is implemented; rely on the hardware E-stop instead.

## Reports, trends and offline analysis

* `/report [md|html] [path]` exports this session's latest result per test (with timestamps), evidence, diagnosis and host info (default `~/.robodiag/reports/`).
* `/trend` shows history alerts (repeated failures, regressions, slowdowns); also printed after `/run` and `/check`.
* `/bag <path>` (or `python3 robodiag_bag.py <path> [--expect /topic]`) checks a rosbag2 `.db3` offline: rate, gaps, stopped or missing topics. No MCAP, no message contents.

## How it works

```text
                    user
                     │
          ┌──────────┴──────────┐
          │                     │
    natural language        REPL commands
          │                     │
          ▼                     ▼
    request routing       direct dispatch
          │                     │
          └──────────┬──────────┘
                     ▼
          deterministic tool layer
                     │
          ┌──────────┼───────────┐
          │          │           │
       tests      history    Safety Gate
          │                      │
          └──────────┬───────────┘
                     │
                    RDCD
              when configured
                     │
                     ▼
                ROS 2 robot
```

RDCD decides which capabilities apply. The ROS graph provides the actual runtime evidence. The test layer evaluates that evidence. AI sits above the deterministic tools — it never replaces them.

## Project structure

| File | Purpose | ROS required? |
|---|---|---|
| `robodiag_ros2.py` | ROS node, CLI, REPL, topic tools, AI integration | Yes |
| `robodiag_core.py` | Test runner, history, Safety Gate, deterministic core | No |
| `robodiag_rdcd.py` | RDCD loading, validation, capability status | No |
| `robodiag_jev.py` | Jev routing and diagnostic state | No |
| `robodiag_config.py` | Env / `~/.robodiag.env` resolution and threshold profiles | No |
| `robodiag_report.py` | Report export (Markdown/HTML) and history trend alerts | No |
| `robodiag_bag.py` | Offline rosbag2 (sqlite3) health analysis | No |
| `robodiag` | Launcher | Shell / ROS environment |
| `rdcd/mini_pupper_2.yaml` | First robot-specific RDCD | No |
| `rdcd/qyro_q1.yaml` | QYRO Q1 (aimdk_msgs) robot-specific RDCD | No |

The deterministic core, RDCD logic, and Jev routing can all be tested without a running ROS environment.

## Installation with pip

`rclpy` and the ROS message packages come from your ROS 2 installation, not PyPI.

From source:

```bash
pip install -e ".[all]"
```

For ROS 2 Humble environments using an older system `setuptools`:

```bash
pip install --user --no-build-isolation ".[all]"
```

Once published to PyPI, the intended install is:

```bash
pip install robodiag-harness
```

or:

```bash
pip install "robodiag-harness[all]"
```

### Dependencies

| Dependency | Purpose |
|---|---|
| ROS 2 Humble | Current tested ROS environment |
| Python 3.10 | Runtime |
| `rich` | Terminal UI |
| `prompt_toolkit` | Optional command completion |
| `openai` | Optional AI agent |
| `controller_manager_msgs` | Optional ros2_control inspection |

## Testing

The core test suite runs without ROS 2 or API keys.

```bash
python3 -m unittest test_core
python3 -m unittest test_rdcd
python3 test_jev.py
python3 test_request_router.py
```

`test_core.py` — deterministic test runner, history, Safety Gate.

`test_rdcd.py` — RDCD loading, applicability, runtime availability, `NOT_SUPPORTED` behavior, system-health aggregation, RDCD-aware Safety Gate.

`test_jev.py` — offline routing checks plus optional live TypeSafe tests.

`test_request_router.py` — request classification and language handling.

## Design principles

**Evidence before reasoning**

Robot state comes from measured telemetry, not from an AI model's assumptions.

**Robot-specific applicability**

A missing capability and an unsupported capability are not the same thing. RDCD defines what RoboDiag should expect from a particular robot.

**Deterministic diagnostics**

Health tests return structured results based on measured evidence.

**Deterministic safety**

AI can request information, but it never decides whether motion or a write operation is safe.

**Generic robot access where possible**

RoboDiag can inspect arbitrary ROS topics without an RDCD. RDCD adds robot-specific diagnostic knowledge on top.

## Current limitations

RoboDiag is an experimental diagnostic harness, not a certified robot safety system.

The first RDCD targets Mini Pupper 2. Supporting more robot families means more RoboDiag-authored capability descriptions, and where needed, support for their interfaces.

The current software stop depends on the robot's ROS implementation and communication path.

Health checks can only evaluate what the robot makes observable.

AI-generated explanations may be wrong. Always review the underlying evidence.

## Future direction

RDCD exists to separate robot-specific diagnostic knowledge from the generic RoboDiag runtime.

The long-term model:

```text
Mini Pupper 2 + Mini Pupper RDCD
                │
                ▼
          RoboDiag Harness

Future robot + its RDCD
                │
                ▼
        same RoboDiag Harness
```

The RDCD schema is still experimental. Mini Pupper 2 is the first implementation, and it will teach us what belongs in the description before we generalize the format.

## Contributing

Bug reports, documentation improvements, diagnostic tests, and robot integrations are all welcome.

When reporting an issue, include: robot model, ROS 2 distribution, the command you ran, expected behavior, and relevant logs.

Strip credentials or private info from logs before posting.

## License

Apache License 2.0. See [LICENSE](LICENSE).

ROS and ROS 2 are trademarks of Open Robotics. This project is not affiliated with or endorsed by Open Robotics or Intrinsic.
