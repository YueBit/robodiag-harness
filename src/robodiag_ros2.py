#!/usr/bin/env python3
"""
RoboDiag ROS 2 Diagnostic Harness v0.2
======================================

Target: ROS 2 Humble (Python 3.10), but mostly distro-agnostic.

Capabilities
------------
- Inspect ROS graph: nodes / topics / services
- Collect standard /diagnostics (diagnostic_msgs/DiagnosticArray)
- Inspect ros2_control through controller_manager services when available
- Dynamically snapshot/sample arbitrary ROS topics without hard-coding message types
- Produce deterministic health tests and persist test history in SQLite
- Load a Robot Diagnostic Capability Description (RDCD) to restrict diagnostics
  to a robot's declared capabilities
- Safety Gate for motion-related extensions
- Emergency stop fallback: publish zero geometry_msgs/Twist to a configurable cmd_vel topic
- Optional Trigger-based E-stop service
- Optional DeepSeek/OpenAI-compatible diagnostic Agent with function calling
- Optional Jev (System One) next-tool router: Jev decides which evidence to
  collect next, the LLM writes the final diagnosis

Design rule
-----------
The LLM may request evidence and tests, but deterministic code decides whether a
write/motion operation is permitted. The default version does NOT include any test
that intentionally moves the robot.

Examples
--------
    source /opt/ros/humble/setup.bash
    source ~/robot_ws/install/setup.bash
    python3 src/robodiag_ros2.py

    python3 src/robodiag_ros2.py --cmd-vel-topic /cmd_vel
    python3 src/robodiag_ros2.py --controller-manager /controller_manager
    python3 src/robodiag_ros2.py --estop-service /emergency_stop
    python3 src/robodiag_ros2.py --rdcd mini_pupper_2

REPL commands
-------------
    /help
    /doctor
    /graph
    /diagnostics
    /control
    /check
    /healthcheck
    /topic /joint_states
    /sample /joint_states 5 5
    /tests
    /run joint_states_health
    /history 10
    /baseline
    /rdcd
    /rdcd-guess
    /timeline 20
    /stop
    /quit

Environment variables
---------------------
    # LLM — any OpenAI-compatible API (OpenAI, DeepSeek, DashScope, ...)
    LLM_API_KEY
    LLM_BASE_URL=https://api.deepseek.com
    LLM_MODEL=deepseek-chat

    # OpenAI SDK-style aliases (also accepted)
    OPENAI_API_KEY
    OPENAI_BASE_URL=https://api.openai.com/v1
    OPENAI_MODEL=gpt-4o-mini

    # Legacy DeepSeek names (still accepted)
    DEEPSEEK_API_KEY
    DEEPSEEK_BASE_URL=https://api.deepseek.com
    DEEPSEEK_MODEL=deepseek-chat

    # Jev (System 1 router)
    JEV_API_KEY
    JEV_BASE_URL=https://api.typesafe.ai
    JEV_MODEL=jev-latest

    # Legacy TypeSafe names (still accepted)
    TYPESAFE_API_KEY
    TYPESAFE_BASE_URL=https://api.typesafe.ai
    TYPESAFE_MODEL=jev-latest

    ROBODIAG_MIN_BATTERY_PCT=0.10
    ROBODIAG_MIN_BATTERY_V=0.0
    ROBODIAG_MAX_BATTERY_AGE_S=5.0
    ROBODIAG_MAX_DIAG_AGE_S=5.0
    ROBODIAG_MAX_JOINT_STATE_AGE_S=1.0
    ROBODIAG_DB=~/.robodiag_ros2.db
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import shlex
import traceback
import sys
import threading
import time
from collections import deque
from contextlib import nullcontext, redirect_stdout
from pathlib import Path
from typing import Any, Callable

from robodiag_jev import (
    JEV_ACTIONS,
    LANGUAGE_NAMES,
    QUERY_CAPABILITIES,
    refine_query_capability,
    DiagnosticState,
    Evidence,
    JevClient,
    JevDecision,
    JevError,
    JevRouter,
    RequestMode,
    RequestRoute,
    RequestRouter,
    TYPESAFE_DEFAULT_BASE_URL,
    TYPESAFE_DEFAULT_MODEL,
    TestResult,
    ToolCall,
    VERIFY_MAX_CHECKS_PER_ROUND,
    detect_language,
    parse_verification_plan,
    unmet_evidence_requirements,
    validated_verification_checks,
)

from robodiag_bag import BagError, analyze_bag, format_bag_report
from robodiag_config import (
    _JEV_API_KEY_ENV,
    _JEV_BASE_URL_ENV,
    _JEV_MODEL_ENV,
    _LLM_API_KEY_ENV,
    _LLM_BASE_URL_ENV,
    _LLM_MODEL_ENV,
    _llm_provider_defaults,
    _normalize_llm_base_url,
    _resolve_env,
    _resolve_env_source,
    apply_profile,
    env_float,
    list_profiles,
    load_env,
    normalize_proxy_env,
)
from robodiag_report import analyze_trend, build_report_data, format_coverage, format_trend, summarize_results, write_report
from robodiag_core import (
    SensorAlias,
    match_sensor_alias,
    resolve_topic,
    topics_for_alias,
    is_host_resource_query,
    host_resources,
    DIAG_ERROR,
    DIAG_OK,
    DIAG_WARN,
    BaselineStore,
    HistoryStore,
    SafetyGate,
    TEST_CATALOG,
    TF_MAX_STAMP_OFFSET_S,
    TestRunner,
    _jsonable,
    _result_ok,
    build_action_capabilities,
    compact,
    is_constant_zero,
    is_verify_request,
    load_entry_point_tests,
    normalize_battery_sample,
    normalize_joint_sample,
    now_iso,
    rate_thresholds,
    sample_activity_summary,
    stats_from_samples,
)

from robodiag_rdcd import (
    AVAILABLE,
    MISSING,
    Rdcd,
    RdcdError,
    capability_status,
    load_rdcd,
    validate_rdcd,
)

# ──────────────────────────────────────────────────────────────────────────────
# REPL line editing / completion
#
# prompt_toolkit provides a live completion menu (dropdown) for slash commands.
# readline is kept as a fallback so Console.input() still handles arrow keys and
# history when prompt_toolkit is missing or stdin is not a TTY.
try:
    from prompt_toolkit import PromptSession
    from prompt_toolkit.auto_suggest import AutoSuggestFromHistory
    from prompt_toolkit.completion import Completer, Completion
    from prompt_toolkit.formatted_text import ANSI as _ANSI
    from prompt_toolkit.history import FileHistory

    _HAVE_PROMPT_TOOLKIT = True
except ImportError:  # pragma: no cover - optional dependency
    _HAVE_PROMPT_TOOLKIT = False

try:
    import atexit
    import readline

    _HISTORY_FILE = Path.home() / ".robodiag_ros2_readline_history"
    try:
        readline.read_history_file(_HISTORY_FILE)
    except OSError:
        pass
    readline.set_history_length(1000)

    def _save_readline_history() -> None:
        try:
            readline.write_history_file(_HISTORY_FILE)
        except OSError:
            pass

    atexit.register(_save_readline_history)
except ImportError:  # pragma: no cover - readline missing on some Python builds
    pass

# ──────────────────────────────────────────────────────────────────────────────
# Friendly dependency checks
# ──────────────────────────────────────────────────────────────────────────────
try:
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
except ImportError as exc:
    print("RoboDiag requires ROS 2 Python (rclpy).", file=sys.stderr)
    print("Source your ROS environment first, e.g. source /opt/ros/humble/setup.bash", file=sys.stderr)
    raise SystemExit(2) from exc

try:
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Twist
    from rcl_interfaces.msg import Log
    from sensor_msgs.msg import BatteryState, JointState, Imu
    from std_srvs.srv import Trigger
    from rosidl_runtime_py.convert import message_to_ordereddict
    from rosidl_runtime_py.utilities import get_message
except ImportError as exc:
    print(f"Missing ROS package dependency: {exc}", file=sys.stderr)
    print("For Humble, install common packages such as diagnostic-msgs, sensor-msgs, geometry-msgs.", file=sys.stderr)
    raise SystemExit(2) from exc

try:
    from rich.console import Console
    from rich.live import Live
    from rich.markup import escape
    from rich.markdown import Markdown
    from rich.panel import Panel
    from rich.progress import BarColumn, Progress, SpinnerColumn, TextColumn, TimeElapsedColumn
    from rich.table import Table
    from rich.text import Text
except ImportError as exc:
    print("Missing Python package 'rich'. Install with: python3 -m pip install --user rich", file=sys.stderr)
    raise SystemExit(2) from exc

import importlib.util

# AI is optional. ``import openai`` alone takes ~8 s on a Raspberry Pi, so it is only
# probed here and the real import happens lazily (warmed up in a background thread).
_OPENAI_AVAILABLE = importlib.util.find_spec("openai") is not None


class _LazyOpenAI:
    """OpenAI client proxy that defers the slow SDK import until first use."""

    def __init__(self, **kwargs: Any) -> None:
        self._kwargs = kwargs
        self._real: Any = None
        self._lock = threading.Lock()

    def _resolve(self) -> Any:
        with self._lock:
            if self._real is None:
                from openai import OpenAI

                self._real = OpenAI(**self._kwargs)
        return self._real

    def warm_up(self) -> None:
        def _run() -> None:
            try:
                self._resolve()
            except Exception as exc:  # noqa: BLE001 - also surfaces again on first real use
                console.print(f"[yellow]LLM client failed to initialise ({type(exc).__name__}: {exc}); "
                              "the agent will not work until this is fixed.[/yellow]")

        threading.Thread(target=_run, name="openai-warmup", daemon=True).start()

    def __getattr__(self, name: str) -> Any:
        if name.startswith("_"):
            raise AttributeError(name)
        return getattr(self._resolve(), name)


VERSION = "0.5.0"

# Set ROBODIAG_VERBOSE=1 to see per-decision routing probabilities and other
# diagnostic traces. The default keeps the agent output focused on results.
VERBOSE = os.environ.get("ROBODIAG_VERBOSE", "").strip().lower() not in ("", "0", "false", "no")

console = Console()


def _trace_preview(result: str) -> str:
    """Keep the inline tool trace short by default; full when VERBOSE."""
    limit = 420 if VERBOSE else 120
    return result if len(result) <= limit else result[:limit] + " …"


BANNER = [
    "██████╗  ██████╗ ██████╗  ██████╗ ██████╗ ██╗ █████╗  ██████╗ ",
    "██╔══██╗██╔═══██╗██╔══██╗██╔═══██╗██╔══██╗██║██╔══██╗██╔════╝ ",
    "██████╔╝██║   ██║██████╔╝██║   ██║██║  ██║██║███████║██║  ███╗",
    "██╔══██╗██║   ██║██╔══██╗██║   ██║██║  ██║██║██╔══██║██║   ██║",
    "██║  ██║╚██████╔╝██████╔╝╚██████╔╝██████╔╝██║██║  ██║╚██████╔╝",
    "╚═╝  ╚═╝ ╚═════╝ ╚═════╝  ╚═════╝ ╚═════╝ ╚═╝╚═╝  ╚═╝ ╚═════╝ ",
]
BANNER_WIDTH = max(map(len, BANNER))
BANNER_FRAMES = 36
PALETTE = ("#A5F3FC", "#22D3EE", "#00B8E6", "#2997FF", "#627CFF", "#9985FA")
_PULSE = (
    "         ╭╮          ",
    "         ││          ",
    "   ╭╮    ││   ╭──╮   ",
    "───╯╰──╮ ││ ╭─╯  ╰───",
    "       ╰─╯│ │        ",
    "          ╰─╯        ",
)


def banner_text(frame: int, width: int | None = None) -> Text:
    pad = " " * max(0, (width - BANNER_WIDTH) // 2) if width else " "
    head = frame * 3
    t = Text()
    for li, line in enumerate(BANNER):
        t.append(pad)
        for ci, ch in enumerate(line):
            age = head - ci
            if age < 0:
                t.append("─" if li == 3 else " ", style="#16465B")
            elif age < 12:
                pulse = _PULSE[li][ci % len(_PULSE[li])]
                t.append(pulse, style="#ECFEFF" if age < 3 else "#2DD4BF")
            elif ch == " ":
                t.append(" ")
            elif age < 18 + (ci * 7 + li * 3) % 5:
                t.append("░▒▓"[(age - 12) // 4], style="#38BDF8")
            else:
                shine = abs((frame - 25) * 8 - ci - 2 * li)
                style = "#F0FDFF" if shine < 3 else "#67E8F9" if shine < 7 else PALETTE[li]
                t.append(ch, style=style)
        if li < len(BANNER) - 1:
            t.append("\n")
    return t


def play_banner() -> None:
    if not console.is_terminal or console.width < BANNER_WIDTH or console.height < 20:
        console.print(Text("RoboDiag", style="bold #22D3EE").append(f"  ·  ROS 2  ·  v{VERSION}", style="dim"))
        return
    console.clear()
    w = console.width
    with Live(banner_text(0, w), console=console, auto_refresh=False) as live:
        start = time.monotonic()
        for frame in range(1, BANNER_FRAMES + 1):
            # Skip overdue frames on slow remote terminals without extending startup.
            delay = start + frame / 30 - time.monotonic()
            if delay < 0 and frame != BANNER_FRAMES:
                continue
            time.sleep(max(0, delay))
            live.update(banner_text(frame, w), refresh=True)
    console.print()
    console.print(
        Text("ROS 2 Diagnostic Harness", style="bold #22D3EE")
        .append(f"  ·  v{VERSION}", style="dim"),
        justify="center",
    )


def print_startup(
    summary: dict[str, int], args: argparse.Namespace, agent: str | None,
    request_model: str | None, diagnostic_model: str | None, rdcd: Rdcd | None = None,
) -> None:
    compact = console.width < 64

    def row(label: str, value: str) -> None:
        prefix = f"{label:<13}" if compact else f"  {label:<15}"
        if len(prefix) + len(value) > console.width:
            prefix = f"{label}\n  " if compact else f"  {label}\n    "
        console.print(Text(prefix, style="#38BDF8").append(value))

    console.print()
    row("Robot", rdcd.name if rdcd else "Generic ROS 2")
    row("RDCD", rdcd.robot_id if rdcd else "Off")
    if args.device_id:
        row("Device", args.device_id)
    counts = []
    for key in ("nodes", "topics", "services"):
        count = summary[key]
        counts.append(f"{count} {key[:-1] if count == 1 else key}")
    row("ROS graph", " · ".join(counts))
    row("Stop topic", args.cmd_vel_topic)
    if args.estop_service:
        row("Stop service", args.estop_service)
    row("AI agent", agent or "Off")
    if request_model and request_model == diagnostic_model:
        row("Jev router", request_model)
    elif request_model or diagnostic_model:
        row("Jev requests", request_model or "Off")
        row("Jev diagnosis", diagnostic_model or "Off")
    else:
        row("Jev router", "Off · LLM function calling" if agent else "Off")
    row("History DB", args.db)
    console.print()
    if compact:
        console.print("[bold #22D3EE]/healthcheck   /help   /quit[/]")
    else:
        console.print("  [bold #22D3EE]/healthcheck[/]  Run checks    [bold #22D3EE]/help[/]  All commands    [bold #22D3EE]/quit[/]  Exit")


# ──────────────────────────────────────────────────────────────────────────────
# Helpers
# ──────────────────────────────────────────────────────────────────────────────
def _diag_level(value: Any) -> int:
    """DiagnosticStatus.level is a `byte` field; ROS 2 Humble maps it to bytes."""
    if isinstance(value, (bytes, bytearray)):
        return value[0] if value else DIAG_OK
    return int(value)


def to_builtin_message(msg: Any) -> dict[str, Any]:
    """Convert ROS message to JSON-safe dict and add useful derived fields."""
    raw = _jsonable(message_to_ordereddict(msg, truncate_length=256))

    # Make JointState evidence human-readable by joint name rather than only indices.
    if isinstance(msg, JointState):
        joints: dict[str, dict[str, float | None]] = {}
        for i, name in enumerate(msg.name):
            joints[name] = {
                "position": float(msg.position[i]) if i < len(msg.position) else None,
                "velocity": float(msg.velocity[i]) if i < len(msg.velocity) else None,
                "effort": float(msg.effort[i]) if i < len(msg.effort) else None,
            }
        raw["_joints"] = joints

    # Quaternion -> roll/pitch/yaw helps diagnosis without relying on the LLM to calculate.
    if isinstance(msg, Imu):
        q = msg.orientation
        x, y, z, w = float(q.x), float(q.y), float(q.z), float(q.w)
        sinr_cosp = 2.0 * (w * x + y * z)
        cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
        roll = math.atan2(sinr_cosp, cosr_cosp)
        sinp = 2.0 * (w * y - z * x)
        pitch = math.copysign(math.pi / 2, sinp) if abs(sinp) >= 1 else math.asin(sinp)
        siny_cosp = 2.0 * (w * z + x * y)
        cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
        yaw = math.atan2(siny_cosp, cosy_cosp)
        raw["_orientation_rpy_deg"] = {
            "roll": round(math.degrees(roll), 4),
            "pitch": round(math.degrees(pitch), 4),
            "yaw": round(math.degrees(yaw), 4),
        }

    return raw


# ──────────────────────────────────────────────────────────────────────────────
# Evidence / test model
#
# Evidence, TestResult, ToolCall and DiagnosticState now live in robodiag_jev.py
# (imported above) so the diagnostic state model is shared with the router layer
# and has no ROS or rich dependency.
# ──────────────────────────────────────────────────────────────────────────────


# ──────────────────────────────────────────────────────────────────────────────
# ROS 2 probe node
# ──────────────────────────────────────────────────────────────────────────────
class _TopicCollector:
    """Message sink for a long-lived ad-hoc topic subscription.

    rclpy's MultiThreadedExecutor corrupts its wait set when a subscription is
    destroyed from a non-executor thread while the executor is spinning; after
    that, newly created subscriptions never receive messages. The harness keeps
    one subscription per probed topic for the whole session and routes deliveries
    through this collector instead of create/destroy churn.
    """

    def __init__(self, type_name: str) -> None:
        self.type_name = type_name
        self._lock = threading.Lock()
        self._collecting = False
        self._sample = False
        self._start = 0.0
        self._duration = 0.0
        self._min_interval = 0.0
        self._last_kept = 0.0
        self._sink: list[dict[str, Any]] = []
        self.received = 0
        self.times: list[float] = []
        self._first: dict[str, Any] | None = None
        self._first_at: str | None = None
        self._error: str | None = None
        self.first_event = threading.Event()
        self.discovered = threading.Event()

    def on_message(self, msg: Any) -> None:
        if not self.discovered.is_set():
            self.discovered.set()
        with self._lock:
            if not self._collecting:
                return
            now = time.monotonic()
            if now - self._start >= self._duration:
                return
            self.received += 1
            if now - self._last_kept < self._min_interval:
                return
            self._last_kept = now
            try:
                data = to_builtin_message(msg)
            except Exception as exc:  # noqa: BLE001
                self._error = f"message conversion failed: {type(exc).__name__}: {exc}"
                self.first_event.set()
                return
            if self._first is None:
                self._first = data
                self._first_at = now_iso()
                self.first_event.set()
            if self._sample:
                self._sink.append(data)
                self.times.append(now)

    def start(self, duration_s: float, rate_hz: float, sample: bool, start: float | None = None) -> None:
        with self._lock:
            self._collecting = True
            self._sample = sample
            self._start = time.monotonic() if start is None else start
            self._duration = duration_s
            self._min_interval = 0.0 if rate_hz <= 0 else 1.0 / rate_hz
            self._last_kept = -math.inf
            self.received = 0
            self.times = []
            self._sink = []
            self._first = None
            self._first_at = None
            self._error = None
            self.first_event.clear()

    def finish(self) -> tuple[list[dict[str, Any]], dict[str, Any] | None, str | None, str | None]:
        with self._lock:
            self._collecting = False
            return list(self._sink), self._first, self._first_at, self._error


class HarnessNode(Node):
    def __init__(
        self,
        controller_manager: str,
        cmd_vel_topic: str,
        estop_service: str | None,
        rdcd: Rdcd | None = None,
    ):
        super().__init__("robodiag_harness")
        self.controller_manager = controller_manager.rstrip("/") or "/controller_manager"
        self.cmd_vel_topic = cmd_vel_topic
        self.estop_service = estop_service
        self.rdcd = rdcd

        self._diag_lock = threading.Lock()
        self._diag_status: dict[str, dict[str, Any]] = {}
        self._last_diag_array_monotonic: float | None = None

        self._battery_lock = threading.Lock()
        self._last_battery: dict[str, Any] | None = None
        self._last_battery_monotonic: float | None = None

        self._joint_lock = threading.Lock()
        self._last_joint_state: dict[str, Any] | None = None
        self._last_joint_type: str | None = None
        self._last_joint_monotonic: float | None = None

        # Long-lived subscriptions for ad-hoc topic probing; see _dynamic_subscription().
        self._dyn_lock = threading.Lock()
        self._dyn_subs: dict[str, tuple[_TopicCollector, str, Any]] = {}

        # Best-effort subscriber is compatible with both common best-effort sensor
        # publishers and reliable publishers.
        self.sensor_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=20,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.diag_sub = self.create_subscription(
            DiagnosticArray, "/diagnostics", self._on_diagnostics, self.sensor_qos
        )

        self.battery_sub = None
        self.joint_sub = None
        self._ensure_common_subscriptions()

        self.cmd_vel_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)

        # /rosout ring buffer for time-aligned evidence (see /timeline).
        self._timeline_lock = threading.Lock()
        self._timeline: deque[dict[str, Any]] = deque(maxlen=200)
        self.rosout_sub = None
        self._ensure_rosout_subscription()

    def _topic_type_map(self) -> dict[str, list[str]]:
        return {name: types for name, types in self.get_topic_names_and_types()}

    def _ensure_common_subscriptions(self) -> None:
        topics = self._topic_type_map()
        # Battery telemetry is only searched for when the active RDCD declares a
        # battery capability (or in generic mode, where we auto-discover). A
        # robot whose RDCD has no battery capability must not trigger battery
        # subscription or be treated as missing battery data.
        if self.rdcd is None or self.rdcd.has("battery"):
            if self.battery_sub is None:
                cap = self.rdcd.get("battery") if self.rdcd is not None else None
                if cap is not None:
                    # RDCD declares the topic and message type (e.g. QYRO's
                    # aimdk_msgs/msg/Bms); subscribe with the actual type and pass
                    # the type name so the callback can normalize the payload.
                    msg_type, type_name, err = self.resolve_topic_type(cap.topic)
                    if err is None and msg_type is not None:
                        self.battery_sub = self.create_subscription(
                            msg_type, cap.topic,
                            lambda m, t=type_name: self._on_battery(m, t),
                            self.sensor_qos,
                        )
                else:
                    candidates = [
                        name
                        for name, types in topics.items()
                        if "sensor_msgs/msg/BatteryState" in types
                    ]
                    if candidates:
                        # Prefer the conventional name if present.
                        topic = "/battery_state" if "/battery_state" in candidates else candidates[0]
                        self.battery_sub = self.create_subscription(
                            BatteryState, topic,
                            lambda m: self._on_battery(m, "sensor_msgs/msg/BatteryState"),
                            self.sensor_qos,
                        )
        # Joint states: prefer the RDCD-declared topic/type; fall back to the
        # conventional /joint_states with sensor_msgs/JointState.
        if self.joint_sub is None:
            cap = self.rdcd.get("joint_states") if self.rdcd is not None else None
            if cap is not None:
                msg_type, type_name, err = self.resolve_topic_type(cap.topic)
                if err is None and msg_type is not None:
                    self.joint_sub = self.create_subscription(
                        msg_type, cap.topic,
                        lambda m, t=type_name: self._on_joint_state(m, t),
                        self.sensor_qos,
                    )
            elif "/joint_states" in topics and "sensor_msgs/msg/JointState" in topics["/joint_states"]:
                self.joint_sub = self.create_subscription(
                    JointState, "/joint_states",
                    lambda m: self._on_joint_state(m, "sensor_msgs/msg/JointState"),
                    self.sensor_qos,
                )

    def _on_diagnostics(self, msg: DiagnosticArray) -> None:
        now_mono = time.monotonic()
        with self._diag_lock:
            self._last_diag_array_monotonic = now_mono
            for st in msg.status:
                self._diag_status[st.name] = {
                    "level": _diag_level(st.level),
                    "level_name": self.diag_level_name(_diag_level(st.level)),
                    "name": st.name,
                    "message": st.message,
                    "hardware_id": st.hardware_id,
                    "values": {kv.key: kv.value for kv in st.values},
                    "received_at": now_iso(),
                    "received_monotonic": now_mono,
                }

    def _on_battery(self, msg: Any, type_name: str) -> None:
        with self._battery_lock:
            norm = normalize_battery_sample(type_name, to_builtin_message(msg))
            self._last_battery = {
                "voltage": norm.get("voltage"),
                "percentage": norm.get("percentage"),
                "power_supply_status": norm.get("power_supply_status", 0),
                "present": norm.get("present", False),
                "temperature": norm.get("temperature"),
                "current": norm.get("current"),
                "message_type": type_name,
                "received_at": now_iso(),
            }
            self._last_battery_monotonic = time.monotonic()

    def _on_joint_state(self, msg: Any, type_name: str) -> None:
        with self._joint_lock:
            self._last_joint_state = to_builtin_message(msg)
            self._last_joint_type = type_name
            self._last_joint_monotonic = time.monotonic()

    @staticmethod
    def diag_level_name(level: int) -> str:
        return {0: "OK", 1: "WARN", 2: "ERROR", 3: "STALE"}.get(level, f"UNKNOWN({level})")

    @staticmethod
    def rosout_level_name(level: int) -> str:
        return {10: "DEBUG", 20: "INFO", 30: "WARN", 40: "ERROR", 50: "FATAL"}.get(
            level, f"LEVEL({level})"
        )

    def _ensure_rosout_subscription(self) -> None:
        """Subscribe to /rosout (reliable QoS) for the /timeline ring buffer."""
        if self.rosout_sub is None:
            try:
                self.rosout_sub = self.create_subscription(Log, "/rosout", self._on_rosout, 20)
            except Exception:  # noqa: BLE001 - rosout is best-effort evidence
                self.rosout_sub = None

    def _on_rosout(self, msg: Log) -> None:
        # rcl_interfaces/msg/Log stores the text in ``msg``; there is no
        # ``message`` field. Accessing it raised AttributeError inside the
        # executor callback and killed the whole rclpy spin thread.
        with self._timeline_lock:
            self._timeline.append({
                "stamp": now_iso(),
                "monotonic": time.monotonic(),
                "level": int(msg.level),
                "level_name": self.rosout_level_name(int(msg.level)),
                "name": str(msg.name),
                "message": str(getattr(msg, "msg", "") or "")[:200],
                "file": str(msg.file),
                "line": int(msg.line),
            })

    def get_timeline(self, limit: int = 50) -> dict[str, Any]:
        """Return the most recent /rosout entries in arrival order."""
        with self._timeline_lock:
            entries = list(self._timeline)
        return {
            "ok": True,
            "source": "/rosout",
            "count": len(entries),
            "entries": entries[-limit:],
        }

    # ── Graph ────────────────────────────────────────────────────────────────
    def inspect_graph(self) -> dict[str, Any]:
        self._ensure_common_subscriptions()
        nodes = [
            {"name": name, "namespace": ns}
            for name, ns in self.get_node_names_and_namespaces()
        ]
        topics = [
            {"name": name, "types": types}
            for name, types in self.get_topic_names_and_types()
        ]
        services = [
            {"name": name, "types": types}
            for name, types in self.get_service_names_and_types()
        ]
        return {
            "ok": True,
            "summary": {
                "nodes": len(nodes),
                "topics": len(topics),
                "services": len(services),
            },
            "nodes": sorted(nodes, key=lambda x: (x["namespace"], x["name"])),
            "topics": sorted(topics, key=lambda x: x["name"]),
            "services": sorted(services, key=lambda x: x["name"]),
        }

    # ── Diagnostics ──────────────────────────────────────────────────────────
    def get_diagnostics(self, include_ok: bool = True) -> dict[str, Any]:
        with self._diag_lock:
            rows = []
            now_mono = time.monotonic()
            for item in self._diag_status.values():
                row = dict(item)
                age = now_mono - float(row.pop("received_monotonic", now_mono))
                row["age_s"] = round(age, 3)
                if include_ok or row["level"] != DIAG_OK:
                    rows.append(row)
            rows.sort(key=lambda x: (-x["level"], x["name"]))

            overall = "UNKNOWN"
            if rows or self._diag_status:
                levels = [int(x["level"]) for x in self._diag_status.values()]
                worst = max(levels) if levels else -1
                overall = self.diag_level_name(worst)

            age = (
                None
                if self._last_diag_array_monotonic is None
                else round(now_mono - self._last_diag_array_monotonic, 3)
            )

        return {
            "ok": True,
            "available": bool(self._diag_status),
            "overall": overall,
            "last_array_age_s": age,
            "count": len(self._diag_status),
            "statuses": rows,
        }

    # ── Dynamic topic snapshot / sampling ───────────────────────────────────
    def resolve_topic_type(self, topic: str) -> tuple[type | None, str | None, str | None]:
        mapping = self._topic_type_map()
        if topic not in mapping:
            return None, None, f"topic not found: {topic}"
        types = mapping[topic]
        if not types:
            return None, None, f"topic has no discovered type: {topic}"
        if len(types) > 1:
            # Multiple types on one name is unusual and unsafe for automatic selection.
            return None, None, f"topic has multiple types {types}; refusing to guess"
        type_name = types[0]
        try:
            msg_type = get_message(type_name)
        except (AttributeError, ModuleNotFoundError, ValueError) as exc:
            return None, type_name, f"cannot import {type_name}: {exc}"
        return msg_type, type_name, None

    def _dynamic_subscription(
        self, topic: str
    ) -> tuple[_TopicCollector | None, str | None, str | None]:
        """Return a reusable collector for `topic`, creating its subscription once.

        Subscriptions are never destroyed while the executor spins: doing so from
        the REPL thread corrupts rclpy's MultiThreadedExecutor wait set, after
        which further subscriptions silently receive nothing.
        """
        with self._dyn_lock:
            entry = self._dyn_subs.get(topic)
            if entry is not None:
                return entry[0], entry[1], None
            msg_type, type_name, err = self.resolve_topic_type(topic)
            if err:
                return None, None, err
            collector = _TopicCollector(type_name)
            sub = self.create_subscription(msg_type, topic, collector.on_message, self.sensor_qos)
            self._dyn_subs[topic] = (collector, type_name, sub)
            return collector, type_name, None

    # ── TF / time sync ───────────────────────────────────────────────────────
    def _ensure_tf_subscriptions(self) -> str | None:
        """Create the long-lived /tf and /tf_static subscriptions once; return an error string or None."""
        with self._dyn_lock:
            if getattr(self, "_tf_subs", None) is not None:
                return None
            try:
                from tf2_msgs.msg import TFMessage
            except ImportError:
                return "tf2_msgs is not installed"
            self._tf_lock = threading.Lock()
            self._tf_edges: dict[tuple[str, str], dict[str, Any]] = {}
            static_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100,
                                    reliability=ReliabilityPolicy.RELIABLE,
                                    durability=DurabilityPolicy.TRANSIENT_LOCAL)
            dyn_qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=100,
                                 reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.VOLATILE)
            self._tf_subs = (
                self.create_subscription(TFMessage, "/tf", lambda m: self._on_tf(m, False), dyn_qos),
                self.create_subscription(TFMessage, "/tf_static", lambda m: self._on_tf(m, True), static_qos),
            )
            return None

    def _on_tf(self, msg: Any, static: bool) -> None:
        now = self.get_clock().now().nanoseconds / 1e9
        with self._tf_lock:
            for t in msg.transforms:
                stamp = t.header.stamp.sec + t.header.stamp.nanosec / 1e9
                key = (t.header.frame_id.lstrip("/"), t.child_frame_id.lstrip("/"))
                e = self._tf_edges.setdefault(key, {"count": 0})
                e.update(static=static, last_recv=now, offset=(stamp - now) if stamp > 0 else None)
                e["count"] += 1

    def sample_tf(self, duration_s: float = 3.0) -> dict[str, Any]:
        """Collect transforms for ``duration_s`` and describe the frame tree (see analyze_tf in robodiag_core)."""
        err = self._ensure_tf_subscriptions()
        if err:
            return {"ok": False, "error": err}
        duration_s = max(0.5, min(float(duration_s), 30.0))
        with self._tf_lock:
            for e in self._tf_edges.values():
                if not e["static"]:
                    e["count"] = 0  # per-window count for dynamic transforms
        time.sleep(duration_s)
        now = self.get_clock().now().nanoseconds / 1e9
        with self._tf_lock:
            edges = [
                {"parent": p, "child": c, "static": e["static"], "count": e["count"],
                 "last_age_s": round(now - e["last_recv"], 3),
                 "stamp_offset_s": None if e["offset"] is None else round(e["offset"], 3)}
                for (p, c), e in self._tf_edges.items()
            ]
        if not edges:
            return {"ok": False, "error": "no transforms on /tf or /tf_static"}
        return {"ok": True, "duration_s": duration_s, "edges": sorted(edges, key=lambda x: (x["parent"], x["child"]))}

    def topic_snapshot(self, topic: str, timeout_s: float = 3.0) -> dict[str, Any]:
        timeout_s = max(0.2, min(float(timeout_s), 15.0))
        collector, type_name, err = self._dynamic_subscription(topic)
        if err:
            return {"ok": False, "error": err, "topic": topic}
        assert collector is not None and type_name is not None

        collector.start(timeout_s, rate_hz=0.0, sample=False)
        try:
            got = collector.first_event.wait(timeout_s)
        finally:
            _, first, first_at, conv_err = collector.finish()

        if conv_err:
            return {"ok": False, "topic": topic, "type": type_name, "error": conv_err}
        if not got or first is None:
            return {
                "ok": False,
                "topic": topic,
                "type": type_name,
                "error": f"no message within {timeout_s:.1f}s",
            }
        return {
            "ok": True,
            "topic": topic,
            "type": type_name,
            "received_at": first_at or now_iso(),
            "message": first,
        }

    def sample_topic(
        self,
        topic: str,
        duration_s: float = 5.0,
        rate_hz: float = 5.0,
    ) -> dict[str, Any]:
        return self.sample_topics((topic,), duration_s, rate_hz)[0][0]

    def sample_topics(
        self, topics: tuple[str, ...], duration_s: float, rate_hz: float,
    ) -> list[tuple[dict[str, Any], list[tuple[float, dict[str, Any]]]]]:
        """Arm all subscriptions before waiting; keep timed frames out of persisted summaries."""
        duration_s = max(0.5, min(float(duration_s), 30.0))
        rate_hz = max(0.2, min(float(rate_hz), 50.0))
        subscriptions = {topic: self._dynamic_subscription(topic) for topic in topics}
        active = {t: c for t, (c, _, err) in subscriptions.items() if c is not None and not err}
        # Exclude initial DDS matching latency from the shared measurement window.
        if self.rdcd:
            deadline = time.monotonic() + 0.5
            for spec in self.rdcd.capabilities.values():
                if spec.expected_rate_hz and spec.topic in active:
                    active[spec.topic].discovered.wait(max(0, deadline - time.monotonic()))
        start = time.monotonic()
        finished = {}
        try:
            for collector in active.values():
                collector.start(duration_s, rate_hz, sample=True, start=start)
            if active:
                time.sleep(max(0.0, start + duration_s - time.monotonic()))
        finally:
            for topic, collector in active.items():
                finished[topic] = collector.finish()

        results = []
        for topic in topics:
            collector, type_name, err = subscriptions[topic]
            if err or collector is None:
                results.append(({"ok": False, "error": err, "topic": topic}, []))
                continue
            rows, _, _, conv_err = finished[topic]
            summary = {
                "topic": topic, "type": type_name, "duration_s": duration_s,
                "received": collector.received,
                "received_rate_hz": round(collector.received / duration_s, 3),
                "requested_rate_hz": rate_hz, "samples": len(rows),
                "effective_rate_hz": round(len(rows) / duration_s, 3),
            }
            if conv_err or not rows:
                summary.update(ok=False, error=conv_err or f"no samples received during {duration_s:.1f}s")
                results.append((summary, []))
                continue
            summary.update(ok=True, statistics=stats_from_samples(rows), first=rows[0], last=rows[-1])
            results.append((summary, list(zip(collector.times, rows))))
        return results

    # ── ros2_control ─────────────────────────────────────────────────────────
    def _wait_future(self, future: Any, timeout_s: float) -> tuple[bool, Any]:
        end = time.monotonic() + timeout_s
        while time.monotonic() < end:
            if future.done():
                try:
                    return True, future.result()
                except Exception as exc:  # noqa: BLE001
                    return False, f"{type(exc).__name__}: {exc}"
            time.sleep(0.03)
        return False, "timeout"

    def inspect_ros2_control(self, timeout_s: float = 2.0) -> dict[str, Any]:
        try:
            from controller_manager_msgs.srv import (
                ListControllers,
                ListHardwareComponents,
                ListHardwareInterfaces,
            )
        except ImportError as exc:
            return {
                "ok": False,
                "available": False,
                "error": f"controller_manager_msgs not installed: {exc}",
            }

        base = self.controller_manager
        specs = [
            ("controllers", ListControllers, f"{base}/list_controllers"),
            ("hardware_components", ListHardwareComponents, f"{base}/list_hardware_components"),
            ("hardware_interfaces", ListHardwareInterfaces, f"{base}/list_hardware_interfaces"),
        ]
        out: dict[str, Any] = {"ok": True, "available": False, "controller_manager": base}
        clients = []
        try:
            for key, srv_type, srv_name in specs:
                cli = self.create_client(srv_type, srv_name)
                clients.append(cli)
                if not cli.wait_for_service(timeout_sec=0.5):
                    out[key] = {"available": False, "service": srv_name}
                    continue
                out["available"] = True
                fut = cli.call_async(srv_type.Request())
                ok, resp = self._wait_future(fut, timeout_s)
                if not ok:
                    out[key] = {"available": True, "error": resp}
                    continue
                out[key] = {"available": True, "data": _jsonable(message_to_ordereddict(resp))}
        finally:
            for cli in clients:
                try:
                    self.destroy_client(cli)
                except Exception:
                    pass

        if not out["available"]:
            out["ok"] = False
            out["error"] = f"controller manager services not found under {base}"
        return out

    # ── Common cached health evidence ────────────────────────────────────────
    def battery_state(self) -> dict[str, Any]:
        if self.rdcd is not None and not self.rdcd.has("battery"):
            return {"available": False, "not_supported": True, "robot": self.rdcd.name}
        self._ensure_common_subscriptions()
        with self._battery_lock:
            if self._last_battery is None:
                return {"available": False}
            age = (
                None
                if self._last_battery_monotonic is None
                else time.monotonic() - self._last_battery_monotonic
            )
            return {"available": True, "age_s": round(age or 0.0, 3), **self._last_battery}

    def joint_state_cached(self) -> dict[str, Any]:
        self._ensure_common_subscriptions()
        with self._joint_lock:
            if self._last_joint_state is None:
                return {"available": False}
            age = (
                None
                if self._last_joint_monotonic is None
                else time.monotonic() - self._last_joint_monotonic
            )
            return {
                "available": True,
                "age_s": round(age or 0.0, 3),
                "message": self._last_joint_state,
                "message_type": self._last_joint_type,
                "joints": normalize_joint_sample(
                    self._last_joint_type or "sensor_msgs/msg/JointState", self._last_joint_state
                ),
            }

    # ── Emergency stop fallback ──────────────────────────────────────────────
    def emergency_stop(self) -> dict[str, Any]:
        """
        Best-effort software stop, NOT a certified hardware E-stop.

        1) publish zero Twist multiple times;
        2) optionally call a user-configured std_srvs/Trigger service.
        """
        actions: list[dict[str, Any]] = []
        zero = Twist()
        try:
            for _ in range(5):
                self.cmd_vel_pub.publish(zero)
                time.sleep(0.04)
            actions.append({"type": "cmd_vel_zero", "topic": self.cmd_vel_topic, "ok": True})
        except Exception as exc:  # noqa: BLE001
            actions.append({"type": "cmd_vel_zero", "topic": self.cmd_vel_topic, "ok": False, "error": str(exc)})

        if self.estop_service:
            cli = self.create_client(Trigger, self.estop_service)
            try:
                if cli.wait_for_service(timeout_sec=0.8):
                    fut = cli.call_async(Trigger.Request())
                    ok, resp = self._wait_future(fut, 2.0)
                    if ok:
                        actions.append(
                            {
                                "type": "trigger_estop",
                                "service": self.estop_service,
                                "ok": bool(resp.success),
                                "message": resp.message,
                            }
                        )
                    else:
                        actions.append({"type": "trigger_estop", "service": self.estop_service, "ok": False, "error": resp})
                else:
                    actions.append({"type": "trigger_estop", "service": self.estop_service, "ok": False, "error": "service unavailable"})
            finally:
                try:
                    self.destroy_client(cli)
                except Exception:
                    pass

        return {
            "ok": any(a.get("ok") for a in actions),
            "warning": "software stop only; this is not a certified hardware emergency stop",
            "actions": actions,
        }


# ──────────────────────────────────────────────────────────────────────────────
# LLM tools / Agent
# ──────────────────────────────────────────────────────────────────────────────
TOOLS = [
    {
        "type": "function",
        "function": {
            "name": "inspect_graph",
            "description": "Inspect the current ROS 2 graph: nodes, topics, services and their types. Read-only.",
            "parameters": {"type": "object", "properties": {}, "required": []},
        },
    },
    {
        "type": "function",
        "function": {
            "name": "get_diagnostics",
            "description": "Read cached standard ROS /diagnostics statuses. Use this early for component-level faults.",
            "parameters": {
                "type": "object",
                "properties": {"include_ok": {"type": "boolean", "description": "Include OK entries; default false."}},
                "required": [],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "inspect_ros2_control",
            "description": "Inspect ros2_control controllers, hardware components and interfaces using controller_manager services. Read-only; may be unavailable on robots that do not use ros2_control.",
            "parameters": {"type": "object", "properties": {}, "required": []},
        },
    },
    {
        "type": "function",
        "function": {
            "name": "get_topic_snapshot",
            "description": "Read one message from any discovered ROS 2 topic by dynamically loading its message type.",
            "parameters": {
                "type": "object",
                "properties": {
                    "topic": {"type": "string", "description": "Absolute topic name, e.g. /joint_states or /imu/data"},
                    "timeout_s": {"type": "number", "description": "Wait timeout, default 3 seconds, max 15"},
                },
                "required": ["topic"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "sample_topic",
            "description": "Sample any discovered ROS 2 topic over a time window and calculate numeric min/max/mean/std/range. Use this for jitter, drift, dropouts and intermittent faults.",
            "parameters": {
                "type": "object",
                "properties": {
                    "topic": {"type": "string"},
                    "duration_s": {"type": "number", "description": "0.5-30 seconds, default 5"},
                    "rate_hz": {"type": "number", "description": "0.2-50 Hz, default 5"},
                },
                "required": ["topic"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "list_tests",
            "description": "List deterministic RoboDiag test cases. v0.2 tests are read-only and never intentionally move the robot.",
            "parameters": {"type": "object", "properties": {}, "required": []},
        },
    },
    {
        "type": "function",
        "function": {
            "name": "run_test",
            "description": "Run one deterministic RoboDiag health test by test_id. v0.2 test catalog is read-only.",
            "parameters": {
                "type": "object",
                "properties": {"test_id": {"type": "string", "enum": list(TEST_CATALOG.keys())}},
                "required": ["test_id"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "query_history",
            "description": "Read recent deterministic RoboDiag test history from local SQLite.",
            "parameters": {
                "type": "object",
                "properties": {"limit": {"type": "integer", "description": "1-100, default 10"}},
                "required": [],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "check_motion_safety",
            "description": "Run deterministic motion Safety Gate checks. This does not move the robot.",
            "parameters": {"type": "object", "properties": {}, "required": []},
        },
    },
    {
        "type": "function",
        "function": {
            "name": "emergency_stop",
            "description": "Immediately request a software stop. This publishes zero Twist and optionally invokes the configured Trigger E-stop service. Call without confirmation if a dangerous motion is observed. It is not a certified hardware E-stop.",
            "parameters": {"type": "object", "properties": {}, "required": []},
        },
    },
    {
        "type": "function",
        "function": {
            "name": "query_baseline",
            "description": "Read the rolling baseline statistics (n/mean/std/min/max per metric) used to detect drift from normal. Useful when comparing current values against what the robot normally does.",
            "parameters": {"type": "object", "properties": {}, "required": []},
        },
    },
    {
        "type": "function",
        "function": {
            "name": "get_host_resources",
            "description": "CPU usage, load average, memory and temperature of the computer running robodiag-harness (usually the robot). Use for CPU/memory/temperature questions. Read-only.",
            "parameters": {"type": "object", "properties": {}, "required": []},
        },
    },
    {
        "type": "function",
        "function": {
            "name": "get_timeline",
            "description": "Read recent /rosout log entries in arrival order (time-aligned evidence) to correlate events around a fault. Read-only.",
            "parameters": {
                "type": "object",
                "properties": {"limit": {"type": "integer", "description": "1-200, default 50"}},
                "required": [],
            },
        },
    },
]


SYSTEM_PROMPT = f"""You are RoboDiag ROS 2 Diagnostic Agent v{VERSION}, running in a terminal next to the robot.

Your job: use real ROS 2 evidence to locate problems in the robot's software, communication, sensors, controllers and actuator chain.

Principles:
1. Gather evidence first, then reason. Do not invent the current hardware state from the robot model or general assumptions.
2. Prefer standard ROS capabilities: ROS graph, /diagnostics, /joint_states, IMU/Battery topics, ros2_control.
3. When suspecting jitter/drift/intermittent faults, use sample_topic instead of looking at a single frame only.
4. Conclusions must distinguish: measured evidence / inference / still-missing information. Use "suspected" or "likely" for causes; say "confirmed" only when a deterministic test established it.
5. When a tool returns ok=false or unavailable, explicitly acknowledge that the evidence is unavailable; do not interpret "no data" as "normal".
6. emergency_stop is a software-level fallback, not a physical E-stop; if dangerous motion is observed you may call it immediately without user confirmation.
7. v0.2 has no diagnostic test that actively drives joints; do not claim that you made the robot perform a motion test.
8. Before writing a conclusion, run the read-only checks that would confirm or rule out your leading hypothesis; do not hand the operator checks you could have run yourself. Only list a check as a "recommended next step" if it is genuinely unavailable to you.
9. Match the tool to the question. CPU/memory/temperature questions -> get_host_resources. Never answer a question by running an unrelated test (e.g. system_health for a CPU question); if no tool can answer, say so plainly.
10. Answer in the same language as the operator (if the language is unclear, reply in English), organized as: verdict → confirmed findings → short assessment → suspected causes → genuinely unrun checks. Keep it engineering-focused, under about 250 words, and do not repeat the same evidence in more than one section.
"""


class AgentRuntime:
    def __init__(
        self,
        node: HarnessNode,
        runner: TestRunner,
        history: HistoryStore,
        gate: SafetyGate,
    ):
        self.node = node
        self.runner = runner
        self.history = history
        self.gate = gate

    def execute(self, name: str, args: dict[str, Any]) -> str:
        try:
            if name == "inspect_graph":
                return compact(self.node.inspect_graph())
            if name == "get_diagnostics":
                return compact(self.node.get_diagnostics(bool(args.get("include_ok", False))))
            if name == "inspect_ros2_control":
                return compact(self.node.inspect_ros2_control())
            if name == "get_topic_snapshot":
                return compact(self.node.topic_snapshot(args.get("topic", ""), float(args.get("timeout_s", 3.0))))
            if name == "sample_topic":
                return compact(
                    self.node.sample_topic(
                        args.get("topic", ""),
                        float(args.get("duration_s", 5.0)),
                        float(args.get("rate_hz", 5.0)),
                    )
                )
            if name == "list_tests":
                return compact({"ok": True, "tests": TEST_CATALOG})
            if name == "run_test":
                return compact(self.runner.run(str(args.get("test_id", ""))))
            if name == "query_history":
                return compact({"ok": True, "items": self.history.recent(int(args.get("limit", 10)))})
            if name == "check_motion_safety":
                return compact({"ok": True, **self.gate.check_for_motion()})
            if name == "query_baseline":
                baseline = self.runner.baseline
                if baseline is None:
                    return compact({"ok": False, "error": "baseline store not configured"})
                return compact({"ok": True, "metrics": baseline.stats()})
            if name == "get_host_resources":
                return compact(host_resources())
            if name == "get_timeline":
                return compact(self.node.get_timeline(int(args.get("limit", 50))))
            if name == "emergency_stop":
                return compact(self.node.emergency_stop())
            return compact({"ok": False, "error": f"unknown tool: {name}"})
        except Exception as exc:  # tools never throw to LLM
            return compact({"ok": False, "error": f"{type(exc).__name__}: {exc}"})


def parse_tool_args(raw: str) -> dict[str, Any] | None:
    try:
        value = json.loads(raw or "{}")
        return value if isinstance(value, dict) else None
    except ValueError:
        return None


def agent_turn(runtime: AgentRuntime, client: Any, model: str, messages: list[dict[str, Any]]) -> list[dict[str, Any]]:
    messages = list(messages)
    for _ in range(10):
        with console.status("[bold #00E5FF]Diagnosing…", spinner="dots"):
            try:
                resp = client.chat.completions.create(
                    model=model,
                    messages=messages,
                    tools=TOOLS,
                    temperature=0.2,
                )
            except KeyboardInterrupt:
                console.print("[yellow]Agent call interrupted.[/yellow]")
                return messages
            except Exception as exc:  # noqa: BLE001
                console.print(f"[red]LLM call failed: {type(exc).__name__}: {exc}[/red]")
                return messages

        msg = resp.choices[0].message
        record: dict[str, Any] = {"role": "assistant", "content": msg.content or ""}
        if msg.tool_calls:
            record["tool_calls"] = [tc.model_dump() for tc in msg.tool_calls]
        messages.append(record)

        if not msg.tool_calls:
            console.print(
                Panel(
                    Markdown(msg.content or "(empty)"),
                    border_style="#7C4DFF",
                    title=f"[bold]🩺 RoboDiag ROS 2 v{VERSION}[/bold]",
                )
            )
            return messages

        for tc in msg.tool_calls:
            name = tc.function.name
            args = parse_tool_args(tc.function.arguments)
            if args is None:
                result = compact({"ok": False, "error": "tool arguments are not valid JSON"})
            else:
                with console.status(f"[bold #00E5FF]⚡ {name} {args}", spinner="bouncingBall"):
                    result = runtime.execute(name, args)
            console.print(Text(f"  ⚡ {name} → {_trace_preview(result)}", style="dim"))
            messages.append({"role": "tool", "tool_call_id": tc.id, "content": result})

    console.print("[yellow]Reached the tool-call round limit; stopping this agent turn.[/yellow]")
    return messages


# ──────────────────────────────────────────────────────────────────────────────
# Jev — System One decision router (TypeSafe AI)
#
# Jev is not a text-generating LLM. It takes a state (symptom + evidence) and a
# typed question, and returns a structured decision with calibrated
# probabilities. RoboDiag uses Jev as the "System 1" router that decides which
# deterministic tool to run next; once Jev says "finalize", the collected
# evidence is handed to the LLM (System 2) for the written diagnosis.
#
#   Jev decides what to investigate.
#   Deterministic tools decide what is true.
#   The LLM explains what it means.
#   The Safety Gate decides what is allowed.
#
# API: POST https://api.typesafe.ai/v1/systemone  (Authorization: Bearer <key>)
# See https://docs.typesafe.ai/api
# ──────────────────────────────────────────────────────────────────────────────
# Topic names Jev is allowed to choose from when a snapshot/sample is needed.
_JEV_TOPIC_HINTS = (
    "joint", "imu", "battery", "diagnostic", "cmd_vel", "camera", "scan",
    "odom", "wheel", "velocity", "position", "status", "effort", "temp",
    "current", "voltage", "foot", "leg", "motor",
)
_JEV_MAX_TOPIC_OPTIONS = 24
_JEV_MAX_ROUNDS = 10
_EXPLAINER_EVIDENCE_CHARS = 3000

# Deterministic gates around Jev's routing proposals (see run_jev_diagnosis).
# finalize is withheld until this many *successful* calls have been collected,
# and until every required-evidence group (a deterministic test and a live
# measurement; see robodiag_jev.DIAGNOSTIC_REQUIRED_EVIDENCE) has been tried.
_JEV_MIN_EVIDENCE_ITEMS = 3
_JEV_MAX_CALLS_PER_TOOL = 3   # per-tool budget inside one diagnosis
_JEV_NONE_TOPIC = "none_of_the_above"  # always offered so Jev is never forced into a bad topic

# After the explainer drafts a diagnosis, it may still list points it could not
# verify. The verification planner turns those points into read-only tool calls,
# the harness executes them, and the explainer runs again with the new evidence.
_JEV_MAX_VERIFY_ROUNDS = 2

def _resolve_jev_settings(
    api_key_override: str | None = None,
    base_url_override: str | None = None,
    model_override: str | None = None,
) -> tuple[str, str, str]:
    """Resolve Jev settings with the same precedence as the LLM settings:
    CLI flag > environment variable > ~/.robodiag.env > built-in default."""
    env_file = load_env(Path.home() / ".robodiag.env")
    api_key = api_key_override or _resolve_env(_JEV_API_KEY_ENV, env_file)
    base_url = base_url_override or _resolve_env(_JEV_BASE_URL_ENV, env_file, TYPESAFE_DEFAULT_BASE_URL)
    model = model_override or _resolve_env(_JEV_MODEL_ENV, env_file, TYPESAFE_DEFAULT_MODEL)
    return api_key, base_url, model


def build_jev_router(
    api_key_override: str | None = None,
    base_url_override: str | None = None,
    model_override: str | None = None,
) -> tuple[JevRouter | None, str]:
    api_key, base_url, model = _resolve_jev_settings(api_key_override, base_url_override, model_override)
    if not api_key or "your-api-key" in api_key:
        return None, model
    try:
        return JevRouter(JevClient(api_key=api_key, base_url=base_url, model=model), TEST_CATALOG), model
    except Exception as exc:  # noqa: BLE001
        console.print(f"[yellow]Jev router initialization failed; disabled: {type(exc).__name__}: {exc}[/yellow]")
        return None, model


def build_request_router(
    api_key_override: str | None = None,
    base_url_override: str | None = None,
    model_override: str | None = None,
) -> tuple[RequestRouter | None, str]:
    api_key, base_url, model = _resolve_jev_settings(api_key_override, base_url_override, model_override)
    if not api_key or "your-api-key" in api_key:
        return None, model
    try:
        client = JevClient(api_key=api_key, base_url=base_url, model=model)
        router = RequestRouter(client, QUERY_CAPABILITIES, build_action_capabilities())
        return router, model
    except Exception as exc:  # noqa: BLE001
        console.print(f"[yellow]Request router initialization failed; disabled: {type(exc).__name__}: {exc}[/yellow]")
        return None, model


EXPLAINER_SYSTEM_PROMPT = f"""You are the RoboDiag ROS 2 Diagnostic Agent v{VERSION} explainer (System 2).

The evidence-gathering phase is complete. You receive the operator's symptom
and the structured results already collected by deterministic tools. Do not
request more tools.

Write a short, decisive diagnosis. Keep it under about 250 words and do not
repeat the same fact in more than one section. Use this exact structure:

**Verdict** — one sentence: what is confirmed and how serious it is.
**Confirmed** — only findings established by a deterministic test or a measured
  value, each attributed to its source (test id or topic). If none, write
  "None confirmed."
**Assessment** — at most 4 bullets, separating what was measured from what is
  inferred and marking inference as such.
**Suspected causes** — a short ranked list, each labeled "suspected" or
  "likely". Never claim a "root cause" unless a deterministic test confirmed it.
**Still unverified** — only checks the harness did not run or could not run. If
  the collected evidence is sufficient, write "None — evidence is sufficient."

Rules:
- Never invent evidence that is not in the provided records.
- If a check's result is already in the evidence, report the result; do not
  present that check as a recommendation for the operator to run.
- NOT_SUPPORTED means the robot does not declare the capability. SKIP and
  INCONCLUSIVE are not evidence of health. Command silence alone cannot prove rest.
- Reply in the same language as the operator's symptom; if it is unclear, reply
  in English.
"""


VERIFY_PLANNER_SYSTEM_PROMPT = f"""You are the RoboDiag verification planner.

A diagnosis has been drafted, but the evidence may still leave some suspected
causes unconfirmed. Propose at most {VERIFY_MAX_CHECKS_PER_ROUND} read-only
tool calls that would confirm or rule out those points.

Allowed tools (exact names and argument shapes):
- inspect_graph {{}}
- get_diagnostics {{"include_ok": false}}
- inspect_ros2_control {{}}
- get_topic_snapshot {{"topic": "/absolute/topic"}}
- sample_topic {{"topic": "/absolute/topic", "duration_s": 3, "rate_hz": 5}}
- list_tests {{}}
- run_test {{"test_id": "<id from the provided catalog>"}}
- query_history {{"limit": 10}}
- check_motion_safety {{}}

Rules:
- Only propose checks that are not already in the provided evidence.
- Prefer sampling or snapshotting the specific topics named by the draft.
- Never propose emergency_stop or any motion/write action.
- If nothing useful can be measured with these tools, return an empty list.

Reply with strict JSON only, no prose and no code fences:
{{"checks": [{{"tool": "sample_topic", "args": {{"topic": "/imu/data"}}}}]}}
"""


def plan_verification_with_llm(
    client: Any,
    model: str,
    state: DiagnosticState,
    diagnosis: str,
    lang: str = "en",
) -> list[Any]:
    """Ask the explainer's model which read-only checks would close the gaps.

    The reply is treated as an untrusted proposal: it is only a list of names
    and arguments, and every entry is re-validated against the deterministic
    allowlist before it can execute (see validated_verification_checks).
    """
    payload = {
        "symptom": state.symptom,
        "draft_diagnosis": diagnosis,
        "checks_already_attempted": [
            {"tool": tc.tool, "args": tc.args} for tc in state.tool_calls
        ],
        "test_catalog": {
            tid: {"name": spec["name"], "description": spec["description"]}
            for tid, spec in TEST_CATALOG.items()
            if not spec.get("writes")
        },
    }
    user = json.dumps(payload, ensure_ascii=False, default=str)
    with console.status("[bold #7C4DFF]Checking what still needs verification…", spinner="dots"):
        resp = client.chat.completions.create(
            model=model,
            messages=[
                {"role": "system", "content": VERIFY_PLANNER_SYSTEM_PROMPT},
                {"role": "user", "content": user},
            ],
            temperature=0.0,
        )
    return parse_verification_plan(resp.choices[0].message.content or "")


def _known_topic_names(node: Any) -> set[str]:
    try:
        graph = node.inspect_graph()
    except Exception:  # noqa: BLE001 - absence of a graph must not abort diagnosis
        return set()
    return {t.get("name") for t in graph.get("topics", []) if t.get("name")}


def explain_with_llm(client: Any, model: str, state: DiagnosticState, lang: str = "en") -> str:
    payload = {
        "symptom": state.symptom,
        "language": lang,
        "tool_calls": [
            {"tool": tc.tool, "args": tc.args, "result": tc.result[:_EXPLAINER_EVIDENCE_CHARS]}
            for tc in state.tool_calls
        ],
        "test_results": [tr.as_dict() for tr in state.test_results],
        "graph_summary": state.graph_summary,
    }
    user = (
        "Diagnose the following. The symptom and the collected evidence are "
        "provided as JSON below.\n\n"
        f"Reply in the same language as the operator's symptom (detected: "
        f"{LANGUAGE_NAMES.get(lang, 'English')}). If the language is unclear, "
        "reply in English.\n\n"
        + json.dumps(payload, ensure_ascii=False, default=str)
    )
    with console.status("[bold #7C4DFF]Writing diagnosis…", spinner="dots"):
        resp = client.chat.completions.create(
            model=model,
            messages=[
                {"role": "system", "content": EXPLAINER_SYSTEM_PROMPT},
                {"role": "user", "content": user},
            ],
            temperature=0.3,
        )
    return resp.choices[0].message.content or ""


def _print_jev_decision(label: str, decision: JevDecision) -> None:
    console.print(
        Text(f"  🧠 Jev {label}: ", style="bold #B388FF")
        .append(decision.action, style="bold #00E5FF")
        .append(f"   (conf {decision.confidence:.2f} · {decision.model})", style="dim")
    )
    if VERBOSE:
        top = sorted(decision.probabilities.items(), key=lambda kv: kv[1], reverse=True)[:3]
        bits = " · ".join(f"{k} {v:.0%}" for k, v in top)
        console.print(Text(f"      {bits}", style="dim"))


def _safe_jev_decision(label: str, method: Any, *args: Any) -> JevDecision | None:
    try:
        return method(*args)
    except JevError as exc:
        console.print(f"[red]Jev {label} failed: {exc}[/red]")
        return None


_JEV_PREFERRED_TYPES = (
    "sensor_msgs/msg/JointState",
    "sensor_msgs/msg/Imu",
    "sensor_msgs/msg/BatteryState",
    "diagnostic_msgs/msg/DiagnosticArray",
    "geometry_msgs/msg/Twist",
    "geometry_msgs/msg/PoseStamped",
    "nav_msgs/msg/Odometry",
)


def _jev_topic_candidates(node: HarnessNode, state: DiagnosticState) -> list[str]:
    """Deterministic pre-filter before the Jev Choice.

    Jev only sees a shortlist (≤ _JEV_MAX_TOPIC_OPTIONS) that has already been
    ranked by deterministic rules: known diagnostic names, message type, symptom
    keyword overlap, and topics already sampled in the evidence. The caller
    always appends NONE_OF_THE_ABOVE so Jev is never forced to pick a bad topic.
    """
    graph = node.inspect_graph()
    state.graph_summary = graph.get("summary")
    rows = [
        (t.get("name", ""), t.get("types", []))
        for t in graph.get("topics", [])
        if t.get("name")
    ]
    symptom_tokens = set(re.findall(r"[a-z0-9_]+", state.symptom.lower()))
    already_sampled = {
        tc.args.get("topic")
        for tc in state.tool_calls
        if tc.tool in ("sample_topic", "get_topic_snapshot") and tc.args.get("topic")
    }

    def score(name: str, types: list[str]) -> int:
        low = name.lower()
        s = 0
        if any(hint in low for hint in _JEV_TOPIC_HINTS):
            s -= 4
        if any(t in _JEV_PREFERRED_TYPES for t in types):
            s -= 3
        s -= 2 * sum(1 for tok in symptom_tokens if tok in low)
        if name in already_sampled:
            s += 2  # deprioritize re-sampling the same topic
        return s

    rows.sort(key=lambda row: (score(row[0], row[1]), row[0]))
    return [name for name, _ in rows[:_JEV_MAX_TOPIC_OPTIONS]]


def _record_test_result(state: DiagnosticState, result: str) -> None:
    """Fold a run_test result into the diagnostic state as structured data."""
    try:
        data = json.loads(result)
    except (ValueError, TypeError):
        return
    if not isinstance(data, dict) or "test_id" not in data:
        return
    fields = {
        key: data.get(key)
        for key in ("test_id", "result", "summary", "evidence", "started_at", "duration_ms")
    }
    if fields["result"] is None:
        return
    fields["evidence"] = fields["evidence"] or []
    tr = TestResult(**fields)
    state.test_results.append(tr)
    for ev in tr.evidence:
        if isinstance(ev, dict):
            try:
                state.evidence.append(Evidence(**ev))
            except TypeError:
                pass


def _append_tool_result(
    state: DiagnosticState, tool: str, args: dict[str, Any], result: str
) -> None:
    """Record one executed tool call in the diagnostic state."""
    state.tool_calls.append(
        ToolCall(tool=tool, args=args, result=result, ok=_result_ok(result))
    )
    if tool == "run_test":
        _record_test_result(state, result)


def _counts_from_state(state: DiagnosticState) -> tuple[set[tuple[str, str]], dict[str, int]]:
    seen: set[tuple[str, str]] = set()
    tool_counts: dict[str, int] = {}
    for tc in state.tool_calls:
        seen.add((tc.tool, json.dumps(tc.args, sort_keys=True, default=str)))
        tool_counts[tc.tool] = tool_counts.get(tc.tool, 0) + 1
    return seen, tool_counts


def run_verification(
    runtime: AgentRuntime,
    llm_client: Any,
    model: str,
    state: DiagnosticState,
    explanation: str,
    lang: str = "en",
    rounds: int = _JEV_MAX_VERIFY_ROUNDS,
) -> tuple[str, bool]:
    """Run planner-driven verification rounds on an existing diagnosis.

    Returns ``(explanation, more_possible)``. ``more_possible`` is True when a
    full round of checks ran, so the planner may have further checks to propose;
    it is False when the planner returned no new measurable checks, meaning the
    remaining items cannot be resolved with the available read-only tools.
    """
    seen, tool_counts = _counts_from_state(state)
    more_possible = False
    for _ in range(max(0, rounds)):
        known_topics = _known_topic_names(runtime.node)
        try:
            proposals = plan_verification_with_llm(llm_client, model, state, explanation, lang)
        except Exception as exc:  # noqa: BLE001 - planning is optional, never fatal
            console.print(f"[yellow]Verification planning skipped: {type(exc).__name__}: {exc}[/yellow]")
            return explanation, False
        checks = validated_verification_checks(proposals, state.tool_calls, TEST_CATALOG, known_topics)
        if not checks:
            return explanation, False
        console.print(
            Panel(
                Text(
                    f"Verification: running {len(checks)} additional read-only check(s)",
                    style="bold #B388FF",
                ),
                border_style="#B388FF",
                title="Follow-up verification",
            )
        )
        ran_any = False
        for tool, args in checks:
            key = (tool, json.dumps(args, sort_keys=True, default=str))
            if key in seen or tool_counts.get(tool, 0) >= _JEV_MAX_CALLS_PER_TOOL:
                continue
            seen.add(key)
            tool_counts[tool] = tool_counts.get(tool, 0) + 1
            with console.status(f"[bold #00E5FF]⚡ {tool} {args}", spinner="bouncingBall"):
                result = runtime.execute(tool, args)
            console.print(Text(f"  ⚡ {tool} → {_trace_preview(result)}", style="dim"))
            _append_tool_result(state, tool, args, result)
            ran_any = True
        if not ran_any:
            return explanation, False
        explanation = explain_with_llm(llm_client, model, state, lang)
        more_possible = True
    return explanation, more_possible


def _print_diagnosis(explanation: str) -> None:
    console.print(
        Panel(
            Markdown(explanation or "(empty)"),
            border_style="#7C4DFF",
            title=f"[bold]🩺 RoboDiag ROS 2 v{VERSION}[/bold]",
        )
    )


def run_jev_diagnosis(
    runtime: AgentRuntime,
    router: JevRouter,
    llm_client: Any,
    model: str,
    symptom: str,
    lang: str = "en",
) -> tuple[DiagnosticState, str, bool]:
    """System 1 routing loop with deterministic gates.

    Jev proposes the next action (and whether to finalize), but deterministic
    code decides what is allowed:

    - finalize is withheld until ≥ _JEV_MIN_EVIDENCE_ITEMS successful tool calls;
    - finalize is withheld until every required-evidence group has been tried
      (a deterministic test and a live measurement), so the explainer reports
      measured results instead of asking the operator to run them;
    - if Jev tries to finalize early, the harness runs the required check itself;
    - an exact (tool, canonical args) repeat is excluded so Jev picks another tool;
    - each tool has a per-tool call budget; an exhausted tool is excluded, not fatal;
    - the whole loop is bounded by _JEV_MAX_ROUNDS.

    All state lives in a DiagnosticState, so the loop itself does not care which
    router produced each decision.
    """
    state = DiagnosticState(symptom=symptom)
    seen: set[tuple[str, str]] = set()
    tool_counts: dict[str, int] = {}
    exhausted: set[str] = set()  # tools whose budget is spent or whose exact call repeated
    relaxed: set[tuple[str, ...]] = set()  # required groups that cannot be collected
    topic_candidates: list[str] | None = None
    finalized = False

    def record(action: str, args: dict[str, Any], result: str) -> None:
        console.print(Text(f"  ⚡ {action} → {_trace_preview(result)}", style="dim"))
        _append_tool_result(state, action, args, result)

    def forced_args(action: str) -> dict[str, Any] | None:
        """Deterministic arguments for a required check Jev did not choose."""
        nonlocal topic_candidates
        if action == "run_test":
            test_id = "system_health" if "system_health" in TEST_CATALOG else "graph_health"
            return {"test_id": test_id}
        if action in ("sample_topic", "get_topic_snapshot"):
            if topic_candidates is None:
                topic_candidates = _jev_topic_candidates(runtime.node, state)
            if not topic_candidates:
                return None
            topic = topic_candidates[0]
            if action == "sample_topic":
                return {"topic": topic, "duration_s": 3.0, "rate_hz": 5.0}
            return {"topic": topic}
        return None

    def run_forced_required_check() -> bool:
        """Run one unmet required check without asking Jev, so the diagnosis is
        grounded in a deterministic test and a live measurement rather than in
        hypotheses the operator is asked to verify. Returns True if one ran.
        """
        for group in unmet_evidence_requirements(state.tool_calls):
            if group in relaxed:
                continue
            for tool in group:
                if tool in exhausted or tool_counts.get(tool, 0) >= _JEV_MAX_CALLS_PER_TOOL:
                    continue
                args = forced_args(tool)
                if args is None:
                    relaxed.add(group)
                    continue
                key = (tool, json.dumps(args, sort_keys=True, default=str))
                if key in seen:
                    continue
                seen.add(key)
                tool_counts[tool] = tool_counts.get(tool, 0) + 1
                console.print(Text(f"  ↳ running required check: {tool} {args}", style="dim"))
                with console.status(f"[bold #00E5FF]⚡ {tool} {args}", spinner="bouncingBall"):
                    result = runtime.execute(tool, args)
                record(tool, args, result)
                return True
        return False

    for _round in range(_JEV_MAX_ROUNDS):
        state.step = _round + 1
        meaningful_calls = sum(1 for tc in state.tool_calls if tc.ok)
        unmet = [
            group
            for group in unmet_evidence_requirements(state.tool_calls)
            if group not in relaxed
        ]
        allow_finalize = meaningful_calls >= _JEV_MIN_EVIDENCE_ITEMS and not unmet
        if not allow_finalize:
            missing = ", ".join(group[0] for group in unmet) if unmet else (
                f"≥{_JEV_MIN_EVIDENCE_ITEMS} successful calls"
            )
            console.print(Text(f"  🔒 finalize gated: still need {missing}", style="dim"))

        # On the last round, stop waiting for Jev and collect the required
        # evidence deterministically so the explainer always has something solid.
        if not allow_finalize and _round == _JEV_MAX_ROUNDS - 1:
            if run_forced_required_check():
                continue
            relaxed.update(unmet)

        available = {a for a in JEV_ACTIONS if a != "finalize" and a not in exhausted}
        if not available:
            if allow_finalize:
                console.print("[yellow]All evidence tools are exhausted; finalizing.[/yellow]")
            else:
                console.print("[yellow]All evidence tools are exhausted; finalizing with the available evidence.[/yellow]")
                relaxed.update(unmet)
            finalized = True
            break

        required_tools = [group[0] for group in unmet]
        decision = _safe_jev_decision(
            "next-action", router.next_action, state, allow_finalize, exhausted, required_tools
        )
        if decision is None:
            break
        action = decision.action
        _print_jev_decision("next action", decision)

        if action == "finalize":
            # Deterministic gate: Jev may want to stop, but the harness still
            # runs any required check it has not collected yet. Once every
            # required group has been tried, finalize is accepted even if the
            # soft evidence target was not reached (there is nothing left to
            # force, so looping would only spin).
            if unmet:
                console.print("[yellow]Jev proposed finalize too early; running the required check instead.[/yellow]")
                if not run_forced_required_check():
                    relaxed.update(unmet)
                continue
            finalized = True
            break
        if action not in JEV_ACTIONS:
            # Whitelist guard: Jev can never reach a tool outside JEV_ACTIONS.
            console.print(f"[yellow]Jev suggested {action!r}, which is not a routable tool; skipping.[/yellow]")
            continue
        if action in exhausted:
            # Defensive: exhausted tools are removed from Jev's criteria, so this
            # should not happen; exclude it again and ask Jev to choose another.
            console.print(f"[yellow]Jev suggested exhausted tool {action!r}; excluding it and retrying.[/yellow]")
            exhausted.add(action)
            continue

        args: dict[str, Any] = {}
        if action == "run_test":
            sub = _safe_jev_decision("test", router.choose_test_id, state)
            if sub is None:
                break
            _print_jev_decision("test", sub)
            if sub.action not in TEST_CATALOG or TEST_CATALOG[sub.action].get("writes"):
                console.print(f"[yellow]Jev suggested test {sub.action!r}, which is not read-only; skipping.[/yellow]")
                continue
            args = {"test_id": sub.action}
        elif action in ("sample_topic", "get_topic_snapshot"):
            if topic_candidates is None:
                topic_candidates = _jev_topic_candidates(runtime.node, state)
            if not topic_candidates:
                console.print("[yellow]No topics discovered to sample; recording as unavailable evidence.[/yellow]")
                result = compact({"ok": False, "error": "no topics discovered"})
                state.tool_calls.append(ToolCall(tool=action, args={}, result=result, ok=False))
                tool_counts[action] = tool_counts.get(action, 0) + 1
                continue
            sub = _safe_jev_decision(
                "topic",
                router.choose_topic,
                state,
                topic_candidates,
                {_JEV_NONE_TOPIC: "None of these topics is the right one to sample next."},
            )
            if sub is None:
                break
            _print_jev_decision("topic", sub)
            if sub.action == _JEV_NONE_TOPIC:
                console.print("[yellow]Jev declined all candidate topics; recording as unavailable evidence.[/yellow]")
                result = compact({"ok": False, "error": "no relevant topic among candidates"})
                state.tool_calls.append(ToolCall(tool=action, args={}, result=result, ok=False))
                tool_counts[action] = tool_counts.get(action, 0) + 1
                continue
            args = {"topic": sub.action}

        key = (action, json.dumps(args, sort_keys=True, default=str))
        if key in seen:
            console.print(f"[yellow]Jev repeated the exact call {action} {args}; excluding {action} so Jev picks another tool.[/yellow]")
            exhausted.add(action)
            continue
        if tool_counts.get(action, 0) >= _JEV_MAX_CALLS_PER_TOOL:
            console.print(f"[yellow]Tool {action} reached its per-tool budget ({_JEV_MAX_CALLS_PER_TOOL}); excluding it so Jev picks another tool.[/yellow]")
            exhausted.add(action)
            continue
        seen.add(key)
        tool_counts[action] = tool_counts.get(action, 0) + 1

        with console.status(f"[bold #00E5FF]⚡ {action} {args}", spinner="bouncingBall"):
            result = runtime.execute(action, args)
        record(action, args, result)

    if not state.tool_calls and not finalized:
        console.print("[yellow]No evidence was collected; nothing to explain.[/yellow]")
        return state, "", False

    tests_run = len(state.test_results)
    console.print(
        Panel(
            Text(
                f"Evidence collection complete ({len(state.tool_calls)} tool call(s), "
                f"{tests_run} deterministic test(s)) — writing diagnosis",
                style="bold #B388FF",
            ),
            border_style="#B388FF",
            title="System 1 → System 2",
        )
    )
    explanation = explain_with_llm(llm_client, model, state, lang)
    explanation, more_possible = run_verification(
        runtime, llm_client, model, state, explanation, lang, _JEV_MAX_VERIFY_ROUNDS
    )
    _print_diagnosis(explanation)
    return state, explanation, more_possible


# ──────────────────────────────────────────────────────────────────────────────
# QUERY / ACTION / CHAT handlers
#
# QUERY: resolve capability → one minimal deterministic tool call → concise
# text. These paths deliberately never call run_jev_diagnosis() or the LLM
# explainer, so a simple question stays cheap and fast.
# ──────────────────────────────────────────────────────────────────────────────
_LANG: dict[str, dict[str, str]] = {
    "en": {
        "battery_full": "Battery: {pct} ({v} V)",
        "battery_pct": "Battery: {pct}",
        "battery_v": "Battery voltage: {v} V",
        "battery_unavailable": "Battery: unavailable (no BatteryState received)",
        "battery_not_supported": "Battery telemetry is not supported by the {robot} RDCD.",
        "diag_no_data": "No /diagnostics data received.",
        "diag_errors": "{n} ERROR/STALE status(es):",
        "diag_warns": "{n} WARN status(es):",
        "diag_no_errors": "No ERROR statuses reported.",
        "graph_summary": "ROS graph: {n} nodes · {t} topics · {s} services",
        "nodes_header": "{n} node(s):",
        "no_nodes": "No nodes discovered.",
        "topics_header": "{n} topic(s):",
        "topics_filtered_header": "{n} topic(s) related to {kw}:",
        "no_topics_match": "No topics related to {kw} were found.",
        "no_topics": "No topics discovered.",
        "services_header": "{n} service(s):",
        "no_services": "No services discovered.",
        "more": "… and {n} more",
        "controllers_header": "Controllers:",
        "no_controllers": "No controllers reported.",
        "ros2_control_unavailable": "ros2_control unavailable",
        "joints_header": "Latest /joint_states ({n} joints):",
        "joints_no_data": "No /joint_states data received.",
        "joints_no_named": "JointState received but no named joints found.",
        "joint_pos": "{name}: {pos} rad",
        "joint_pos_unavailable": "{name}: position unavailable",
        "js_rate": "{topic}: {rate} Hz\nReceived: {n} over {d} s",
        "js_rate_fail": "Joint-state sampling failed",
        "history_latest": "Latest {test_id}: {result}",
        "history_run": "Run: {time}",
        "history_summary": "Summary: {summary}",
        "no_history": "No test history yet.",
        "safety_allow": "Safety Gate: ALLOW motion (diagnostics, battery and joint states are fresh).",
        "safety_deny": "Safety Gate: DENY motion",
        "prompt_which_topic": "Which topic? Include a topic such as /joint_states in the question.",
        "chat_fallback": "I can answer robot questions and run diagnostics. Try asking about the battery, topics, controllers, or a symptom you're seeing.",
    },
    "zh": {
        "battery_full": "电量：{pct}（{v} V）",
        "battery_pct": "电量：{pct}",
        "battery_v": "电池电压：{v} V",
        "battery_unavailable": "电量：不可用（未收到 BatteryState）",
        "battery_not_supported": "{robot} 的 RDCD 不支持电量遥测。",
        "diag_no_data": "未收到 /diagnostics 数据。",
        "diag_errors": "{n} 个 ERROR/STALE 状态：",
        "diag_warns": "{n} 个 WARN 状态：",
        "diag_no_errors": "未报告 ERROR 状态。",
        "graph_summary": "ROS 图：{n} 个节点 · {t} 个话题 · {s} 个服务",
        "nodes_header": "{n} 个节点：",
        "no_nodes": "未发现节点。",
        "topics_header": "{n} 个话题：",
        "topics_filtered_header": "{n} 个与 {kw} 相关的话题：",
        "no_topics_match": "没有找到与 {kw} 相关的话题。",
        "no_topics": "未发现话题。",
        "services_header": "{n} 个服务：",
        "no_services": "未发现服务。",
        "more": "… 还有 {n} 个",
        "controllers_header": "控制器：",
        "no_controllers": "未报告控制器。",
        "ros2_control_unavailable": "ros2_control 不可用",
        "joints_header": "最新 /joint_states（{n} 个关节）：",
        "joints_no_data": "未收到 /joint_states 数据。",
        "joints_no_named": "已收到 JointState，但未发现具名关节。",
        "joint_pos": "{name}：{pos} rad",
        "joint_pos_unavailable": "{name}：位置不可用",
        "js_rate": "{topic}：{rate} Hz\n接收：{n}，{d} 秒",
        "js_rate_fail": "关节状态采样失败",
        "history_latest": "最新 {test_id}：{result}",
        "history_run": "运行时间：{time}",
        "history_summary": "摘要：{summary}",
        "no_history": "暂无测试历史。",
        "safety_allow": "安全门：允许运动（诊断、电量与关节状态均新鲜）。",
        "safety_deny": "安全门：禁止运动",
        "prompt_which_topic": "请指定话题，例如 /joint_states。",
        "chat_fallback": "我可以回答机器人相关问题并运行诊断。你可以询问电量、话题、控制器，或描述你看到的问题。",
    },
}


def _t(lang: str, key: str, **kwargs: Any) -> str:
    table = _LANG.get(lang) or _LANG["en"]
    template = table.get(key) or _LANG["en"].get(key) or key
    try:
        return template.format(**kwargs)
    except (KeyError, IndexError, ValueError):
        return template


def _fmt_battery(state: dict[str, Any], lang: str = "en") -> str:
    if state.get("not_supported"):
        return _t(lang, "battery_not_supported", robot=state.get("robot", ""))
    pct = state.get("percentage")
    voltage = state.get("voltage")
    if pct is not None and voltage is not None:
        return _t(lang, "battery_full", pct=f"{pct:.0%}", v=f"{voltage:.1f}")
    if pct is not None:
        return _t(lang, "battery_pct", pct=f"{pct:.0%}")
    if voltage is not None:
        return _t(lang, "battery_v", v=f"{voltage:.1f}")
    return _t(lang, "battery_unavailable")


def _fmt_diagnostics(d: dict[str, Any], lang: str = "en") -> str:
    if not d.get("available"):
        return _t(lang, "diag_no_data")
    errors = [x for x in d.get("statuses", []) if x["level"] >= DIAG_ERROR]
    warns = [x for x in d.get("statuses", []) if x["level"] == DIAG_WARN]
    lines: list[str] = []
    if errors:
        lines.append(_t(lang, "diag_errors", n=len(errors)))
        for x in errors[:5]:
            lines.append(f"- {x['name']}: {x.get('message') or ''}")
        if warns:
            lines.append(_t(lang, "diag_warns", n=len(warns)))
            for x in warns[:5]:
                lines.append(f"- {x['name']}: {x.get('message') or ''}")
    elif warns:
        lines.append(_t(lang, "diag_no_errors"))
        lines.append(_t(lang, "diag_warns", n=len(warns)))
        for x in warns[:5]:
            lines.append(f"- {x['name']}: {x.get('message') or ''}")
    else:
        lines.append(_t(lang, "diag_no_errors"))
    return "\n".join(lines)


def _fmt_graph(g: dict[str, Any], lang: str = "en") -> str:
    s = g.get("summary", {})
    return _t(
        lang,
        "graph_summary",
        n=s.get("nodes", 0),
        t=s.get("topics", 0),
        s=s.get("services", 0),
    )


def _fmt_nodes(g: dict[str, Any], lang: str = "en") -> str:
    names = [x["name"] for x in g.get("nodes", [])]
    if not names:
        return _t(lang, "no_nodes")
    out = _t(lang, "nodes_header", n=len(names))
    for n in names[:25]:
        out += f"\n- {n}"
    if len(names) > 25:
        out += f"\n- {_t(lang, 'more', n=len(names) - 25)}"
    return out


def _fmt_topics(
    g: dict[str, Any], lang: str = "en", alias: SensorAlias | None = None, rdcd: Any = None
) -> str:
    rows = g.get("topics", [])
    if not rows:
        return _t(lang, "no_topics")
    if alias is not None:
        rows = topics_for_alias(alias, rows, rdcd)
        if not rows:
            return _t(lang, "no_topics_match", kw=alias.label)
        out = _t(lang, "topics_filtered_header", n=len(rows), kw=alias.label)
    else:
        out = _t(lang, "topics_header", n=len(rows))
    for t in rows[:25]:
        # Escape: rich would otherwise swallow "[sensor_msgs/msg/Imu]" as markup.
        out += f"\n- {t['name']} \\[{', '.join(t.get('types', []))}]"
    if len(rows) > 25:
        out += f"\n- {_t(lang, 'more', n=len(rows) - 25)}"
    return out


def _fmt_services(g: dict[str, Any], lang: str = "en") -> str:
    rows = g.get("services", [])
    if not rows:
        return _t(lang, "no_services")
    out = _t(lang, "services_header", n=len(rows))
    for t in rows[:25]:
        out += f"\n- {t['name']} [{', '.join(t.get('types', []))}]"
    if len(rows) > 25:
        out += f"\n- {_t(lang, 'more', n=len(rows) - 25)}"
    return out


def _fmt_controllers(c: dict[str, Any], lang: str = "en") -> str:
    if not c.get("available"):
        return c.get("error") or _t(lang, "ros2_control_unavailable")
    controllers = (((c.get("controllers") or {}).get("data") or {}).get("controller") or [])
    if not controllers:
        return _t(lang, "no_controllers")
    out = _t(lang, "controllers_header")
    for x in controllers[:25]:
        out += f"\n- {x.get('name')} [{x.get('state', 'unknown')}]"
    return out


def _fmt_joint_states(js: dict[str, Any], lang: str = "en") -> str:
    if not js.get("available"):
        return _t(lang, "joints_no_data")
    msg = js.get("message") or {}
    joints = msg.get("_joints") or {}
    if not joints:
        return _t(lang, "joints_no_named")
    out = _t(lang, "joints_header", n=len(joints))
    for name, v in joints.items():
        pos = v.get("position")
        if pos is not None:
            out += f"\n- {_t(lang, 'joint_pos', name=name, pos=f'{pos:.3f}')}"
        else:
            out += f"\n- {_t(lang, 'joint_pos_unavailable', name=name)}"
    return out


def _fmt_joint_state_rate(s: dict[str, Any], lang: str = "en") -> str:
    if not s.get("ok"):
        return s.get("error") or _t(lang, "js_rate_fail")
    return _t(
        lang,
        "js_rate",
        topic=s["topic"],
        rate=f"{s['received_rate_hz']:.1f}",
        n=s["received"],
        d=f"{s.get('duration_s', 0):.1f}",
    )


def _fmt_history(rows: list[dict[str, Any]], lang: str = "en") -> str:
    if not rows:
        return _t(lang, "no_history")
    latest = rows[0]
    lines = [_t(lang, "history_latest", test_id=latest["test_id"], result=latest["result"])]
    lines.append(_t(lang, "history_run", time=latest["started_at"]))
    lines.append(_t(lang, "history_summary", summary=latest["summary"]))
    return "\n".join(lines)


def _fmt_safety(s: dict[str, Any], lang: str = "en") -> str:
    if s.get("allow"):
        return _t(lang, "safety_allow")
    lines = [_t(lang, "safety_deny")]
    for c in [c for c in s.get("checks", []) if not c.get("ok")][:8]:
        lines.append(f"- {c.get('check')}: {c.get('reason', 'failed')}")
    return "\n".join(lines)


def handle_query(
    route: RequestRoute,
    text: str,
    node: HarnessNode,
    history_store: HistoryStore,
    gate: SafetyGate,
    lang: str = "en",
    runner: TestRunner | None = None,
) -> bool:
    """Handle a QUERY route with one minimal deterministic tool call.

    Returns True when handled; False when the caller should fall back (for
    example, an unknown capability string).
    """
    capability = refine_query_capability(route.capability, text)
    if capability not in QUERY_CAPABILITIES:
        return False
    spec = QUERY_CAPABILITIES[capability]
    tool = spec.tool

    if tool == "run_system_health":
        if runner is None:
            return False
        with console.status("[bold #00E5FF]Running system_health…[/bold #00E5FF]"):
            result = runner.run("system_health")
        if result.get("error"):
            console.print(f"[red]{result['error']}[/red]")
        else:
            print_test(result)
    elif tool == "battery_state":
        console.print(_fmt_battery(node.battery_state(), lang))
    elif tool == "get_diagnostics":
        console.print(_fmt_diagnostics(node.get_diagnostics(include_ok=False), lang))
    elif tool == "inspect_graph":
        g = node.inspect_graph()
        if capability == "nodes":
            console.print(_fmt_nodes(g, lang))
        elif capability == "topics":
            console.print(_fmt_topics(g, lang, match_sensor_alias(text), getattr(gate, "rdcd", None)))
        elif capability == "services":
            console.print(_fmt_services(g, lang))
        else:
            console.print(_fmt_graph(g, lang))
    elif tool == "inspect_ros2_control":
        console.print(_fmt_controllers(node.inspect_ros2_control(), lang))
    elif tool == "joint_state_cached":
        console.print(_fmt_joint_states(node.joint_state_cached(), lang))
    elif tool == "sample_topic":
        if capability == "joint_state_rate":
            spec = node.rdcd.get("joint_states") if node.rdcd else None
            topic = spec.topic if spec else "/joint_states"
            with console.status(f"[bold #00E5FF]Sampling {topic}…[/bold #00E5FF]"):
                s = node.sample_topic(topic, duration_s=2.0, rate_hz=50.0)
            console.print(_fmt_joint_state_rate(s, lang))
        else:  # topic_statistics
            topic = resolve_topic(text, node, getattr(gate, "rdcd", None))
            if not topic:
                console.print(f"[yellow]{_t(lang, 'prompt_which_topic')}[/yellow]")
                return True
            with console.status(f"[bold #00E5FF]Sampling {topic}…[/bold #00E5FF]"):
                s = node.sample_topic(topic)
            print_sample(s)
    elif tool == "topic_snapshot":
        topic = resolve_topic(text, node, getattr(gate, "rdcd", None))
        if not topic:
            console.print(f"[yellow]{_t(lang, 'prompt_which_topic')}[/yellow]")
            return True
        with console.status(f"[bold #00E5FF]Waiting for {topic}…[/bold #00E5FF]"):
            result = node.topic_snapshot(topic)
        console.print_json(json.dumps(result, ensure_ascii=False, default=str))
    elif tool == "query_history":
        console.print(_fmt_history(history_store.recent(10), lang))
    elif tool == "check_motion_safety":
        console.print(_fmt_safety(gate.check_for_motion(), lang))
    else:
        return False
    return True


def handle_action(
    route: RequestRoute,
    node: HarnessNode,
    runner: TestRunner,
) -> bool:
    """Execute an ACTION route under deterministic policy.

    Only read-only tests and the software emergency stop are supported today.
    The AI only names the action; deterministic code validates it against the
    registry and the read-only test catalog before anything runs.
    """
    action = route.capability or ""
    if action.startswith("run_test:"):
        test_id = action.split(":", 1)[1]
        if test_id not in TEST_CATALOG or TEST_CATALOG[test_id].get("writes"):
            console.print(f"[yellow]Action {action!r} is not a permitted read-only test.[/yellow]")
            return True
        with console.status(f"[bold #00E5FF]Running {test_id}…[/bold #00E5FF]"):
            result = runner.run(test_id)
        if result.get("error"):
            console.print(f"[red]{result['error']}[/red]")
        else:
            print_test(result)
        return True
    if action == "emergency_stop":
        result = node.emergency_stop()
        console.print_json(json.dumps(result, ensure_ascii=False, default=str))
        return True
    return False


def print_trend_alerts(history_store: HistoryStore, only_test: str | None = None) -> None:
    """Print degradation alerts from the stored history (optionally just for one test)."""
    alerts = analyze_trend(history_store.full(300))
    for a in alerts:
        if only_test is None or a["test_id"] == only_test:
            color = "red" if a["level"] == "FAIL" else "yellow"
            console.print(f"[{color}]⚠ trend: {escape(a['message'])}[/{color}]")


def show_host_resources(res: dict[str, Any], lang: str) -> None:
    zh = lang == "zh"
    lines = []
    if "cpu_percent" in res:
        la = res["load_avg"]
        lines.append(
            f"CPU {'占用' if zh else 'usage'}: {res['cpu_percent']}%  ·  "
            f"{'负载' if zh else 'load'} {la['1m']}/{la['5m']}/{la['15m']} "
            f"({res['cpu_cores']} {'核' if zh else 'cores'}, {res['load_per_core_1m']}/{'核' if zh else 'core'})"
        )
    if "memory" in res:
        m = res["memory"]
        lines.append(
            f"{'内存' if zh else 'Memory'}: {m['used_percent']}%  "
            f"({m['available_mb']} MB {'可用' if zh else 'available'} / {m['total_mb']} MB)"
        )
    if "temperature_c" in res:
        zones = res.get("temperatures_c", {})
        detail = "  (" + ", ".join(f"{k} {v}" for k, v in zones.items()) + ")" if len(zones) > 1 else ""
        lines.append(f"{'温度' if zh else 'Temperature'}: {res['temperature_c']} °C{detail}")
    for d in res.get("disk", []):
        lines.append(
            f"{'磁盘' if zh else 'Disk'} {d['path']}: {d['used_percent']}%  "
            f"({d['free_gb']} GB {'可用' if zh else 'free'} / {d['total_gb']} GB)"
        )
    if not lines:
        lines.append("Host resource info unavailable on this system.")
    lines.append(f"[dim]{'来源: 运行 harness 的主机 (/proc)' if zh else 'Source: host running harness (/proc)'}[/dim]")
    console.print("\n".join(lines))


def handle_chat(
    llm_client: Any | None,
    model: str,
    text: str,
    lang: str = "en",
    activity: list[str] | None = None,
) -> None:
    """Lightweight CHAT: no tools, no live telemetry. Uses the LLM only when available.

    Recent REPL command results are injected as context so a follow-up such as
    "then what does it mean?" can refer to the `/sample` or `/check` the
    operator just ran instead of asking them to repeat it.
    """
    if llm_client is None:
        console.print(_t(lang, "chat_fallback"))
        return
    language_hint = LANGUAGE_NAMES.get(lang)
    system = (
        f"You are RoboDiag ROS 2, a diagnostic agent that helps the operator "
        f"test and diagnose the robot (v{VERSION}). You can inspect the ROS 2 "
        "graph, /diagnostics, ros2_control, and topics such as battery, IMU and "
        "joint states, run read-only tests, and explain faults. "
        "This is a lightweight chat turn with no tools of its own. Do not invent "
        "or guess robot state; when a question needs data that is not already "
        "available, point the operator to the right command "
        "(e.g. /check, /diagnostics, /control, /topic <topic>, /run <test_id>) "
        "instead of making up values. "
        "Reply in the same language as the user; if the user's language is "
        "unclear, reply in English. Keep answers short and concrete."
        + _repl_context_block(activity or [])
    )
    if language_hint and lang != "en":
        system += f" The user's message appears to be in {language_hint}."
    with console.status("[bold #7C4DFF]Thinking…[/bold #7C4DFF]"):
        try:
            resp = llm_client.chat.completions.create(
                model=model,
                messages=[
                    {"role": "system", "content": system},
                    {"role": "user", "content": text},
                ],
                temperature=0.4,
            )
            content = resp.choices[0].message.content or ""
        except Exception as exc:  # noqa: BLE001
            console.print(f"[red]Chat failed: {type(exc).__name__}: {exc}[/red]")
            return
    console.print(content)


# ──────────────────────────────────────────────────────────────────────────────
# CLI rendering
# ──────────────────────────────────────────────────────────────────────────────
_HELP_COMMANDS: list[tuple[str, str]] = [
    ("/doctor", "Check ROS environment, discovery, message types and clock skew"),
    ("/graph", "ROS graph summary"),
    ("/diagnostics", "Standard /diagnostics status"),
    ("/control", "ros2_control status"),
    ("/check", "Composite read-only health check"),
    ("/healthcheck", "Run every diagnostic test and show a summary"),
    ("/topic <topic>", "Snapshot one message from a topic"),
    ("/sample <topic> [sec] [Hz]", "Sample a topic over time and compute statistics"),
    ("/tests", "Test catalog"),
    ("/run <test_id>", "Run a deterministic test"),
    ("/history [n]", "Recent n test runs"),
    ("/baseline [reset]", "Show (or clear) the rolling drift baseline"),
    ("/safety", "Show the motion Safety Gate"),
    ("/timeline [n]", "Recent /rosout log timeline (time-aligned)"),
    ("/trend", "Result trends and degradation alerts from history"),
    ("/report [md|html] [path]", "Export a diagnostic report (this session's results)"),
    ("/bag <path>", "Offline health check of a rosbag2 recording"),
    ("/profile", "List threshold profiles / show the active one"),
    ("/stop", "Software stop: zero cmd_vel + optional Trigger service"),
    ("/rdcd [robot|path|off]", "Show or switch the active RDCD"),
    ("/rdcd-guess [robot-id]", "Guess an RDCD from the live ROS graph"),
    ("/verify", "Continue the last diagnosis with more read-only checks"),
    ("/jev", "Show Jev (System 1) routing status"),
    ("/version", "Show version, source file and git commit in use"),
    ("/help", "Help"),
    ("/quit", "Quit"),
]


def _format_help_commands() -> str:
    # Pad on the plain text and escape afterwards, so "[n]" renders literally
    # and every description starts in the same column.
    width = max(len(cmd) for cmd, _ in _HELP_COMMANDS) + 2
    return "\n".join(f"  {escape(cmd)}{' ' * (width - len(cmd))}{desc}" for cmd, desc in _HELP_COMMANDS)


HELP = f"""[bold]RoboDiag ROS 2 Harness v{VERSION}[/bold]

{_format_help_commands()}

With Jev enabled, natural-language requests are routed by intent:
  QUERY     → one deterministic lookup → concise answer
  DIAGNOSIS → Jev evidence loop → LLM explanation
  ACTION    → deterministic read-only test / software stop
  CHAT      → lightweight reply (no tools)

Jev-assisted diagnosis requires JEV_API_KEY + an LLM key (LLM_API_KEY / OPENAI_API_KEY).
Simple queries and actions work with only JEV_API_KEY. With only an LLM key
set, the classic LLM function-calling agent is used.
"""

# Slash commands offered by the completion menu (name, description).
REPL_COMMANDS: list[tuple[str, str]] = [
    ("/doctor", "Check ROS environment and connectivity"),
    ("/help", "Show help"),
    ("/graph", "ROS graph summary"),
    ("/diagnostics", "Standard /diagnostics status"),
    ("/control", "ros2_control status"),
    ("/check", "Composite read-only health check"),
    ("/healthcheck", "Run all diagnostic tests (summary)"),
    ("/version", "Show version, source file and git commit in use"),
    ("/topic", "Snapshot one message from a topic"),
    ("/sample", "Sample a topic over a time window"),
    ("/tests", "Test catalog"),
    ("/run", "Run a deterministic test"),
    ("/history", "Recent test runs"),
    ("/trend", "Result trends and degradation alerts from history"),
    ("/report", "Export a Markdown/HTML diagnostic report: /report [md|html] [path]"),
    ("/bag", "Offline health check of a rosbag2 recording: /bag <path>"),
    ("/profile", "List threshold profiles / show the active one"),
    ("/baseline", "Show rolling drift baseline"),
    ("/safety", "Show the motion Safety Gate"),
    ("/timeline", "Recent /rosout log timeline"),
    ("/stop", "Software stop (zero cmd_vel + optional Trigger)"),
    ("/rdcd", "Show or switch the robot's diagnostic capabilities (RDCD)"),
    ("/rdcd-guess", "Guess an RDCD from the live ROS graph"),
    ("/verify", "Continue the last diagnosis with more read-only checks"),
    ("/jev", "Show Jev (System 1) routing status"),
    ("/quit", "Quit"),
]

if _HAVE_PROMPT_TOOLKIT:

    class SlashCommandCompleter(Completer):
        """Live dropdown for slash commands, topic names, test ids and RDCD ids."""

        def __init__(
            self,
            topic_provider: Callable[[], list[str]],
            test_provider: Callable[[], dict[str, Any]],
            rdcd_provider: Callable[[], list[str]],
        ) -> None:
            self._topic_provider = topic_provider
            self._test_provider = test_provider
            self._rdcd_provider = rdcd_provider

        def get_completions(self, document: Any, complete_event: Any):
            stripped = document.text_before_cursor.lstrip()
            if not stripped.startswith("/"):
                return

            trailing_space = stripped.endswith(" ")
            tokens = stripped.split()
            if not tokens:
                return
            command = tokens[0]

            # Completing the command name itself (e.g. typing "/" or "/gr").
            if len(tokens) == 1 and not trailing_space:
                fragment = command
                for name, description in REPL_COMMANDS:
                    if name.startswith(fragment):
                        yield Completion(
                            name,
                            start_position=-len(fragment),
                            display=name,
                            display_meta=description,
                        )
                return

            # Only the first argument is completed; anything past it is freeform.
            if (trailing_space and len(tokens) >= 2) or len(tokens) >= 3:
                return
            fragment = tokens[1] if len(tokens) >= 2 else ""

            if command in ("/topic", "/sample"):
                for topic in self._topic_provider():
                    if topic.startswith(fragment):
                        yield Completion(
                            topic,
                            start_position=-len(fragment),
                            display=topic,
                            display_meta="topic",
                        )
            elif command == "/run":
                for test_id, spec in self._test_provider().items():
                    if test_id.startswith(fragment):
                        yield Completion(
                            test_id,
                            start_position=-len(fragment),
                            display=test_id,
                            display_meta=str(spec.get("name", "")),
                        )
            elif command == "/rdcd":
                for choice in self._rdcd_provider():
                    if choice.startswith(fragment):
                        yield Completion(
                            choice,
                            start_position=-len(fragment),
                            display=choice,
                            display_meta="generic mode" if choice == "off" else "RDCD robot id",
                        )


def _make_prompt_session(node: HarnessNode) -> Any | None:
    """Create the interactive prompt with completion, or None for the fallback."""
    if not _HAVE_PROMPT_TOOLKIT or not sys.stdin.isatty():
        return None

    topic_cache: dict[str, Any] = {"at": 0.0, "items": []}

    def topic_provider() -> list[str]:
        now = time.monotonic()
        if now - topic_cache["at"] > 2.0:
            try:
                topic_cache["items"] = sorted(name for name, _ in node.get_topic_names_and_types())
            except Exception:
                pass
            topic_cache["at"] = now
        return topic_cache["items"]

    def rdcd_provider() -> list[str]:
        return ["off", *list_rdcd_ids()]

    try:
        return PromptSession(
            message=_ANSI("\n\x1b[1;38;5;45mrobodiag ❯ \x1b[0m"),
            completer=SlashCommandCompleter(topic_provider, lambda: TEST_CATALOG, rdcd_provider),
            complete_while_typing=True,
            history=FileHistory(str(Path.home() / ".robodiag_ros2_history")),
            auto_suggest=AutoSuggestFromHistory(),
        )
    except Exception:
        return None


def print_graph(g: dict[str, Any]) -> None:
    s = g.get("summary", {})
    table = Table(title="ROS 2 Graph", border_style="#00E5FF")
    table.add_column("Metric")
    table.add_column("Value", justify="right")
    table.add_row("Nodes", str(s.get("nodes", 0)))
    table.add_row("Topics", str(s.get("topics", 0)))
    table.add_row("Services", str(s.get("services", 0)))
    console.print(table)

    important = [
        x for x in g.get("topics", [])
        if any(k in x["name"].lower() for k in ("joint", "imu", "battery", "diagnostic", "cmd_vel", "camera", "scan"))
    ][:30]
    if important:
        t = Table(title="Relevant Topics", border_style="#7C4DFF")
        t.add_column("Topic")
        t.add_column("Type(s)")
        for row in important:
            t.add_row(row["name"], ", ".join(row["types"]))
        console.print(t)


def print_diagnostics(d: dict[str, Any]) -> None:
    if not d.get("available"):
        console.print("[yellow]No standard /diagnostics data received yet.[/yellow]")
        return
    t = Table(title=f"/diagnostics · overall={d.get('overall')}", border_style="#00E5FF")
    for c in ("Level", "Name", "Message", "Age"):
        t.add_column(c, overflow="fold")
    colors = {"OK": "green", "WARN": "yellow", "ERROR": "red", "STALE": "red"}
    for row in d.get("statuses", []):
        level = row["level_name"]
        t.add_row(
            f"[{colors.get(level, 'white')}]{level}[/]",
            row["name"],
            row.get("message", ""),
            f"{row.get('age_s', '?')}s",
        )
    console.print(t)


RESULT_COLORS = {"PASS": "green", "WARN": "yellow", "FAIL": "red", "SKIP": "cyan",
                 "INCONCLUSIVE": "cyan", "NOT_SUPPORTED": "dim"}
EXIT_CODES = {"PASS": 0, "WARN": 1, "FAIL": 3, "INCONCLUSIVE": 4}


def doctor(node: HarnessNode) -> list[tuple[str, str, str]]:
    from rclpy.utilities import get_rmw_implementation_identifier

    graph = node.inspect_graph()
    summary = graph["summary"]
    topics = {t["name"]: t["types"] for t in graph["topics"]}
    peers = max(0, summary["nodes"] - 1)
    rows = [
        ("ROS distribution", "INFO", os.environ.get("ROS_DISTRO", "not set")),
        ("Python", "INFO", sys.version.split()[0]),
        ("ROS_DOMAIN_ID", "INFO", str(node.context.get_domain_id())),
        ("RMW", "INFO", get_rmw_implementation_identifier()),
        ("ROS graph", "PASS" if summary["nodes"] else "FAIL",
         f"Nodes: {summary['nodes']} · Topics: {summary['topics']} · Services: {summary['services']}"),
        ("Robot discovery", "PASS" if peers else "WARN",
         f"{peers} other ROS node(s) visible" if peers else "Only RoboDiag visible; check ROS_DOMAIN_ID and DDS discovery"),
    ]
    types = {t for names in topics.values() for t in names}
    if node.rdcd:
        issues = []
        for name in node.rdcd.declared():
            spec = node.rdcd.get(name)
            types.add(spec.message_type)
            status = capability_status(node.rdcd, name, topics)
            if status != AVAILABLE:
                issues.append(f"{spec.topic}: {status}")
            elif name != "velocity_command" and not node.count_publishers(spec.topic):
                issues.append(f"{spec.topic}: no publisher")
        rows.append(("RDCD", "WARN" if issues else "PASS", "; ".join(issues) or node.rdcd.robot_id))
    else:
        rows.append(("RDCD", "SKIP", "Generic mode"))
    missing = []
    for name in sorted(types):
        try:
            get_message(name)
        except (ImportError, AttributeError, ValueError, OSError):
            missing.append(name)
    rows.append(("Message packages", "WARN" if missing else "PASS",
                 "Cannot import: " + ", ".join(missing) if missing else f"{len(types)} message types available"))
    tf = node.sample_tf(duration_s=1.0) if "/tf" in topics else {}
    offsets = [abs(e["stamp_offset_s"]) for e in tf.get("edges", [])
               if not e.get("static") and e.get("count") and e.get("stamp_offset_s") is not None]
    if offsets:
        worst = max(offsets)
        limit = env_float("ROBODIAG_TF_MAX_STAMP_OFFSET_S", TF_MAX_STAMP_OFFSET_S)
        rows.append(("Clock sync", "WARN" if worst > limit else "PASS",
                     f"Max dynamic TF stamp offset {worst:.3f}s (limit {limit:g}s)"))
    else:
        rows.append(("Clock sync", "SKIP", tf.get("error") or "No fresh, timestamped dynamic TF"))
    return rows


def print_results(title: str, rows: list[tuple[str, str, str]]) -> None:
    table = Table(title=title, border_style="#00E5FF")
    for label in ("Check", "Result", "Summary"):
        table.add_column(label, overflow="fold")
    for name, status, detail in rows:
        table.add_row(Text(name), Text(status, style=RESULT_COLORS.get(status, "dim")), Text(detail))
    console.print(table)


def run_healthcheck(runner: TestRunner, *, quiet: bool = False) -> list[dict[str, Any]]:
    ids = [tid for tid, spec in TEST_CATALOG.items() if tid != "system_health" and not spec.get("writes")]
    results = []
    with Progress(SpinnerColumn(), BarColumn(), TextColumn("{task.completed}/{task.total}"),
                  TextColumn("{task.description}", markup=False), TimeElapsedColumn(),
                  TextColumn("{task.fields[last]}", markup=False),
                  console=console, transient=True, disable=quiet or not console.is_terminal) as progress:
        task = progress.add_task("Starting checks", total=len(ids), last="")
        for tid in ids:
            progress.update(task, description=tid, refresh=True)
            results.append(runner.run(tid))
            progress.update(task, advance=1, last=f"{tid}: {results[-1]['result']}")
    if not quiet:
        print_results("Health check", [(r["test_id"], r["result"], r["summary"]) for r in results])
        verdict = summarize_results(results)
        overall = verdict["overall"]
        counts = " · ".join(f"{n} {status}" for status, n in verdict["counts"].items())
        console.print(f"Overall: [{RESULT_COLORS[overall]}]{overall}[/] · {format_coverage(verdict)} · {counts}")
    return results


def session_report(runner: TestRunner, results: list[dict[str, Any]], conclusion: str = "") -> dict[str, Any]:
    history = runner.history
    return build_report_data(
        results, conclusion=conclusion,
        meta={"RDCD": runner.rdcd.name if runner.rdcd else "generic", "Version": VERSION,
              "robot_id": history.robot_id, "device_id": history.device_id, "session_id": history.session_id},
        host=host_resources(), alerts=analyze_trend(history.full(300)),
    )


def run_batch(runner: TestRunner, args: argparse.Namespace) -> int:
    results = run_healthcheck(runner, quiet=args.json)
    data = session_report(runner, results)
    if args.report:
        path = write_report(data, args.report_path, args.report)
        data["report_path"] = str(path)
        if not args.json:
            console.print(Text(f"Report written to {path}"))
    failed = [r["test_id"] for r in results if not r.get("ok", True)]
    if failed:
        data["error"] = "Could not execute: " + ", ".join(failed)
    if args.json:
        print(json.dumps(_jsonable(data), ensure_ascii=False, allow_nan=False), file=args.json_output)
    return 2 if failed else EXIT_CODES[data["overall"]]


def print_test(result: dict[str, Any]) -> None:
    status = result.get("result", "?")
    if status == "NOT_SUPPORTED":
        display, color = "N/A", "dim"
    else:
        display = status
        color = RESULT_COLORS.get(status, "white")
    console.print(
        Panel(
            f"[{color}][bold]{display}[/bold][/{color}]  {result.get('summary', '')}\n"
            f"[dim]{result.get('test_id', '')} · {result.get('duration_ms', '?')} ms[/dim]",
            border_style=color,
            title="Diagnostic Test",
        )
    )


def print_control(c: dict[str, Any]) -> None:
    if not c.get("available"):
        console.print(f"[yellow]{c.get('error', 'ros2_control unavailable')}[/yellow]")
        return
    console.print_json(json.dumps(c, ensure_ascii=False, default=str))


def print_sample(s: dict[str, Any], max_rows: int = 30) -> None:
    if not s.get("ok"):
        console.print(f"[red]{s.get('error')}[/red]")
        return
    t = Table(
        title=f"{s['topic']} · received {s['received_rate_hz']} Hz · {s['samples']} samples @ {s['effective_rate_hz']} Hz",
        border_style="#00E5FF",
    )
    for c in ("Metric", "min", "max", "mean", "std", "range"):
        t.add_column(c, overflow="fold")
    stats = s.get("statistics", {})
    # Prefer derived/named fields over verbose header timestamps.
    ordered = sorted(stats.items(), key=lambda kv: (0 if "_joints" in kv[0] or "_orientation" in kv[0] else 1, kv[0]))
    visible = [(path, v) for path, v in ordered if not is_constant_zero(v)]
    hidden_zero = len(ordered) - len(visible)
    if not visible:  # every field is constant zero; show them so the table is not empty
        visible, hidden_zero = ordered, 0
    for path, v in visible[:max_rows]:
        t.add_row(path, str(v["min"]), str(v["max"]), str(v["mean"]), str(v["std"]), str(v["range"]))
    console.print(t)
    notes = []
    if len(visible) > max_rows:
        notes.append(f"showing first {max_rows}/{len(visible)} varying fields")
    if hidden_zero:
        notes.append(f"{hidden_zero} constant/zero field(s) hidden")
    if notes:
        console.print(f"[dim]{'; '.join(notes)}.[/dim]")


def print_rdcd(rdcd: Rdcd | None, topic_types: dict[str, list[str]]) -> None:
    """Show what the active RDCD declares as supported vs not supported.

    Declared capabilities are validated against the live topic graph
    (AVAILABLE / MISSING / TYPE_MISMATCH). Capabilities the test catalog relies
    on but the RDCD does not declare are listed as "not supported".
    """
    if rdcd is None:
        console.print(
            "[yellow]No RDCD selected (generic mode). "
            "Use /rdcd <robot-id|path> to load one, or /rdcd off to clear it.[/yellow]"
        )
        return

    console.print(f"[bold]RDCD: {rdcd.name}[/bold]")
    console.print(f"[dim]robot id: {rdcd.robot_id}[/dim]")

    console.print("\n[bold]Supported capabilities[/bold]\n")
    for cap_name in rdcd.declared():
        cap = rdcd.get(cap_name)
        status = capability_status(rdcd, cap_name, topic_types)
        if status == AVAILABLE:
            console.print(f"  [green]✓[/green] {cap_name}\n     [dim]{cap.topic}[/dim]")
        elif status == MISSING:
            console.print(
                f"  [red]✗[/red] {cap_name}\n"
                f"     [dim]expected: {cap.topic}[/dim]\n"
                f"     [yellow]status: MISSING[/yellow]"
            )
        else:  # TYPE_MISMATCH
            console.print(
                f"  [red]✗[/red] {cap_name}\n"
                f"     [dim]expected: {cap.topic} ({cap.message_type})[/dim]\n"
                f"     [yellow]status: TYPE_MISMATCH[/yellow]"
            )

    required: set[str] = set()
    for spec in TEST_CATALOG.values():
        req = spec.get("requires")
        if isinstance(req, str):
            required.add(req)
        elif req:
            required.update(req)
    unsupported = sorted(required - set(rdcd.declared()))
    if unsupported:
        console.print("\n[bold]Not supported[/bold]\n")
        for name in unsupported:
            console.print(f"  — {name}")


def confirm_stop() -> bool:
    # /stop is intentionally explicit in CLI, so no extra yes/no confirmation is needed.
    return True


def version_info() -> str:
    """Version, the source file actually loaded, and the git commit if available."""
    here = Path(__file__).resolve().parent.parent
    commit = "unknown (not a git checkout)"
    try:
        head = (here / ".git" / "HEAD").read_text().strip()
        if head.startswith("ref: "):
            ref = head[5:]
            ref_file = here / ".git" / ref
            if ref_file.exists():
                head = ref_file.read_text().strip()
            else:
                packed = (here / ".git" / "packed-refs").read_text().splitlines()
                head = next((ln.split()[0] for ln in packed if ln.endswith(" " + ref)), head)
        commit = head[:7]
    except OSError:
        pass
    return f"RoboDiag {VERSION}\nsource: {Path(__file__).resolve()}\ncommit: {commit}"


def print_baseline(baseline: Any) -> None:
    if baseline is None:
        console.print("[yellow]Baseline store is not configured.[/yellow]")
        return
    rows = baseline.stats()
    if not rows:
        console.print("[yellow]No baseline recorded yet. Run /run baseline_health first.[/yellow]")
        return
    t = Table(title="Drift Baseline", border_style="#00E5FF")
    for c in ("Metric", "n", "mean", "std", "min", "max"):
        t.add_column(c, overflow="fold")
    for r in rows:
        t.add_row(
            r["metric"],
            str(r["n"]),
            str(r["mean"]),
            "—" if r["std"] is None else str(r["std"]),
            str(r["min"]),
            str(r["max"]),
        )
    console.print(t)


def print_timeline(tl: dict[str, Any]) -> None:
    entries = tl.get("entries", [])
    if not entries:
        console.print("[yellow]No /rosout entries received yet.[/yellow]")
        return
    t = Table(
        title=f"/rosout timeline · {tl.get('count', len(entries))} entries "
              f"(showing last {len(entries)})",
        border_style="#00E5FF",
    )
    for c in ("Level", "Name", "Message"):
        t.add_column(c, overflow="fold")
    colors = {"DEBUG": "dim", "INFO": "white", "WARN": "yellow", "ERROR": "red", "FATAL": "red"}
    for e in entries:
        level = e.get("level_name", "?")
        t.add_row(
            f"[{colors.get(level, 'white')}]{level}[/]",
            e.get("name", ""),
            (e.get("message") or "")[:120],
        )
    console.print(t)


# Conventional capability → topic/type pairs used by /rdcd-guess.
_RDCD_GUESS_PATTERNS: list[tuple[str, str, str]] = [
    ("diagnostics", "/diagnostics", "diagnostic_msgs/msg/DiagnosticArray"),
    ("joint_states", "/joint_states", "sensor_msgs/msg/JointState"),
    ("imu", "/imu/data", "sensor_msgs/msg/Imu"),
    ("odometry", "/odom", "nav_msgs/msg/Odometry"),
    ("battery", "/battery_state", "sensor_msgs/msg/BatteryState"),
    ("velocity_command", "/cmd_vel", "geometry_msgs/msg/Twist"),
]


def guess_rdcd(node: HarnessNode, robot_id: str = "guessed_robot", name: str | None = None) -> dict[str, Any]:
    """Infer an RDCD draft from the live ROS graph (deterministic, no AI).

    For each known capability it prefers the conventional topic name and falls
    back to any topic publishing the expected message type. Motion-required
    capabilities (diagnostics, joint_states) are marked ``required_for_motion``.
    """
    graph = node.inspect_graph()
    topics = graph.get("topics", []) if isinstance(graph, dict) else []
    capabilities: dict[str, Any] = {}
    for cap, conventional, msg_type in _RDCD_GUESS_PATTERNS:
        topic: str | None = None
        for t in topics:
            if t.get("name") == conventional and msg_type in (t.get("types") or []):
                topic = conventional
                break
        if topic is None:
            for t in topics:
                if msg_type in (t.get("types") or []):
                    topic = t.get("name")
                    break
        if topic:
            capabilities[cap] = {
                "topic": topic,
                "message_type": msg_type,
                "required_for_motion": cap in ("diagnostics", "joint_states"),
            }
    return {
        "schema_version": "0.2",
        "robot": {"id": robot_id, "name": name or robot_id},
        "capabilities": capabilities,
    }


# ──────────────────────────────────────────────────────────────────────────────
# REPL → AI context hand-off
# ──────────────────────────────────────────────────────────────────────────────
_REPL_ACTIVITY_CAP = 20


def _note_repl_activity(activity: list[str], text: str) -> None:
    """Append a one-line REPL result summary, keeping only the most recent."""
    activity.append(text)
    if len(activity) > _REPL_ACTIVITY_CAP:
        del activity[: len(activity) - _REPL_ACTIVITY_CAP]


def _repl_context_block(activity: list[str]) -> str:
    """Render recent REPL activity as a block to inject into the AI context."""
    if not activity:
        return ""
    lines = "\n".join(f"- {x}" for x in activity)
    return (
        "\n\nRecent REPL command results (run by the operator, not tool calls):\n"
        f"{lines}"
    )


def _messages_with_context(
    chat_history: list[dict[str, Any]], line: str, activity: list[str]
) -> list[dict[str, Any]]:
    """Classic-agent messages with the latest REPL activity folded into the
    system prompt, while keeping the accumulated dialogue intact."""
    system_msg = {"role": "system", "content": SYSTEM_PROMPT + _repl_context_block(activity)}
    return [system_msg, *chat_history[1:], {"role": "user", "content": line}]


# ──────────────────────────────────────────────────────────────────────────────
# REPL
# ──────────────────────────────────────────────────────────────────────────────
def repl(
    node: HarnessNode,
    runner: TestRunner,
    history_store: HistoryStore,
    gate: SafetyGate,
    runtime: AgentRuntime,
    llm_client: Any | None,
    model: str,
    jev_router: JevRouter | None,
    request_router: RequestRouter | None,
) -> None:
    chat_history: list[dict[str, Any]] = [{"role": "system", "content": SYSTEM_PROMPT}]
    repl_activity: list[str] = []
    # The most recent diagnosis, kept so the operator can continue verification
    # (``/verify`` or "continue verify") without re-running the whole diagnosis.
    last_verification: tuple[DiagnosticState, str, str] | None = None
    jev_paused_until = 0.0  # time.monotonic() deadline while Jev is paused after a soft failure

    def handle_verify() -> None:
        """Continue the most recent diagnosis with another read-only round."""
        nonlocal last_verification
        if last_verification is None or llm_client is None:
            console.print("[yellow]Nothing to continue; run a diagnosis first.[/yellow]")
            return
        state, explanation, last_lang = last_verification
        explanation, more = run_verification(
            runtime,
            llm_client,
            model,
            state,
            explanation,
            lang=last_lang,
            rounds=_JEV_MAX_VERIFY_ROUNDS,
        )
        last_verification = (state, explanation, last_lang)
        _print_diagnosis(explanation)
        if more:
            console.print("[dim]More checks may still be available; run /verify again.[/dim]")
        else:
            console.print("[dim]No further read-only checks can be measured for this diagnosis.[/dim]")
        _note_repl_activity(repl_activity, "/verify → ran another read-only verification round")

    prompt_session = _make_prompt_session(node)

    while True:
        try:
            if prompt_session is not None:
                line = prompt_session.prompt().strip()
            else:
                line = console.input("\n[bold #00E5FF]robodiag ❯ [/bold #00E5FF]").strip()
        except (EOFError, KeyboardInterrupt):
            console.print("\n[dim]Goodbye 🤖[/dim]")
            break
        if not line:
            continue

        try:
            if line in ("/quit", "/q", "/exit"):
                console.print("[dim]Goodbye 🤖[/dim]")
                break
            if line == "/help":
                console.print(HELP)
                continue
            if line == "/doctor":
                with console.status("Checking ROS environment…"):
                    rows = doctor(node)
                print_results("Environment & connectivity", rows)
                _note_repl_activity(repl_activity, "/doctor → " + "; ".join(f"{k}: {s} {d}" for k, s, d in rows))
                continue
            if line == "/graph":
                g = node.inspect_graph()
                print_graph(g)
                _note_repl_activity(
                    repl_activity,
                    f"/graph → {g['summary']['nodes']} nodes · {g['summary']['topics']} topics · {g['summary']['services']} services",
                )
                continue
            if line == "/diagnostics":
                d = node.get_diagnostics(include_ok=True)
                print_diagnostics(d)
                if d.get("available"):
                    _note_repl_activity(repl_activity, f"/diagnostics → {len(d.get('statuses', []))} status(es)")
                else:
                    _note_repl_activity(repl_activity, "/diagnostics → no data received")
                continue
            if line == "/control":
                with console.status("[bold #00E5FF]Reading controller_manager…[/bold #00E5FF]"):
                    c = node.inspect_ros2_control()
                print_control(c)
                _note_repl_activity(repl_activity, "/control → " + ("ros2_control reachable" if c.get("available") else "ros2_control unavailable"))
                continue
            if line == "/version":
                console.print(version_info(), markup=False, highlight=False)
                continue
            if line == "/check":
                with console.status("[bold #00E5FF]Running composite diagnostics…[/bold #00E5FF]"):
                    result = runner.run("system_health")
                print_test(result)
                print_trend_alerts(history_store, "system_health")
                _note_repl_activity(repl_activity, f"/check → system_health {result.get('result')}: {result.get('summary', '')}")
                continue
            if line == "/healthcheck":
                results = run_healthcheck(runner)
                overall = summarize_results(results)["overall"]
                _note_repl_activity(repl_activity, f"/healthcheck → {len(results)} tests; overall {overall}")
                continue
            if line == "/tests":
                t = Table(title="Diagnostic Test Catalog", border_style="#00E5FF")
                t.add_column("ID")
                t.add_column("Name")
                t.add_column("Writes")
                t.add_column("Description")
                for tid, spec in TEST_CATALOG.items():
                    t.add_row(tid, spec["name"], "yes" if spec["writes"] else "no", spec["description"])
                console.print(t)
                continue
            if line.startswith("/run "):
                test_id = line.split(maxsplit=1)[1].strip()
                with console.status(f"[bold #00E5FF]Running {test_id}…[/bold #00E5FF]"):
                    result = runner.run(test_id)
                if result.get("error"):
                    console.print(f"[red]{result['error']}[/red]")
                    _note_repl_activity(repl_activity, f"/run {test_id} → error: {result['error']}")
                else:
                    print_test(result)
                    print_trend_alerts(history_store, test_id)
                    _note_repl_activity(repl_activity, f"/run {test_id} → {result.get('result')}: {result.get('summary', '')}")
                continue
            if line.startswith("/topic "):
                topic = line.split(maxsplit=1)[1].strip()
                with console.status(f"[bold #00E5FF]Waiting for {topic}…[/bold #00E5FF]"):
                    result = node.topic_snapshot(topic)
                console.print_json(json.dumps(result, ensure_ascii=False, default=str))
                _note_repl_activity(repl_activity, f"/topic {topic} → " + ("snapshot captured" if result.get("ok") else f"{result.get('error', 'failed')}"))
                continue
            if line.startswith("/sample "):
                parts = line.split()
                if len(parts) < 2:
                    console.print("[red]Usage: /sample <topic> \\[sec] \\[Hz][/red]")
                    continue
                topic = parts[1]
                try:
                    duration = float(parts[2]) if len(parts) >= 3 else 5.0
                    rate = float(parts[3]) if len(parts) >= 4 else 5.0
                except ValueError:
                    console.print("[red]Seconds and Hz must be numbers.[/red]")
                    continue
                with console.status(f"[bold #00E5FF]Sampling {topic} for {duration}s @ {rate}Hz…[/bold #00E5FF]"):
                    result = node.sample_topic(topic, duration, rate)
                print_sample(result)
                _note_repl_activity(repl_activity, sample_activity_summary(result))
                continue
            if line.startswith("/history"):
                parts = line.split()
                try:
                    n = int(parts[1]) if len(parts) > 1 else 10
                except ValueError:
                    console.print("[red]Usage: /history \\[n][/red]")
                    continue
                rows = history_store.recent(n)
                t = Table(title="Diagnostic History", border_style="#00E5FF")
                for c in ("ID", "Time", "Test", "Result", "Duration", "Summary"):
                    t.add_column(c, overflow="fold")
                for row in rows:
                    if row["result"] == "NOT_SUPPORTED":
                        color, display = "dim", "N/A"
                    else:
                        color = RESULT_COLORS.get(row["result"], "white")
                        display = row["result"]
                    t.add_row(
                        str(row["id"]), row["started_at"], row["test_id"],
                        f"[{color}]{display}[/]", f"{row['duration_ms']} ms", row["summary"][:90]
                    )
                console.print(t)
                _note_repl_activity(repl_activity, f"/history → {len(rows)} recent run(s)")
                continue
            if line == "/trend":
                rows = history_store.full(300)
                console.print(escape(format_trend(rows, analyze_trend(rows))))
                continue
            if line == "/report" or line.startswith("/report "):
                try:
                    parts = shlex.split(line)[1:]
                except ValueError as exc:
                    console.print(f"[red]Cannot parse command: {escape(str(exc))}[/red]")
                    continue
                fmt = "html" if "html" in parts else "md"
                path = next((x for x in parts if x not in ("md", "html")), None)
                latest = history_store.full(session_latest=True)
                if not latest:
                    console.print("[yellow]No test results from this session yet; run /check or /run first.[/yellow]")
                    continue
                conclusion = last_verification[1] if last_verification else ""
                data = session_report(runner, latest, conclusion)
                try:
                    out = write_report(data, path, fmt)
                except (OSError, ValueError) as exc:
                    console.print(f"[red]Cannot write report: {escape(str(exc))}[/red]")
                    continue
                console.print(f"[green]Report written to {escape(str(out))}[/green]")
                _note_repl_activity(repl_activity, f"/report → {out}")
                continue
            if line.startswith("/bag "):
                bag_path = line.split(maxsplit=1)[1].strip()
                try:
                    with console.status("[bold #00E5FF]Analysing bag…[/bold #00E5FF]"):
                        res = analyze_bag(bag_path)
                except (BagError, OSError) as exc:
                    console.print(f"[red]{escape(str(exc))}[/red]")
                    continue
                console.print(escape(format_bag_report(res)))
                _note_repl_activity(repl_activity, f"/bag {bag_path} → {res['overall']}: {res['summary']}")
                continue
            if line == "/profile":
                active = os.environ.get("ROBODIAG_PROFILE") or "(none)"
                console.print(f"Active profile: {escape(active)}")
                console.print("Available: " + (escape(", ".join(list_profiles())) or "(none; put NAME.env in ~/.robodiag/profiles/)"))
                continue
            if line == "/safety":
                result = gate.check_for_motion()
                console.print_json(json.dumps(result, ensure_ascii=False, default=str))
                _note_repl_activity(repl_activity, f"/safety → allow={result.get('allow')}")
                continue
            if line == "/baseline reset":
                if runner.baseline is not None:
                    runner.baseline.clear()
                console.print("[green]Baseline cleared.[/green]")
                _note_repl_activity(repl_activity, "/baseline reset → cleared")
                continue
            if line == "/baseline":
                print_baseline(runner.baseline)
                _note_repl_activity(repl_activity, "/baseline → shown")
                continue
            if line == "/timeline" or line.startswith("/timeline "):
                parts = line.split()
                try:
                    n = int(parts[1]) if len(parts) > 1 else 50
                except ValueError:
                    console.print(r"[red]Usage: /timeline \[n][/red]")
                    continue
                print_timeline(node.get_timeline(n))
                _note_repl_activity(repl_activity, f"/timeline → {n} entries")
                continue
            if line == "/stop":
                if confirm_stop():
                    result = node.emergency_stop()
                    console.print_json(json.dumps(result, ensure_ascii=False, default=str))
                    _note_repl_activity(repl_activity, "/stop → software stop requested")
                continue
            if line == "/jev":
                if jev_router is not None and request_router is not None:
                    console.print(
                        f"[bold]Jev request router:[/bold] [bold #00E5FF]{request_router.model}[/bold #00E5FF] "
                        "— classifies QUERY / DIAGNOSIS / ACTION / CHAT (TypeSafe)."
                    )
                    console.print(
                        f"[bold]Jev diagnostic router:[/bold] [bold #00E5FF]{jev_router.model}[/bold #00E5FF] "
                        "— next-tool routing inside DIAGNOSIS. "
                        "It only routes read-only evidence tools; emergency_stop stays behind /stop."
                    )
                elif jev_router is not None:
                    console.print(
                        f"[bold]Jev router:[/bold] [bold #00E5FF]{jev_router.model}[/bold #00E5FF] "
                        "— System 1 next-tool routing (TypeSafe). "
                        "It only routes read-only evidence tools; emergency_stop stays behind /stop."
                    )
                else:
                    console.print("[yellow]Jev router disabled. Set JEV_API_KEY to enable System 1 routing.[/yellow]")
                continue
            if line == "/verify":
                handle_verify()
                continue
            if line == "/rdcd":
                print_rdcd(node.rdcd, node._topic_type_map())
                _note_repl_activity(repl_activity, f"/rdcd → {node.rdcd.name if node.rdcd else 'generic mode'}")
                continue
            if line == "/rdcd-guess" or line.startswith("/rdcd-guess "):
                parts = line.split()
                robot_id = parts[1] if len(parts) > 1 else "guessed_robot"
                draft = guess_rdcd(node, robot_id=robot_id)
                errs = validate_rdcd(draft)
                if errs:
                    console.print(f"[red]Guessed RDCD failed validation: {'; '.join(errs)}[/red]")
                else:
                    console.print(
                        f"[green]Guessed RDCD for {robot_id} "
                        f"({len(draft['capabilities'])} capabilities):[/green]"
                    )
                    console.print_json(json.dumps(draft, ensure_ascii=False, default=str))
                    console.print("[dim]Save the mappings as YAML and load with /rdcd path/to/robot.yaml.[/dim]")
                _note_repl_activity(repl_activity, f"/rdcd-guess → {len(draft['capabilities'])} capabilities")
                continue
            if line.startswith("/rdcd "):
                arg = line.split(maxsplit=1)[1].strip()
                if arg in ("off", "none", "generic"):
                    new_rdcd = None
                else:
                    try:
                        new_rdcd = resolve_rdcd(arg)
                    except RdcdError as exc:
                        console.print(f"[red]{exc}[/red]")
                        continue
                node.rdcd = new_rdcd
                runner.rdcd = new_rdcd
                gate.rdcd = new_rdcd
                last_verification = None
                repl_activity.clear()
                chat_history = [{"role": "system", "content": SYSTEM_PROMPT}]
                node._ensure_common_subscriptions()
                if new_rdcd is None:
                    console.print("[green]RDCD cleared — generic mode.[/green]")
                    _note_repl_activity(repl_activity, "/rdcd → cleared (generic mode)")
                else:
                    console.print(f"[green]RDCD switched to {new_rdcd.name}.[/green]")
                    _note_repl_activity(repl_activity, f"/rdcd → switched to {new_rdcd.name}")
                print_rdcd(node.rdcd, node._topic_type_map())
                continue
            if line.startswith("/"):
                console.print(f"[red]Unknown command {line}; type /help for help.[/red]")
                continue

            if is_verify_request(line):
                handle_verify()
                continue

            lang = detect_language(line)

            host_query = is_host_resource_query(line)
            router_active = request_router is not None and time.monotonic() >= jev_paused_until
            if host_query and not router_active:
                show_host_resources(host_resources(), lang)
                continue

            if router_active:
                try:
                    route = request_router.route(line)
                except JevError as exc:
                    # Jev is optional: never leave the user without an answer.
                    if exc.fatal:
                        request_router = None
                        jev_router = None
                        console.print(
                            f"[yellow]Jev is unavailable ({exc}); disabled for this session — "
                            "using the LLM function-calling agent instead.[/yellow]"
                        )
                    else:
                        if exc.cooldown:
                            jev_paused_until = time.monotonic() + exc.cooldown
                        console.print(
                            f"[yellow]Jev request routing failed ({exc}); using the LLM agent"
                            f"{f' for the next {int(exc.cooldown)}s' if exc.cooldown else ' for this message'}.[/yellow]"
                        )
                    if llm_client is None:
                        console.print("[red]AI Agent not configured. Set LLM_API_KEY or OPENAI_API_KEY to enable natural-language diagnosis.[/red]")
                        continue
                    chat_history = agent_turn(
                        runtime,
                        llm_client,
                        model,
                        _messages_with_context(chat_history, line, repl_activity),
                    )
                    continue

                if route.mode is RequestMode.QUERY:
                    if handle_query(route, line, node, history_store, gate, lang=lang, runner=runner):
                        continue
                    console.print("[yellow]Query capability unresolved; falling back to diagnosis.[/yellow]")
                    route = RequestRoute(mode=RequestMode.DIAGNOSIS)

                if route.mode is RequestMode.ACTION:
                    if handle_action(route, node, runner):
                        continue
                    console.print("[yellow]Action unresolved; falling back to diagnosis.[/yellow]")
                    route = RequestRoute(mode=RequestMode.DIAGNOSIS)

                if host_query:  # fallback: only when routing did not claim it as a query/action
                    show_host_resources(host_resources(), lang)
                    continue

                if route.mode is RequestMode.CHAT:
                    handle_chat(llm_client, model, line, lang=lang, activity=repl_activity)
                    continue

                # DIAGNOSIS — the existing Jev evidence loop + LLM explainer.
                if jev_router is None:
                    if llm_client is None:
                        console.print("[red]AI Agent not configured. Set LLM_API_KEY or OPENAI_API_KEY to enable natural-language diagnosis.[/red]")
                        continue
                    chat_history = agent_turn(
                        runtime,
                        llm_client,
                        model,
                        _messages_with_context(chat_history, line, repl_activity),
                    )
                    continue
                if llm_client is None:
                    console.print("[red]Jev router is on, but the LLM explainer is not. Set LLM_API_KEY or OPENAI_API_KEY to enable the final diagnosis.[/red]")
                    continue
                state, explanation, more = run_jev_diagnosis(
                    runtime, jev_router, llm_client, model,
                    line + _repl_context_block(repl_activity),
                    lang=lang,
                )
                last_verification = (state, explanation, lang)
                console.print(
                    "\n[bold #B388FF]Continue verification?[/bold #B388FF] "
                    '[dim]Run /verify (or say "continue verify") for more read-only checks.[/dim]'
                )
                continue

            # No Jev request router: preserve the classic LLM function-calling agent.
            if llm_client is None:
                console.print("[red]AI Agent not configured. Set LLM_API_KEY or OPENAI_API_KEY to enable natural-language diagnosis.[/red]")
                continue
            chat_history = agent_turn(
                runtime,
                llm_client,
                model,
                _messages_with_context(chat_history, line, repl_activity),
            )

        except KeyboardInterrupt:
            console.print("[yellow]Current operation interrupted; if the robot is moving abnormally, type /stop.[/yellow]")
        except Exception as exc:  # noqa: BLE001
            console.print(f"[red]{type(exc).__name__}: {exc}[/red]")
            if os.environ.get("ROBODIAG_DEBUG"):
                console.print(traceback.format_exc(), markup=False, highlight=False)
            else:
                console.print("[dim]Set ROBODIAG_DEBUG=1 for a traceback, or run /version to see which code is running.[/dim]")


# ──────────────────────────────────────────────────────────────────────────────
# Main
# ──────────────────────────────────────────────────────────────────────────────
def build_llm_client(
    api_key_override: str | None = None,
    base_url_override: str | None = None,
    model_override: str | None = None,
) -> tuple[Any | None, str]:
    env_file = load_env(Path.home() / ".robodiag.env")
    # Precedence: CLI flag > environment variable > ~/.robodiag.env > built-in default.
    env_key, key_source = _resolve_env_source(_LLM_API_KEY_ENV, env_file)
    api_key = api_key_override or env_key
    if api_key_override:
        key_source = None  # CLI key: keep the built-in provider defaults
    default_base, default_model = _llm_provider_defaults(key_source)
    base_url = base_url_override or _resolve_env(_LLM_BASE_URL_ENV, env_file, default_base)
    model = model_override or _resolve_env(_LLM_MODEL_ENV, env_file, default_model)
    if not api_key or "your-api-key" in api_key:
        return None, model
    if not _OPENAI_AVAILABLE:
        console.print("[yellow]API key detected, but the 'openai' Python package is missing. Run: pip install openai[/yellow]")
        return None, model
    client = _LazyOpenAI(
        api_key=api_key,
        base_url=_normalize_llm_base_url(base_url),
        # httpx2 2.14 (pulled in by openai 3.x) calls brotli's ``process()``
        # with an ``output_buffer_limit`` kwarg that the system brotli 1.0.9
        # shipped by Ubuntu does not accept, so a br-encoded response fails
        # with "process() takes no keyword arguments". Advertising only
        # gzip/deflate sidesteps that decoder bug.
        default_headers={"Accept-Encoding": "gzip, deflate"},
    )
    client.warm_up()
    return client, model


def list_rdcd_ids() -> list[str]:
    """List available RDCD robot ids (the stem of each rdcd/*.yaml file)."""
    rdcd_dir = Path(__file__).resolve().parent / "rdcd"
    if not rdcd_dir.is_dir():
        return []
    return sorted(p.stem for p in rdcd_dir.glob("*.yaml"))


def resolve_rdcd(arg: str) -> Rdcd | None:
    """Resolve the --rdcd argument to an Rdcd, or None for generic mode.

    Accepts either a robot id (looked up under ``rdcd/<id>.yaml`` next to this
    module) or an explicit path to a ``.yaml``/``.yml`` file.
    """
    if not arg:
        return None
    p = Path(arg)
    if p.suffix.lower() in (".yaml", ".yml") or p.exists():
        return load_rdcd(p)
    return load_rdcd(Path(__file__).resolve().parent / "rdcd" / f"{arg}.yaml")


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="RoboDiag ROS 2 Diagnostic Harness", allow_abbrev=False)
    parser.add_argument("--version", action="version", version=f"RoboDiag {VERSION}")
    parser.add_argument("--healthcheck", action="store_true", help="run individual read-only checks once and exit")
    parser.add_argument("--json", action="store_true", help="emit a JSON health report on stdout")
    parser.add_argument("--report", choices=("md", "html"), help="export --healthcheck results")
    parser.add_argument("--report-path", help="output path for --report")
    parser.add_argument("--no-banner", action="store_true", help="skip the startup animation and title")
    parser.add_argument("--device-id", help="stable identifier for one physical robot (ROBODIAG_DEVICE_ID)")
    parser.add_argument("--controller-manager", default="/controller_manager", help="controller_manager node namespace")
    parser.add_argument("--cmd-vel-topic", default="/cmd_vel", help="fallback software-stop Twist topic")
    parser.add_argument("--estop-service", default="", help="optional std_srvs/Trigger E-stop service")
    parser.add_argument("--db", default="", help="history database (default: $ROBODIAG_DB or ~/.robodiag_ros2.db)")
    parser.add_argument("--profile", default=os.environ.get("ROBODIAG_PROFILE", ""),
                        help="per-robot threshold profile ~/.robodiag/profiles/NAME.env (ROBODIAG_* keys)")
    parser.add_argument(
        "--rdcd",
        default="",
        help="robot diagnostic capability description: a robot id (e.g. mini_pupper_2) or a path to an RDCD YAML file",
    )
    parser.add_argument("--model", default="", help="LLM model name; overrides LLM_MODEL/OPENAI_MODEL/DEEPSEEK_MODEL")
    parser.add_argument("--base-url", default="", help="OpenAI-compatible base URL; overrides LLM_BASE_URL/OPENAI_BASE_URL/DEEPSEEK_BASE_URL")
    parser.add_argument(
        "--api-key",
        default="",
        help="LLM API key; overrides LLM_API_KEY/OPENAI_API_KEY/DEEPSEEK_API_KEY (WARNING: visible in `ps` and shell history)",
    )
    parser.add_argument("--api-key-file", default="", help="read the API key from a file (safer than --api-key)")
    parser.add_argument("--jev-model", default="", help="Jev model name; overrides JEV_MODEL/TYPESAFE_MODEL")
    parser.add_argument("--jev-base-url", default="", help="Jev base URL; overrides JEV_BASE_URL/TYPESAFE_BASE_URL")
    parser.add_argument("--jev-api-key", default="", help="Jev API key; overrides JEV_API_KEY/TYPESAFE_API_KEY (visible in `ps`/shell history)")
    parser.add_argument("--jev-api-key-file", default="", help="read the Jev API key from a file (safer than --jev-api-key)")
    args, ros_unknown = parser.parse_known_args(argv)
    if (args.json or args.report) and not args.healthcheck:
        parser.error("--json and --report require --healthcheck")
    if args.report_path and not args.report:
        parser.error("--report-path requires --report")
    if args.report_path and Path(args.report_path).suffix.lower() in (".md", ".markdown", ".html", ".htm"):
        if (args.report == "md") != args.report_path.lower().endswith((".md", ".markdown")):
            parser.error("--report-path extension conflicts with --report")
    if ros_unknown and ros_unknown[0] != "--ros-args":
        parser.error("unrecognized arguments: " + " ".join(ros_unknown))
    args.json_output = sys.stdout
    try:
        with redirect_stdout(sys.stderr) if args.json else nullcontext():
            return _start(args, ros_unknown)
    except Exception as exc:
        if not args.healthcheck and not isinstance(exc, (RdcdError, OSError, ValueError)):
            raise
        if args.json:
            print(json.dumps({"error": str(exc)}))
        print(f"robodiag: {exc}", file=sys.stderr)
        return 2


def _start(args: argparse.Namespace, ros_unknown: list[str]) -> int:

    # Some desktop proxy setups export ALL_PROXY=socks://... which httpx (the
    # OpenAI SDK transport) rejects before any request is sent. Normalise it
    # once here so both the LLM and Jev clients can use the environment.
    if not args.healthcheck:
        for name, _, _ in normalize_proxy_env():
            console.print(f"[dim]Normalised {name} proxy scheme to socks5.[/dim]")
    rdcd = resolve_rdcd(args.rdcd)

    applied_profile: dict[str, str] | None = None
    if args.profile:
        applied_profile = apply_profile(args.profile)
        os.environ["ROBODIAG_PROFILE"] = args.profile
    args.db = args.db or os.environ.get("ROBODIAG_DB", "~/.robodiag_ros2.db")
    args.device_id = (args.device_id or os.environ.get("ROBODIAG_DEVICE_ID", "")).strip()
    rate_thresholds()

    no_banner = os.environ.get("ROBODIAG_NO_BANNER", "").strip().lower() in ("1", "true", "yes", "on")
    if not (args.healthcheck or args.no_banner or no_banner):
        play_banner()
    if not args.healthcheck and applied_profile is not None:
        console.print(f"[dim]Profile {escape(args.profile)}: {len(applied_profile)} threshold(s) applied.[/dim]")

    # Pass ROS-specific args through to rclpy; our own args were already parsed.
    # rclpy/rcl treat args[0] as the program name and only scan args[1:] for
    # the --ros-args marker. parse_known_args strips argv[0], so re-add it or
    # ROS remappings/params would be silently dropped.
    rclpy.init(args=[sys.argv[0], *ros_unknown])
    node = HarnessNode(
        controller_manager=args.controller_manager,
        cmd_vel_topic=args.cmd_vel_topic,
        estop_service=args.estop_service or None,
        rdcd=rdcd,
    )

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, name="robodiag-rclpy", daemon=True)
    spin_thread.start()

    try:
        return _run_session(args, node, rdcd)
    finally:
        try:
            executor.shutdown(timeout_sec=1.0)
        finally:
            executor.remove_node(node)
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
            spin_thread.join(timeout=1.0)


def _run_session(args: argparse.Namespace, node: HarnessNode, rdcd: Rdcd | None) -> int:
    # Allow DDS discovery and first common telemetry samples to arrive.
    time.sleep(0.8)
    node._ensure_common_subscriptions()

    if not args.device_id:
        args.device_id = f"domain-{node.context.get_domain_id()}"
    history_store = HistoryStore(Path(args.db), device_id=args.device_id)
    baseline_store = BaselineStore(Path(args.db))
    # Discover third-party deterministic tests declared via ``robodiag.tests``
    # entry points before building the runner (they extend TEST_CATALOG).
    load_entry_point_tests()
    gate = SafetyGate(
        node=node,
        min_battery_pct=env_float("ROBODIAG_MIN_BATTERY_PCT", 0.10),
        min_battery_v=env_float("ROBODIAG_MIN_BATTERY_V", 0.0),
        max_diag_age_s=env_float("ROBODIAG_MAX_DIAG_AGE_S", 5.0),
        max_joint_age_s=env_float("ROBODIAG_MAX_JOINT_STATE_AGE_S", 1.0),
        max_battery_age_s=env_float("ROBODIAG_MAX_BATTERY_AGE_S", 5.0),
        rdcd=rdcd,
    )
    runner = TestRunner(
        node,
        history_store,
        max_diag_age_s=env_float("ROBODIAG_MAX_DIAG_AGE_S", 5.0),
        max_battery_age_s=env_float("ROBODIAG_MAX_BATTERY_AGE_S", 5.0),
        min_battery_pct=env_float("ROBODIAG_MIN_BATTERY_PCT", 0.10),
        rdcd=rdcd,
        baseline=baseline_store,
    )
    if args.healthcheck:
        return run_batch(runner, args)
    runtime = AgentRuntime(node, runner, history_store, gate)

    cli_api_key = args.api_key
    if not cli_api_key and args.api_key_file:
        try:
            cli_api_key = Path(args.api_key_file).expanduser().read_text(encoding="utf-8").strip()
        except OSError as exc:
            print(f"robodiag: cannot read --api-key-file: {exc}", file=sys.stderr)
            return 2
    if args.api_key:
        console.print(
            "[yellow]Warning: --api-key is visible in `ps` and shell history; "
            "prefer LLM_API_KEY/OPENAI_API_KEY or --api-key-file.[/yellow]"
        )
    llm_client, model = build_llm_client(
        api_key_override=cli_api_key or None,
        base_url_override=args.base_url or None,
        model_override=args.model or None,
    )

    jev_api_key = args.jev_api_key
    if not jev_api_key and args.jev_api_key_file:
        try:
            jev_api_key = Path(args.jev_api_key_file).expanduser().read_text(encoding="utf-8").strip()
        except OSError as exc:
            print(f"robodiag: cannot read --jev-api-key-file: {exc}", file=sys.stderr)
            return 2
    if args.jev_api_key:
        console.print(
            "[yellow]Warning: --jev-api-key is visible in `ps` and shell history; "
            "prefer JEV_API_KEY or --jev-api-key-file.[/yellow]"
        )
    jev_router, _jev_model = build_jev_router(
        api_key_override=jev_api_key or None,
        base_url_override=args.jev_base_url or None,
        model_override=args.jev_model or None,
    )
    request_router, _request_model = build_request_router(
        api_key_override=jev_api_key or None,
        base_url_override=args.jev_base_url or None,
        model_override=args.jev_model or None,
    )

    print_startup(
        node.inspect_graph()["summary"], args, model if llm_client else None,
        _request_model if request_router else None, _jev_model if jev_router else None, rdcd,
    )

    repl(node, runner, history_store, gate, runtime, llm_client, model, jev_router, request_router)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
