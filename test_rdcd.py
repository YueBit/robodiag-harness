#!/usr/bin/env python3
"""Offline tests for RDCD — Robot Diagnostic Capability Description.

These cover the RDCD v0.1 behavior without ROS 2, rich, or any network access:

- RDCD document loading and validation
- capability applicability (NOT_SUPPORTED vs APPLICABLE)
- runtime availability (AVAILABLE / MISSING / TYPE_MISMATCH)
- system_health aggregation ignoring unsupported capabilities
- SafetyGate respecting RDCD applicability while staying fail-closed

Usage:
    python3 -m unittest test_rdcd        # or:  python3 test_rdcd.py
    pytest test_rdcd.py                  # also works
"""

from __future__ import annotations

import tempfile
import unittest
from pathlib import Path

import robodiag_core as core
import robodiag_rdcd as rdcd

MINI_PUPPER_YAML = """
schema_version: 0.1

robot:
  id: mini_pupper_2
  name: Mini Pupper 2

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
"""


def make_rdcd() -> rdcd.Rdcd:
    return rdcd.Rdcd.from_dict(rdcd.parse_rdcd_yaml(MINI_PUPPER_YAML))


class FakeNode:
    """A healthy Mini Pupper 2: diagnostics + joint_states + imu + odom + cmd_vel."""

    def inspect_graph(self):
        return {
            "summary": {"nodes": 5, "topics": 8, "services": 4},
            "topics": [
                {"name": "/joint_states", "types": ["sensor_msgs/msg/JointState"]},
                {"name": "/diagnostics", "types": ["diagnostic_msgs/msg/DiagnosticArray"]},
                {"name": "/imu/data", "types": ["sensor_msgs/msg/Imu"]},
                {"name": "/odom", "types": ["nav_msgs/msg/Odometry"]},
                {"name": "/cmd_vel", "types": ["geometry_msgs/msg/Twist"]},
            ],
        }

    def get_diagnostics(self, include_ok=False):
        return {"available": True, "last_array_age_s": 0.1, "statuses": []}

    def battery_state(self):
        return {"available": False}

    def joint_state_cached(self):
        return {"available": True, "age_s": 0.1, "message": {}}

    def sample_topic(self, topic, duration_s=2.0, rate_hz=20.0):
        if topic == "/imu/data":
            return {
                "ok": True,
                "samples": 40,
                "effective_rate_hz": 100.0,
                "statistics": {},
                "last": {
                    "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                    "angular_velocity": {"x": 0.0, "y": 0.0, "z": 0.0},
                    "linear_acceleration": {"x": 0.0, "y": 0.0, "z": 9.81},
                    "orientation_covariance": [0.01] * 9,
                    "angular_velocity_covariance": [0.01] * 9,
                    "linear_acceleration_covariance": [0.01] * 9,
                },
            }
        if topic == "/odom":
            return {
                "ok": True,
                "samples": 40,
                "effective_rate_hz": 50.0,
                "statistics": {},
                "last": {
                    "pose": {
                        "pose": {
                            "position": {"x": 0.0, "y": 0.0, "z": 0.0},
                            "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 1.0},
                        },
                        "covariance": [0.1] * 36,
                    },
                    "twist": {
                        "twist": {
                            "linear": {"x": 0.0, "y": 0.0, "z": 0.0},
                            "angular": {"x": 0.0, "y": 0.0, "z": 0.0},
                        },
                        "covariance": [0.1] * 36,
                    },
                },
            }
        if topic == "/cmd_vel":
            return {"ok": False, "error": "no samples received during 1.5s"}
        return {
            "ok": True,
            "samples": 10,
            "effective_rate_hz": 5.0,
            "statistics": {},
            "last": {"_joints": {"lf1": {"position": 0.1}}},
        }

    def sample_topics(self, topics, duration_s, rate_hz):
        samples = [self.sample_topic(t) for t in topics]
        return [(s, [(i / 10, s["last"]) for i in range(10)] if s["ok"] else []) for s in samples]

    def inspect_ros2_control(self):
        return {"available": False, "error": "not available"}


class TestRdcdLoading(unittest.TestCase):
    def test_mini_pupper_loads(self):
        r = make_rdcd()
        self.assertEqual(r.robot_id, "mini_pupper_2")
        self.assertEqual(r.name, "Mini Pupper 2")
        self.assertIn("joint_states", r.capabilities)
        self.assertNotIn("battery", r.capabilities)

    def test_load_shipped_file(self):
        path = Path(__file__).resolve().parent / "rdcd" / "mini_pupper_2.yaml"
        r = rdcd.load_rdcd(path)
        self.assertEqual(r.robot_id, "mini_pupper_2")
        self.assertFalse(r.has("battery"))

    def test_unsupported_schema_fails(self):
        data = {"schema_version": "9.9", "robot": {"id": "x"}, "capabilities": {}}
        with self.assertRaises(rdcd.RdcdError):
            rdcd.Rdcd.from_dict(data)

    def test_malformed_capability_fails(self):
        data = {
            "schema_version": "0.1",
            "robot": {"id": "x"},
            "capabilities": {"joint_states": {"topic": "/joint_states"}},
        }
        with self.assertRaises(rdcd.RdcdError):
            rdcd.Rdcd.from_dict(data)


class TestApplicability(unittest.TestCase):
    def test_battery_not_declared_is_not_supported(self):
        r = make_rdcd()
        self.assertFalse(r.has("battery"))
        self.assertEqual(rdcd.capability_status(r, "battery", {}), rdcd.NOT_SUPPORTED)

    def test_joint_states_declared_is_applicable(self):
        r = make_rdcd()
        self.assertTrue(r.has("joint_states"))
        self.assertNotEqual(
            rdcd.capability_status(r, "joint_states", {}), rdcd.NOT_SUPPORTED
        )


class TestRuntimeAvailability(unittest.TestCase):
    def test_available(self):
        r = make_rdcd()
        status = rdcd.capability_status(r, "joint_states", {"/joint_states": ["sensor_msgs/msg/JointState"]})
        self.assertEqual(status, rdcd.AVAILABLE)

    def test_missing(self):
        r = make_rdcd()
        self.assertEqual(rdcd.capability_status(r, "joint_states", {}), rdcd.MISSING)

    def test_type_mismatch(self):
        r = make_rdcd()
        status = rdcd.capability_status(r, "joint_states", {"/joint_states": ["std_msgs/msg/String"]})
        self.assertEqual(status, rdcd.TYPE_MISMATCH)

    def test_not_supported_is_distinct_from_missing(self):
        r = make_rdcd()
        self.assertEqual(rdcd.capability_status(r, "battery", {}), rdcd.NOT_SUPPORTED)
        self.assertEqual(rdcd.capability_status(r, "joint_states", {}), rdcd.MISSING)


class TestTestRunnerWithRdcd(unittest.TestCase):
    def _run(self, test_id, rdcd=None, node=None):
        node = node or FakeNode()
        with tempfile.TemporaryDirectory() as d:
            runner = core.TestRunner(node, core.HistoryStore(Path(d) / "h.db"), rdcd=rdcd)
            return runner.run(test_id)

    def test_battery_health_not_supported(self):
        res = self._run("battery_health", rdcd=make_rdcd())
        self.assertEqual(res["result"], "NOT_SUPPORTED")
        self.assertIs(res["ok"], True)

    def test_system_health_ignores_unsupported(self):
        res = self._run("system_health", rdcd=make_rdcd())
        # graph PASS, diagnostics PASS, joint_states PASS; battery and
        # ros2_control are NOT_SUPPORTED and must not reduce the result.
        self.assertEqual(res["result"], "PASS")
        self.assertIn("battery_health=N/A", res["summary"])
        self.assertIn("ros2_control_health=N/A", res["summary"])

    def test_declared_but_missing_is_a_finding(self):
        node = FakeNode()
        node.sample_topic = lambda *a, **k: {"ok": False, "error": "no data"}
        res = self._run("joint_states_health", rdcd=make_rdcd(), node=node)
        # joint_states is declared, so a missing stream is a FAIL, not N/A.
        self.assertEqual(res["result"], "FAIL")

    def test_generic_mode_still_runs_battery(self):
        res = self._run("battery_health", rdcd=None)
        # No RDCD → battery_health runs and reports SKIP (no BatteryState data).
        self.assertEqual(res["result"], "SKIP")

    def test_runtime_switch(self):
        # The same runner honors its current rdcd, so switching RDCD at runtime
        # (as the REPL /rdcd command does) takes effect immediately.
        node = FakeNode()
        with tempfile.TemporaryDirectory() as d:
            runner = core.TestRunner(node, core.HistoryStore(Path(d) / "h.db"), rdcd=None)
            self.assertEqual(runner.run("battery_health")["result"], "SKIP")
            runner.rdcd = make_rdcd()
            self.assertEqual(runner.run("battery_health")["result"], "NOT_SUPPORTED")
            runner.rdcd = None
            self.assertEqual(runner.run("battery_health")["result"], "SKIP")


class TestTier1Tests(unittest.TestCase):
    def _run(self, test_id, rdcd=None, node=None):
        node = node or FakeNode()
        with tempfile.TemporaryDirectory() as d:
            runner = core.TestRunner(node, core.HistoryStore(Path(d) / "h.db"), rdcd=rdcd)
            return runner.run(test_id)

    def test_imu_health_passes_when_declared_and_healthy(self):
        res = self._run("imu_health", rdcd=make_rdcd())
        self.assertEqual(res["result"], "PASS")

    def test_imu_health_fails_when_declared_but_stream_unavailable(self):
        node = FakeNode()
        node.sample_topic = lambda *a, **k: {"ok": False, "error": "no samples received during 2.0s"}
        res = self._run("imu_health", rdcd=make_rdcd(), node=node)
        self.assertEqual(res["result"], "FAIL")

    def test_imu_health_skips_in_generic_mode_without_imu(self):
        node = FakeNode()
        node.sample_topic = lambda *a, **k: {"ok": False, "error": "topic not found: /imu/data"}
        res = self._run("imu_health", rdcd=None, node=node)
        self.assertEqual(res["result"], "SKIP")

    def test_imu_health_fails_on_degenerate_quaternion(self):
        node = FakeNode()
        node.sample_topic = lambda *a, **k: {
            "ok": True,
            "samples": 40,
            "effective_rate_hz": 100.0,
            "last": {
                "orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 0.0},
                "angular_velocity": {"x": 0.0, "y": 0.0, "z": 0.0},
                "linear_acceleration": {"x": 0.0, "y": 0.0, "z": 9.81},
                "orientation_covariance": [0.01] * 9,
            },
        }
        res = self._run("imu_health", rdcd=make_rdcd(), node=node)
        self.assertEqual(res["result"], "FAIL")

    def test_odometry_health_passes_when_declared_and_healthy(self):
        res = self._run("odometry_health", rdcd=make_rdcd())
        self.assertEqual(res["result"], "PASS")

    def test_odometry_health_fails_when_declared_but_stream_unavailable(self):
        node = FakeNode()
        node.sample_topic = lambda *a, **k: {"ok": False, "error": "no samples received during 2.0s"}
        res = self._run("odometry_health", rdcd=make_rdcd(), node=node)
        self.assertEqual(res["result"], "FAIL")

    def test_velocity_command_at_rest_passes(self):
        res = self._run("velocity_command_health", rdcd=make_rdcd())
        self.assertEqual(res["result"], "PASS")

    def test_velocity_command_out_of_bounds_warns(self):
        node = FakeNode()
        node.sample_topic = lambda *a, **k: {
            "ok": True,
            "samples": 20,
            "effective_rate_hz": 20.0,
            "statistics": {
                "linear.x": {"min": -10.0, "max": 10.0},
                "angular.z": {"min": -1.0, "max": 1.0},
            },
            "last": {
                "linear": {"x": 10.0, "y": 0.0, "z": 0.0},
                "angular": {"x": 0.0, "y": 0.0, "z": 1.0},
            },
        }
        res = self._run("velocity_command_health", rdcd=make_rdcd(), node=node)
        self.assertEqual(res["result"], "WARN")

    def test_declared_capability_check_skips_without_rdcd(self):
        res = self._run("declared_capability_check", rdcd=None)
        self.assertEqual(res["result"], "SKIP")

    def test_declared_capability_check_passes_when_all_present(self):
        res = self._run("declared_capability_check", rdcd=make_rdcd())
        self.assertEqual(res["result"], "PASS")

    def test_declared_capability_check_fails_when_missing(self):
        node = FakeNode()
        node.inspect_graph = lambda: {
            "summary": {"nodes": 5, "topics": 4, "services": 4},
            "topics": [
                {"name": "/joint_states", "types": ["sensor_msgs/msg/JointState"]},
                {"name": "/diagnostics", "types": ["diagnostic_msgs/msg/DiagnosticArray"]},
                {"name": "/odom", "types": ["nav_msgs/msg/Odometry"]},
                {"name": "/cmd_vel", "types": ["geometry_msgs/msg/Twist"]},
            ],
        }
        res = self._run("declared_capability_check", rdcd=make_rdcd(), node=node)
        self.assertEqual(res["result"], "FAIL")
        self.assertIn("imu=MISSING", res["summary"])


class TestSafetyGateWithRdcd(unittest.TestCase):
    def _gate(self, node, rdcd):
        return core.SafetyGate(
            node,
            min_battery_pct=0.10,
            min_battery_v=0.0,
            max_diag_age_s=5.0,
            max_joint_age_s=1.0,
            max_battery_age_s=5.0,
            rdcd=rdcd,
        )

    def test_mini_pupper_not_rejected_for_missing_battery(self):
        result = self._gate(FakeNode(), make_rdcd()).check_for_motion()
        self.assertTrue(result["allow"])
        # Battery is not declared, so no battery evidence is required.
        self.assertFalse(any(c["check"].startswith("battery") for c in result["checks"]))

    def test_generic_still_fails_closed_on_missing_battery(self):
        result = self._gate(FakeNode(), None).check_for_motion()
        self.assertFalse(result["allow"])

    def test_declared_but_missing_joint_states_fails_closed(self):
        node = FakeNode()
        node.joint_state_cached = lambda: {"available": False}
        result = self._gate(node, make_rdcd()).check_for_motion()
        self.assertFalse(result["allow"])


class TestRdcdMotionRequirements(unittest.TestCase):
    def test_required_for_motion(self):
        yaml = """
schema_version: 0.2
robot:
  id: r
  name: R
capabilities:
  diagnostics:
    topic: /diagnostics
    message_type: diagnostic_msgs/msg/DiagnosticArray
    required_for_motion: true
  imu:
    topic: /imu/data
    message_type: sensor_msgs/msg/Imu
"""
        r = rdcd.Rdcd.from_dict(rdcd.parse_rdcd_yaml(yaml))
        self.assertEqual(r.required_for_motion(), ["diagnostics"])
        self.assertTrue(r.get("diagnostics").required_for_motion)
        self.assertFalse(r.get("imu").required_for_motion)

    def test_validate_rdcd_accepts_valid_document(self):
        self.assertEqual(rdcd.validate_rdcd(rdcd.parse_rdcd_yaml(MINI_PUPPER_YAML)), [])

    def test_validate_rdcd_reports_all_problems(self):
        bad = {
            "schema_version": "9.9",
            "robot": {},
            "capabilities": {"x": {"topic": "/t"}},
        }
        errs = rdcd.validate_rdcd(bad)
        self.assertTrue(any("schema_version" in e for e in errs))
        self.assertTrue(any("robot.id" in e for e in errs))
        self.assertTrue(any("message_type" in e for e in errs))

    def test_validate_rdcd_rejects_non_boolean_required_for_motion(self):
        data = rdcd.parse_rdcd_yaml(MINI_PUPPER_YAML)
        data["capabilities"]["imu"]["required_for_motion"] = "yes"
        errs = rdcd.validate_rdcd(data)
        self.assertTrue(any("required_for_motion" in e for e in errs))

    def test_schema_02_accepted(self):
        r = rdcd.Rdcd.from_dict(
            rdcd.parse_rdcd_yaml(MINI_PUPPER_YAML.replace("schema_version: 0.1", "schema_version: 0.2"))
        )
        self.assertEqual(r.robot_id, "mini_pupper_2")


class TestSafetyGateRequiredForMotion(unittest.TestCase):
    @staticmethod
    def _rdcd_with(required: set) -> rdcd.Rdcd:
        caps = {
            "diagnostics": {"topic": "/diagnostics", "message_type": "diagnostic_msgs/msg/DiagnosticArray"},
            "joint_states": {"topic": "/joint_states", "message_type": "sensor_msgs/msg/JointState"},
            "battery": {"topic": "/battery_state", "message_type": "sensor_msgs/msg/BatteryState"},
        }
        for name in required:
            caps[name]["required_for_motion"] = True
        data = {"schema_version": "0.2", "robot": {"id": "r", "name": "R"}, "capabilities": caps}
        return rdcd.Rdcd.from_dict(data)

    def _gate(self, rdcd_obj):
        return core.SafetyGate(
            FakeNode(),
            min_battery_pct=0.10,
            min_battery_v=0.0,
            max_diag_age_s=5.0,
            max_joint_age_s=1.0,
            max_battery_age_s=5.0,
            rdcd=rdcd_obj,
        )

    def test_unmarked_battery_not_required(self):
        # battery is declared but NOT marked required_for_motion → not demanded.
        rdcd_obj = self._rdcd_with({"diagnostics", "joint_states"})
        result = self._gate(rdcd_obj).check_for_motion()
        self.assertTrue(result["allow"])
        self.assertFalse(any(c["check"].startswith("battery") for c in result["checks"]))

    def test_marked_battery_required(self):
        # battery declared AND marked required → missing battery fails closed.
        rdcd_obj = self._rdcd_with({"diagnostics", "joint_states", "battery"})
        result = self._gate(rdcd_obj).check_for_motion()
        self.assertFalse(result["allow"])


class TestRdcdStrictValidation(unittest.TestCase):
    DOC = (
        "schema_version: {ver}\nrobot:\n  id: r\ncapabilities:\n  imu:\n"
        "    topic: /imu\n    message_type: sensor_msgs/msg/Imu\n{extra}"
    )

    def _load(self, ver="0.2", extra=""):
        data = rdcd.parse_rdcd_yaml(self.DOC.format(ver=ver, extra=extra))
        return rdcd.Rdcd.from_dict(data)

    def test_valid_document(self):
        r = self._load(extra="    expected_rate_hz: 50\n")
        self.assertEqual(r.get("imu").expected_rate_hz, 50.0)

    def test_version_is_not_float_collapsed(self):
        for ver in ("0.10", "0.20"):
            with self.assertRaises(rdcd.RdcdError):
                self._load(ver=ver)

    def test_invalid_expected_rate_rejected(self):
        for bad in ("-5", "0", "nan", "inf", "fast", "true"):
            with self.subTest(bad=bad), self.assertRaises(rdcd.RdcdError):
                self._load(extra=f"    expected_rate_hz: {bad}\n")

    def test_from_dict_and_validate_agree(self):
        data = rdcd.parse_rdcd_yaml(self.DOC.format(ver="0.2", extra="    expected_rate_hz: -1\n"))
        errors = rdcd.validate_rdcd(data)
        self.assertTrue(errors)
        with self.assertRaises(rdcd.RdcdError) as ctx:
            rdcd.Rdcd.from_dict(data)
        self.assertIn(errors[0], str(ctx.exception))


class TestQyroQ1RdcdFile(unittest.TestCase):
    """The shipped rdcd/qyro_q1.yaml loads and maps QYRO topics to capabilities."""

    QYRO_TOPICS = {
        "/aima/hal/joint/state": ["aimdk_msgs/msg/JointStateArray"],
        "/aima/hal/bms/state": ["aimdk_msgs/msg/Bms"],
        "/aima/hal/imu/state": ["sensor_msgs/msg/Imu"],
        "/aima/mc/locomotion/velocity": ["aimdk_msgs/msg/McLocomotionVelocity"],
        "/aima/hal/touch/state": ["aimdk_msgs/msg/TouchState"],
    }

    def _load(self) -> rdcd.Rdcd:
        path = Path(__file__).resolve().parent / "rdcd" / "qyro_q1.yaml"
        return rdcd.load_rdcd(path)

    def test_loads_and_declares_qyro_capabilities(self):
        r = self._load()
        self.assertEqual(r.robot_id, "qyro_q1")
        self.assertEqual(r.required_for_motion(), ["battery", "joint_states"])
        self.assertEqual(r.get("joint_states").topic, "/aima/hal/joint/state")
        self.assertEqual(r.get("battery").message_type, "aimdk_msgs/msg/Bms")

    def test_all_declared_capabilities_available_on_qyro(self):
        r = self._load()
        for name in r.declared():
            self.assertEqual(
                rdcd.capability_status(r, name, self.QYRO_TOPICS),
                rdcd.AVAILABLE,
                name,
            )

    def test_joint_states_type_mismatch_detected(self):
        r = self._load()
        wrong = dict(self.QYRO_TOPICS)
        wrong["/aima/hal/joint/state"] = ["sensor_msgs/msg/JointState"]
        self.assertEqual(
            rdcd.capability_status(r, "joint_states", wrong),
            rdcd.TYPE_MISMATCH,
        )


class TestQyroQ1LiveRdcdFile(unittest.TestCase):
    """rdcd/qyro_q1_live.yaml matches the topics a real Q1 unit publishes."""

    LIVE_TOPICS = {
        "/aima/hal/bms/state": ["aimdk_msgs/msg/Bms"],
        "/aima/hal/imu/imu_head": ["sensor_msgs/msg/Imu"],
        "/aima/mc/locomotion/velocity": ["aimdk_msgs/msg/McLocomotionVelocity"],
        "/aima/hal/touch/state": ["aimdk_msgs/msg/TouchState"],
    }

    def _load(self) -> rdcd.Rdcd:
        path = Path(__file__).resolve().parent / "rdcd" / "qyro_q1_live.yaml"
        return rdcd.load_rdcd(path)

    def test_declares_no_joint_states_and_uses_imu_head(self):
        r = self._load()
        self.assertEqual(r.robot_id, "qyro_q1_live")
        self.assertNotIn("joint_states", r.declared())
        self.assertEqual(r.get("imu").topic, "/aima/hal/imu/imu_head")
        self.assertEqual(r.required_for_motion(), ["battery"])

    def test_all_declared_capabilities_available_on_live_unit(self):
        r = self._load()
        for name in r.declared():
            self.assertEqual(
                rdcd.capability_status(r, name, self.LIVE_TOPICS),
                rdcd.AVAILABLE,
                name,
            )


if __name__ == "__main__":
    unittest.main(verbosity=2)
