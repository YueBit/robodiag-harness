#!/usr/bin/env python3
"""Offline unit tests for the RoboDiag deterministic core (no ROS, no network).

These cover the pieces that must be verifiable in plain CI:

- pure helpers (compact, _jsonable, flatten_numeric, stats_from_samples, _result_ok)
- HistoryStore round-trip
- TestRunner result/ok semantics, diagnostics summary, and system_health aggregation
- SafetyGate fail-closed behaviour and configurable thresholds
- the routing whitelists (JEV_ACTIONS, TEST_CATALOG, build_action_capabilities)

Only ``robodiag_core`` and ``robodiag_jev`` are imported — neither touches
rclpy, rich, or any AI client.

Usage:
    python3 -m pytest tests/test_core.py
"""

from __future__ import annotations

import json
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import robodiag_core as core
import robodiag_jev as jev
from robodiag_jev import (
    DiagnosticState,
    JevError,
    JevRouter,
    TestResult,
    ToolCall,
    parse_verification_plan,
    unmet_evidence_requirements,
    validated_verification_checks,
)


class FakeClient:
    """Scripted JevClient stand-in; returns a canned choice for one question."""

    def __init__(self, choice: str) -> None:
        self.choice = choice
        self.model = "fake"
        self.last_questions = None

    def system_one(self, state, questions):
        self.last_questions = questions
        key = next(iter(questions))
        answers = {
            key: {
                "type": "choice",
                "choice": self.choice,
                "confidence": 0.5,
                "probabilities": {self.choice: 1.0},
            }
        }
        return {"answers": answers, "model": self.model}


class FakeHealthyNode:
    def get_diagnostics(self, include_ok=False):
        return {"available": True, "last_array_age_s": 0.1, "statuses": []}

    def battery_state(self):
        return {"available": True, "age_s": 1.0, "percentage": 0.8, "voltage": 15.6}

    def joint_state_cached(self):
        return {"available": True, "age_s": 0.1, "message": {}}

    def inspect_graph(self):
        return {
            "summary": {"nodes": 5, "topics": 10, "services": 4},
            "nodes": [{"name": "n", "namespace": "/"} for _ in range(5)],
            "topics": [
                {"name": "/joint_states", "types": ["sensor_msgs/msg/JointState"]},
                {"name": "/diagnostics", "types": ["diagnostic_msgs/msg/DiagnosticArray"]},
            ],
            "services": [],
        }

    def sample_topic(self, topic, duration_s=5.0, rate_hz=5.0):
        return {
            "ok": True,
            "samples": 10,
            "effective_rate_hz": 5.0,
            "last": {"_joints": {"lf1": {"position": 0.1}}},
        }

    def sample_topics(self, topics, duration_s, rate_hz):
        return [(self.sample_topic(t), []) for t in topics]

    def inspect_ros2_control(self):
        return {"available": False, "error": "not available"}


class TestPureHelpers(unittest.TestCase):
    def test_compact_preserves_failed_status_on_truncation(self):
        value = {"ok": False, "error": "boom", "data": "x" * 20000}
        out = json.loads(core.compact(value))
        self.assertTrue(out["truncated"])
        self.assertIs(out["ok"], False)
        self.assertEqual(out["error"], "boom")

    def test_compact_preserves_ok_and_identity_on_truncation(self):
        value = {"ok": True, "test_id": "graph_health", "result": "PASS", "data": "y" * 20000}
        out = json.loads(core.compact(value))
        self.assertTrue(out["truncated"])
        self.assertIs(out["ok"], True)
        self.assertEqual(out["test_id"], "graph_health")
        self.assertEqual(out["result"], "PASS")

    def test_compact_short_value_passthrough(self):
        value = {"ok": True, "n": 1}
        self.assertEqual(core.compact(value), json.dumps(value))

    def test_jsonable_sanitises_nonfinite_floats(self):
        out = core._jsonable({"nan": float("nan"), "inf": float("inf"), "x": 1.0})
        self.assertIsNone(out["nan"])
        self.assertIsNone(out["inf"])
        self.assertEqual(out["x"], 1.0)

    def test_flatten_and_stats(self):
        samples = [
            {"a": 1, "b": {"c": 2}},
            {"a": 3, "b": {"c": 4}},
        ]
        stats = core.stats_from_samples(samples)
        self.assertEqual(stats["a"]["min"], 1.0)
        self.assertEqual(stats["a"]["max"], 3.0)
        self.assertEqual(stats["a"]["mean"], 2.0)
        self.assertEqual(stats["b.c"]["range"], 2.0)

    def test_is_constant_zero(self):
        self.assertTrue(core.is_constant_zero({"min": 0.0, "max": 0, "mean": 0.0, "std": 0.0, "range": 0.0}))
        self.assertFalse(core.is_constant_zero({"min": 0.0, "max": 1.0, "mean": 0.5, "std": 0.1, "range": 1.0}))
        self.assertFalse(core.is_constant_zero({"min": 5.0, "max": 5.0, "mean": 5.0, "std": 0.0, "range": 0.0}))
        self.assertFalse(core.is_constant_zero({"min": "n/a"}))

    def test_is_verify_request(self):
        self.assertTrue(core.is_verify_request("/verify"))
        self.assertTrue(core.is_verify_request("continue verify"))
        self.assertTrue(core.is_verify_request("Continue to verify, please"))
        self.assertTrue(core.is_verify_request("verify more"))
        self.assertTrue(core.is_verify_request("yes, keep verifying"))
        self.assertFalse(core.is_verify_request("verify the battery"))
        self.assertFalse(core.is_verify_request("anything wrong with this robot?"))
        self.assertFalse(core.is_verify_request("run system_health"))

    def test_sample_activity_summary(self):
        result = {
            "ok": True,
            "topic": "/odom",
            "samples": 24,
            "effective_rate_hz": 4.8,
            "received_rate_hz": 500.0,
            "statistics": {
                "pose.covariance[0]": {"min": 1.0, "max": 9.0, "mean": 5.0, "std": 2.0, "range": 8.0},
                "pose.covariance[1]": {"min": 0.0, "max": 0.0, "mean": 0.0, "std": 0.0, "range": 0.0},
            },
        }
        summary = core.sample_activity_summary(result)
        self.assertIn("/odom", summary)
        self.assertIn("24 samples @ 4.8 Hz", summary)
        self.assertIn("received 500.0 Hz", summary)
        self.assertIn("pose.covariance[0]", summary)
        self.assertNotIn("pose.covariance[1]", summary)  # constant zero is not "variable"
        failed = core.sample_activity_summary({"ok": False, "topic": "/odom", "error": "timeout"})
        self.assertIn("timeout", failed)

    def test_result_ok_semantics(self):
        # A completed FAIL test is meaningful evidence.
        self.assertTrue(
            core._result_ok(json.dumps({"ok": True, "test_id": "diagnostics_health", "result": "FAIL"}))
        )
        # A genuine call failure is not.
        self.assertFalse(core._result_ok(json.dumps({"ok": False, "error": "boom"})))
        self.assertFalse(core._result_ok(json.dumps({"ok": True, "error": "boom"})))
        self.assertFalse(core._result_ok("[1, 2, 3]"))
        self.assertFalse(core._result_ok("not json"))


class TestHistoryStore(unittest.TestCase):
    def test_roundtrip(self):
        with tempfile.TemporaryDirectory() as d:
            store = core.HistoryStore(Path(d) / "h.db")
            tr = TestResult(
                test_id="graph_health",
                result="PASS",
                summary="ok",
                evidence=[],
                started_at="2026-01-01T00:00:00+0000",
                duration_ms=1,
            )
            store.add(tr)
            rows = store.recent(10)
            self.assertEqual(len(rows), 1)
            self.assertEqual(rows[0]["test_id"], "graph_health")
            self.assertEqual(rows[0]["result"], "PASS")


class TestTestRunner(unittest.TestCase):
    def test_fail_counts_as_meaningful_ok(self):
        node = FakeHealthyNode()
        node.get_diagnostics = lambda include_ok=True: {
            "available": True,
            "last_array_age_s": 0.1,
            "statuses": [{"name": "ekf: odometry/filtered", "level": 2, "message": "No events recorded."}],
        }
        with tempfile.TemporaryDirectory() as d:
            runner = core.TestRunner(node, core.HistoryStore(Path(d) / "h.db"))
            res = runner.run("diagnostics_health")
        self.assertIs(res["ok"], True)
        self.assertEqual(res["result"], "FAIL")
        # Fix #7: the summary folds in the failing component name and message.
        self.assertIn("ekf", res["summary"])
        self.assertIn("No events recorded.", res["summary"])

    def test_unknown_test_id_is_a_call_failure(self):
        with tempfile.TemporaryDirectory() as d:
            runner = core.TestRunner(FakeHealthyNode(), core.HistoryStore(Path(d) / "h.db"))
            res = runner.run("does_not_exist")
        self.assertIs(res["ok"], False)
        self.assertIn("error", res)

    def test_severity_ranking(self):
        self.assertLess(core.TestRunner._severity("PASS"), core.TestRunner._severity("SKIP"))
        self.assertLess(core.TestRunner._severity("SKIP"), core.TestRunner._severity("WARN"))
        self.assertLess(core.TestRunner._severity("WARN"), core.TestRunner._severity("FAIL"))

    def test_system_health_aggregation(self):
        with tempfile.TemporaryDirectory() as d:
            runner = core.TestRunner(FakeHealthyNode(), core.HistoryStore(Path(d) / "h.db"))
            res = runner.run("system_health")
        # FakeHealthyNode: graph PASS, diagnostics PASS, battery PASS, joints
        # PASS, ros2_control SKIP → worst is SKIP (severity 1) → overall PASS.
        self.assertEqual(res["result"], "PASS")
        self.assertIs(res["ok"], True)
        self.assertIn("graph_health=PASS", res["summary"])
        self.assertIn("battery_health=PASS", res["summary"])


class TestBatteryHealth(unittest.TestCase):
    def _run(self, battery: dict) -> dict:
        node = mock.Mock()
        node.battery_state.return_value = battery
        with tempfile.TemporaryDirectory() as d:
            runner = core.TestRunner(node, core.HistoryStore(Path(d) / "h.db"))
            return runner.run("battery_health")

    def test_healthy_passes(self):
        res = self._run(
            {"available": True, "age_s": 0.5, "percentage": 0.8, "voltage": 15.6, "present": True}
        )
        self.assertEqual(res["result"], "PASS")

    def test_missing_skips(self):
        res = self._run({"available": False})
        self.assertEqual(res["result"], "SKIP")

    def test_stale_fails(self):
        res = self._run({"available": True, "age_s": 7.0, "percentage": 0.8, "voltage": 15.6})
        self.assertEqual(res["result"], "FAIL")

    def test_invalid_percentage_fails(self):
        res = self._run({"available": True, "age_s": 0.5, "percentage": None, "voltage": 15.6})
        self.assertEqual(res["result"], "FAIL")

    def test_invalid_voltage_fails(self):
        res = self._run({"available": True, "age_s": 0.5, "percentage": 0.8, "voltage": None})
        self.assertEqual(res["result"], "FAIL")

    def test_low_battery_warns(self):
        res = self._run(
            {"available": True, "age_s": 0.5, "percentage": 0.05, "voltage": 15.6, "present": True}
        )
        self.assertEqual(res["result"], "WARN")

    def test_not_present_warns(self):
        res = self._run(
            {"available": True, "age_s": 0.5, "percentage": 0.8, "voltage": 15.6, "present": False}
        )
        self.assertEqual(res["result"], "WARN")


class TestSafetyGate(unittest.TestCase):
    def _gate(self, node, **kwargs):
        return core.SafetyGate(
            node,
            min_battery_pct=0.10,
            min_battery_v=0.0,
            max_diag_age_s=5.0,
            max_joint_age_s=1.0,
            **kwargs,
        )

    def test_fail_closed_when_evidence_missing(self):
        class Empty:
            def get_diagnostics(self, include_ok=False):
                return {"available": False}

            def battery_state(self):
                return {"available": False}

            def joint_state_cached(self):
                return {"available": False}

        self.assertFalse(self._gate(Empty()).check_for_motion()["allow"])

    def test_healthy_allows(self):
        self.assertTrue(self._gate(FakeHealthyNode()).check_for_motion()["allow"])

    def test_critical_diagnostics_deny(self):
        node = FakeHealthyNode()
        node.get_diagnostics = lambda include_ok=False: {
            "available": True,
            "last_array_age_s": 0.1,
            "statuses": [{"name": "ekf", "level": core.DIAG_ERROR, "message": "No events recorded."}],
        }
        self.assertFalse(self._gate(node).check_for_motion()["allow"])

    def test_stale_battery_denies(self):
        node = FakeHealthyNode()
        node.battery_state = lambda: {"available": True, "age_s": 6.0, "percentage": 0.8, "voltage": 15.6}
        self.assertFalse(self._gate(node).check_for_motion()["allow"])

    def test_battery_age_threshold_is_configurable(self):
        node = FakeHealthyNode()
        node.battery_state = lambda: {"available": True, "age_s": 3.0, "percentage": 0.8, "voltage": 15.6}
        self.assertTrue(self._gate(node, max_battery_age_s=10.0).check_for_motion()["allow"])
        self.assertFalse(self._gate(node, max_battery_age_s=2.0).check_for_motion()["allow"])


class TestWhitelists(unittest.TestCase):
    def test_jev_actions_exclude_emergency_stop(self):
        self.assertNotIn("emergency_stop", jev.JEV_ACTIONS)

    def test_test_catalog_is_read_only(self):
        self.assertTrue(core.TEST_CATALOG)
        for spec in core.TEST_CATALOG.values():
            self.assertFalse(spec.get("writes"))

    def test_action_capabilities_only_expose_read_only_tests(self):
        caps = core.build_action_capabilities()
        self.assertIn("emergency_stop", caps)
        for test_id in core.TEST_CATALOG:
            self.assertIn(f"run_test:{test_id}", caps)

        # A write test must never appear in the ACTION registry.
        with mock.patch.dict(core.TEST_CATALOG, {"motion_test": {"name": "motion", "description": "x", "writes": True}}):
            caps2 = core.build_action_capabilities()
        self.assertNotIn("run_test:motion_test", caps2)

    def test_required_evidence_helper(self):
        self.assertEqual(len(unmet_evidence_requirements([])), 2)
        only_test = [ToolCall(tool="run_test", args={}, result="{}", ok=True)]
        unmet = unmet_evidence_requirements(only_test)
        self.assertEqual(unmet, [("sample_topic", "get_topic_snapshot")])
        # An attempted-but-failed measurement still counts as attempted so the
        # loop cannot deadlock on an unavailable topic.
        failed_sample = [
            ToolCall(tool="run_test", args={}, result="{}", ok=True),
            ToolCall(tool="sample_topic", args={}, result='{"ok": false}', ok=False),
        ]
        self.assertEqual(unmet_evidence_requirements(failed_sample), [])
        snapshot = [ToolCall(tool="get_topic_snapshot", args={}, result="{}", ok=True)]
        self.assertEqual(unmet_evidence_requirements(snapshot), [("run_test",)])

    def test_parse_verification_plan(self):
        self.assertEqual(parse_verification_plan('{"checks": [{"tool": "inspect_graph"}]}'), [{"tool": "inspect_graph"}])
        self.assertEqual(parse_verification_plan('```json\n{"checks": []}\n```'), [])
        self.assertEqual(parse_verification_plan("not json"), [])
        self.assertEqual(parse_verification_plan('{"checks": "nope"}'), [])

    def test_validated_verification_checks_fails_closed(self):
        catalog = {
            "graph_health": {"writes": False},
            "motion_test": {"writes": True},
        }
        proposals = [
            {"tool": "emergency_stop"},
            {"tool": "finalize"},
            {"tool": "does_not_exist"},
            {"tool": "run_test", "args": {"test_id": "motion_test"}},
            {"tool": "run_test", "args": {"test_id": "unknown"}},
            {"tool": "sample_topic", "args": {"topic": "/not/in/graph"}},
            {"tool": "sample_topic", "args": {"topic": "relative"}},
            {"tool": "sample_topic", "args": {"topic": "/imu/data"}},
            {"tool": "run_test", "args": {"test_id": "graph_health"}},
        ]
        checks = validated_verification_checks(
            proposals, [], catalog, {"/imu/data"}, max_checks=10
        )
        self.assertEqual(
            checks,
            [("sample_topic", {"topic": "/imu/data", "duration_s": 3.0, "rate_hz": 5.0}),
             ("run_test", {"test_id": "graph_health"})],
        )

    def test_validated_verification_checks_dedups_and_caps(self):
        catalog = {"graph_health": {"writes": False}}
        already = [ToolCall(tool="inspect_graph", args={}, result="{}", ok=True)]
        proposals = [
            {"tool": "inspect_graph"},
            {"tool": "get_diagnostics"},
            {"tool": "inspect_ros2_control"},
            {"tool": "query_history"},
        ]
        checks = validated_verification_checks(proposals, already, catalog, set(), max_checks=2)
        self.assertEqual(len(checks), 2)
        self.assertNotIn("inspect_graph", [tool for tool, _ in checks])

    def test_next_action_reports_required_categories(self):
        client = FakeClient("run_test")
        router = JevRouter(client)
        router.next_action(
            DiagnosticState(symptom="x"), allow_finalize=False, required=["run_test"]
        )
        instructions = client.last_questions["next_action"]["instructions"]
        self.assertIn("run_test", instructions)
        self.assertNotIn("finalize", client.last_questions["next_action"]["criteria"])

    def test_next_action_exclude_removes_actions(self):
        router = JevRouter(FakeClient("get_diagnostics"))
        # Excluding everything except finalize (which is gated) must raise.
        excluded = set(jev.JEV_ACTIONS) - {"finalize"}
        with self.assertRaises(JevError):
            router.next_action(DiagnosticState(symptom="x"), allow_finalize=False, exclude=excluded)

        # A normal exclusion is accepted and the scripted choice still returns.
        d = router.next_action(DiagnosticState(symptom="x"), exclude={"sample_topic"})
        self.assertEqual(d.action, "get_diagnostics")


class FakeSensorNode:
    """Returns scripted sample_topic results keyed by absolute topic name."""

    def __init__(self, **by_topic):
        self.by_topic = by_topic

    def sample_topic(self, topic, duration_s=5.0, rate_hz=5.0):
        return self.by_topic.get(topic, {"ok": False, "error": "no samples"})


    def sample_topics(self, topics, duration_s, rate_hz):
        results = []
        for topic in topics:
            sample = self.sample_topic(topic)
            frames = [(i / 10, sample["last"]) for i in range(10)] if sample["ok"] else []
            results.append((sample, sample.get("frames", frames)))
        return results


def _cmd_sample(linear_x_max: float = 0.0) -> dict:
    return {"ok": True, "last": {"linear": {"x": linear_x_max}, "angular": {"z": 0.0}}}


def _odom_motion_sample(linear_x_max: float = 0.0) -> dict:
    return {"ok": True, "last": {"twist": {"twist": _cmd_sample(linear_x_max)["last"]}}}


class TestBaselineStore(unittest.TestCase):
    def _store(self) -> core.BaselineStore:
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        return core.BaselineStore(Path(d.name) / "b.db")

    def test_observe_and_compare(self):
        b = self._store()
        for v in (30.0, 31.0, 29.0, 30.0, 31.0):
            b.observe("joint_states.rate_hz", v)
        c = b.compare("joint_states.rate_hz", 30.0)
        self.assertEqual(c["n"], 5)
        self.assertAlmostEqual(c["mean"], 30.2, places=5)
        self.assertLess(c["sigma"], 1.0)  # near the mean
        drifted = b.compare("joint_states.rate_hz", 45.0)
        self.assertGreater(drifted["sigma"], 10.0)

    def test_zero_variance_uses_std_floor(self):
        b = self._store()
        for _ in range(5):
            b.observe("m", 30.0)
        self.assertEqual(b.compare("m", 30.0)["sigma"], 0.0)
        # Tiny jitter stays below the WARN threshold; a real jump is still huge.
        self.assertLess(b.compare("m", 30.05)["sigma"], core.BASELINE_WARN_SIGMA)
        self.assertGreater(b.compare("m", 90.0)["sigma"], core.BASELINE_FAIL_SIGMA)

    def test_stats_and_clear(self):
        b = self._store()
        b.observe("a", 1.0)
        b.observe("b", 2.0)
        self.assertEqual(len(b.stats()), 2)
        b.clear()
        self.assertEqual(b.stats(), [])

    def test_rejects_nonfinite(self):
        b = self._store()
        with self.assertRaises(ValueError):
            b.observe("m", float("nan"))


class TestBaselineHealth(unittest.TestCase):
    @staticmethod
    def _joint_sample(rate: float) -> dict:
        return {"ok": True, "samples": 10, "effective_rate_hz": rate,
                "last": {"_joints": {"a": {"position": 0.0}}}}

    def _runner(self, node, baseline) -> core.TestRunner:
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        return core.TestRunner(
            node, core.HistoryStore(Path(d.name) / "h.db"), baseline=baseline
        )

    def test_received_rate_is_independent_of_old_sampling_baseline(self):
        with tempfile.TemporaryDirectory() as d:
            baseline = core.BaselineStore(Path(d) / "b.db")
            for _ in range(6):
                baseline.observe("generic:joint_states.rate_hz", 10.0)
            sample = dict(self._joint_sample(1.0), received_rate_hz=500.0)
            runner = self._runner(FakeSensorNode(**{"/joint_states": sample}), baseline)
            self.assertEqual(runner.run("joint_states_health")["result"], "PASS")
            self.assertEqual(runner.run("baseline_health")["result"], "SKIP")
            self.assertEqual(baseline.compare("generic:joint_states.received_rate_hz", 500)["mean"], 500)

    def test_not_configured_skips(self):
        node = FakeSensorNode(**{"/joint_states": self._joint_sample(30.0)})
        with tempfile.TemporaryDirectory() as d:
            runner = core.TestRunner(node, core.HistoryStore(Path(d) / "h.db"), baseline=None)
            res = runner.run("baseline_health")
        self.assertEqual(res["result"], "SKIP")

    def test_not_established_skips(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        baseline = core.BaselineStore(Path(d.name) / "b.db")
        node = FakeSensorNode(**{"/joint_states": self._joint_sample(30.0)})
        res = self._runner(node, baseline).run("baseline_health")
        self.assertEqual(res["result"], "SKIP")
        self.assertIn("Baseline not established", res["summary"])
        self.assertIn("5 more time(s)", res["summary"])

    def test_warmup_reports_remaining_runs(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        baseline = core.BaselineStore(Path(d.name) / "b.db")
        node = FakeSensorNode(**{"/joint_states": self._joint_sample(30.0)})
        runner = self._runner(node, baseline)
        for remaining in (5, 4, 3, 2, 1):
            res = runner.run("baseline_health")
            self.assertEqual(res["result"], "SKIP")
            self.assertIn(f"{remaining} more time(s)", res["summary"])
        res = runner.run("baseline_health")
        self.assertIn(res["result"], ("PASS", "WARN", "FAIL"), res["summary"])

    def test_stable_passes(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        baseline = core.BaselineStore(Path(d.name) / "b.db")
        for _ in range(6):
            baseline.observe("generic:joint_states.rate_hz", 30.0)
        node = FakeSensorNode(**{"/joint_states": self._joint_sample(30.0)})
        res = self._runner(node, baseline).run("baseline_health")
        self.assertEqual(res["result"], "PASS")

    def test_drift_fails(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        baseline = core.BaselineStore(Path(d.name) / "b.db")
        for _ in range(6):
            baseline.observe("generic:joint_states.rate_hz", 30.0)
        node = FakeSensorNode(**{"/joint_states": self._joint_sample(90.0)})
        res = self._runner(node, baseline).run("baseline_health")
        self.assertEqual(res["result"], "FAIL")
        self.assertIn("joint_states.rate_hz", res["summary"])


class TestBaselineLearning(unittest.TestCase):
    def _setup(self, rate, rdcd=None):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        baseline = core.BaselineStore(Path(d.name) / "b.db")
        node = FakeSensorNode(**{"/joint_states": {
            "ok": True, "samples": 10, "effective_rate_hz": rate,
            "last": {"_joints": {"a": {"position": 0.0}}}}})
        runner = core.TestRunner(
            node, core.HistoryStore(Path(d.name) / "h.db"), baseline=baseline, rdcd=rdcd
        )
        return baseline, runner

    def test_drifted_value_is_not_learned(self):
        baseline, runner = self._setup(90.0)
        for _ in range(6):
            baseline.observe("generic:joint_states.rate_hz", 30.0)
        for _ in range(3):
            self.assertEqual(runner.run("baseline_health")["result"], "FAIL")
        row = baseline.stats()[0]
        self.assertEqual(row["n"], 6)
        self.assertAlmostEqual(row["mean"], 30.0)

    def test_baseline_is_scoped_per_robot(self):
        from robodiag_rdcd import Rdcd
        rdcd = Rdcd.from_dict({
            "schema_version": "0.2", "robot": {"id": "bot_a"},
            "capabilities": {"joint_states": {
                "topic": "/joint_states",
                "message_type": "sensor_msgs/msg/JointState"}},
        })
        baseline, runner = self._setup(30.0, rdcd=rdcd)
        runner.run("baseline_health")
        self.assertEqual([r["metric"] for r in baseline.stats()],
                         ["bot_a:joint_states.rate_hz"])


class TestTopicResolution(unittest.TestCase):
    GRAPH = {"topics": [
        {"name": "/imu/data", "types": ["sensor_msgs/msg/Imu"]},
        {"name": "/odom", "types": ["nav_msgs/msg/Odometry"]},
        {"name": "/odom/raw", "types": ["nav_msgs/msg/Odometry"]},
        {"name": "/tf", "types": ["tf2_msgs/msg/TFMessage"]},
    ]}

    class _Node:
        def __init__(self, graph):
            self._g = graph

        def inspect_graph(self):
            return self._g

    def setUp(self):
        self.node = self._Node(self.GRAPH)

    def test_explicit_path_wins(self):
        self.assertEqual(core.resolve_topic("看看 /odom/raw", self.node), "/odom/raw")

    def test_sensor_name_resolves_topic(self):
        for q in ("IMU的实时数据怎么样", "imu data please", "惯性数据"):
            self.assertEqual(core.resolve_topic(q, self.node), "/imu/data", q)
        self.assertEqual(core.resolve_topic("里程计数据", self.node), "/odom")

    def test_unknown_question_has_no_topic(self):
        self.assertIsNone(core.resolve_topic("一共有多少话题", self.node))
        self.assertIsNone(core.resolve_topic("电池话题", self.node))  # no battery topic

    def test_rdcd_declared_topic_preferred(self):
        from robodiag_rdcd import Rdcd
        r = Rdcd.from_dict({
            "schema_version": "0.2", "robot": {"id": "r"},
            "capabilities": {"imu": {"topic": "/my/imu", "message_type": "sensor_msgs/msg/Imu"}},
        })
        self.assertEqual(core.resolve_topic("imu", self.node, r), "/my/imu")

    def test_topics_for_alias_filters_by_type_or_name(self):
        alias = core.match_sensor_alias("imu的话题是什么")
        names = [t["name"] for t in core.topics_for_alias(alias, self.GRAPH["topics"])]
        self.assertEqual(names, ["/imu/data"])
        alias = core.match_sensor_alias("里程计话题")
        names = [t["name"] for t in core.topics_for_alias(alias, self.GRAPH["topics"])]
        self.assertEqual(names, ["/odom", "/odom/raw"])

    def test_explicit_path_does_not_trigger_alias(self):
        self.assertIsNone(core.match_sensor_alias("show /imu/data"))


class TestRobotHealthQuery(unittest.TestCase):
    def test_general_health_upgrades_diagnostics(self):
        for q in ("现在机器人健康吗", "机器人正常吗", "Is the robot healthy?", "is everything ok"):
            with self.subTest(q=q):
                self.assertEqual(jev.refine_query_capability("diagnostics", q), "robot_health")
                self.assertEqual(jev.refine_query_capability(None, q), "robot_health")

    def test_specific_diagnostics_question_unchanged(self):
        for q in ("有没有报错", "any errors or warnings?", "诊断健康吗"):
            with self.subTest(q=q):
                self.assertEqual(jev.refine_query_capability("diagnostics", q), "diagnostics")

    def test_other_capabilities_untouched(self):
        self.assertEqual(jev.refine_query_capability("battery_level", "电池健康吗"), "battery_level")
        self.assertIsNone(jev.refine_query_capability(None, "一共有多少话题"))

    def test_robot_health_registered(self):
        cap = jev.QUERY_CAPABILITIES["robot_health"]
        self.assertEqual(cap.tool, "run_system_health")
        self.assertIn("system_health", core.TEST_CATALOG)


class TestOdometryVsImu(unittest.TestCase):
    @staticmethod
    def _odom(roll_deg: float = 0.0, ang_z: float = 0.0) -> dict:
        import math
        r = math.radians(roll_deg) / 2.0
        qx, qw = math.sin(r), math.cos(r)
        return {"ok": True, "samples": 10, "last": {
            "pose": {"pose": {"orientation": {"x": qx, "y": 0.0, "z": 0.0, "w": qw}}},
            "twist": {"twist": {"angular": {"z": ang_z}}},
        }}

    @staticmethod
    def _imu(roll_deg: float = 0.0, gyro_z: float = 0.0) -> dict:
        import math
        r = math.radians(roll_deg) / 2.0
        qx, qw = math.sin(r), math.cos(r)
        return {"ok": True, "samples": 10, "last": {
            "orientation": {"x": qx, "y": 0.0, "z": 0.0, "w": qw},
            "angular_velocity": {"z": gyro_z},
        }}

    def _runner(self, node) -> core.TestRunner:
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        return core.TestRunner(node, core.HistoryStore(Path(d.name) / "h.db"))

    def test_agreement_passes(self):
        node = FakeSensorNode(**{"/odom": self._odom(), "/imu/data": self._imu()})
        self.assertEqual(self._runner(node).run("odometry_vs_imu")["result"], "PASS")

    def test_disjoint_header_times_skip_even_with_simultaneous_arrival(self):
        odom, imu = self._odom(), self._imu(30)
        for sample, sec in ((odom, 10), (imu, 15)):
            sample["frames"] = [(i / 10, dict(sample["last"], header={"stamp": {"sec": sec, "nanosec": i * 100000000}}))
                                for i in range(5)]
        node = FakeSensorNode(**{"/odom": odom, "/imu/data": imu})
        self.assertEqual(self._runner(node).run("odometry_vs_imu")["result"], "SKIP")

    def test_unmatched_trailing_imu_is_not_compared(self):
        imu = self._imu(30)
        imu["frames"] = [(0.0, self._imu()["last"]), (0.1, self._imu()["last"]), (1.4, imu["last"])]
        node = FakeSensorNode(**{"/odom": self._odom(), "/imu/data": imu})
        self.assertEqual(self._runner(node).run("odometry_vs_imu")["result"], "PASS")

    def test_header_matches_despite_different_receipt_times(self):
        odom, imu = self._odom(), self._imu()
        for sample, offset in ((odom, 0), (imu, 0.6)):
            sample["frames"] = [(offset + i / 10, dict(sample["last"], header={"stamp": {"sec": 1, "nanosec": i * 100000000}}))
                                for i in range(3)]
        node = FakeSensorNode(**{"/odom": odom, "/imu/data": imu})
        self.assertEqual(self._runner(node).run("odometry_vs_imu")["result"], "PASS")

    def test_roll_mismatch_warns(self):
        node = FakeSensorNode(**{"/odom": self._odom(0.0), "/imu/data": self._imu(10.0)})
        self.assertEqual(self._runner(node).run("odometry_vs_imu")["result"], "WARN")

    def test_roll_mismatch_fails(self):
        node = FakeSensorNode(**{"/odom": self._odom(0.0), "/imu/data": self._imu(20.0)})
        self.assertEqual(self._runner(node).run("odometry_vs_imu")["result"], "FAIL")

    def test_missing_stream_skips_in_generic_mode(self):
        node = FakeSensorNode(**{"/odom": {"ok": False, "error": "no samples"}})
        self.assertEqual(self._runner(node).run("odometry_vs_imu")["result"], "SKIP")

    def test_missing_stream_fails_when_declared(self):
        import robodiag_rdcd as rdcd
        caps = {
            "odometry": rdcd.Capability("odometry", "/odom", "nav_msgs/msg/Odometry"),
            "imu": rdcd.Capability("imu", "/imu/data", "sensor_msgs/msg/Imu"),
        }
        rdcd_obj = rdcd.Rdcd("r", "R", caps)
        node = FakeSensorNode(**{"/odom": {"ok": False, "error": "no samples"}})
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        runner = core.TestRunner(
            node, core.HistoryStore(Path(d.name) / "h.db"), rdcd=rdcd_obj
        )
        self.assertEqual(runner.run("odometry_vs_imu")["result"], "FAIL")


class TestCmdVelVsMotion(unittest.TestCase):
    def _runner(self, node) -> core.TestRunner:
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        return core.TestRunner(node, core.HistoryStore(Path(d.name) / "h.db"))

    def _run(self, cmd_peak: float, odom_peak: float) -> dict:
        node = FakeSensorNode(**{
            "/cmd_vel": _cmd_sample(cmd_peak),
            "/odom": _odom_motion_sample(odom_peak),
        })
        return self._runner(node).run("cmd_vel_vs_motion")

    def test_at_rest_passes(self):
        self.assertEqual(self._run(0.0, 0.0)["result"], "PASS")

    def test_silent_command_requires_motion_evidence(self):
        for odom, expected in [(_odom_motion_sample(0.5), "WARN"), (_odom_motion_sample(), "PASS"),
                               ({"ok": False}, "SKIP"), ({"ok": True, "last": {}}, "SKIP")]:
            with self.subTest(odom=odom):
                node = FakeSensorNode(**{"/odom": odom})
                self.assertEqual(self._runner(node).run("cmd_vel_vs_motion")["result"], expected)

    def test_zero_command_does_not_imply_rest(self):
        self.assertEqual(self._run(0.0, -0.4)["result"], "WARN")

    def test_motion_between_zero_commands_is_not_ignored(self):
        cmd = _cmd_sample()
        cmd["frames"] = [(0, cmd["last"]), (0.3, cmd["last"])]
        odom = _odom_motion_sample()
        odom["frames"] = [(0, odom["last"]), (0.15, _odom_motion_sample(0.4)["last"]), (0.3, odom["last"])]
        node = FakeSensorNode(**{"/cmd_vel": cmd, "/odom": odom})
        self.assertEqual(self._runner(node).run("cmd_vel_vs_motion")["result"], "WARN")

    def test_gaps_in_commands_do_not_prove_sustained_stall(self):
        cmd = _cmd_sample(0.5)
        cmd["frames"] = [(t, cmd["last"]) for t in (0, 0.1, 0.7, 0.8)]
        node = FakeSensorNode(**{"/cmd_vel": cmd, "/odom": _odom_motion_sample()})
        self.assertEqual(self._runner(node).run("cmd_vel_vs_motion")["result"], "SKIP")

    def test_unmatched_or_brief_commands_do_not_prove_stall(self):
        for start in (0, 2):
            cmd = _cmd_sample(0.5)
            cmd["frames"] = [(start + i / 10, cmd["last"]) for i in range(3)]
            node = FakeSensorNode(**{"/cmd_vel": cmd, "/odom": _odom_motion_sample()})
            self.assertEqual(self._runner(node).run("cmd_vel_vs_motion")["result"], "SKIP")

    def test_command_without_motion_fails(self):
        self.assertEqual(self._run(0.5, 0.0)["result"], "FAIL")

    def test_under_response_warns(self):
        self.assertEqual(self._run(0.5, 0.05)["result"], "WARN")

    def test_matched_response_passes(self):
        self.assertEqual(self._run(0.5, 0.45)["result"], "PASS")


class TestPluginTests(unittest.TestCase):
    def test_register_and_run(self):
        def my_test(runner):
            return "PASS", "plugin ran", [{"source": "plugin", "metric": "x", "value": 1}]

        core.register_test("my_plugin_test", "My plugin", "desc", my_test)
        self.addCleanup(core.TEST_CATALOG.pop, "my_plugin_test", None)
        self.addCleanup(core._PLUGIN_TEST_FNS.pop, "my_plugin_test", None)
        with tempfile.TemporaryDirectory() as d:
            runner = core.TestRunner(FakeSensorNode(), core.HistoryStore(Path(d) / "h.db"))
            res = runner.run("my_plugin_test")
        self.assertEqual(res["result"], "PASS")
        self.assertEqual(res["summary"], "plugin ran")

    def test_plugin_multi_require_not_supported(self):
        import robodiag_rdcd as rdcd

        def my_test(runner):
            return "PASS", "ok", []

        core.register_test("multi_req_test", "Multi", "desc", my_test, requires=["odometry", "imu"])
        self.addCleanup(core.TEST_CATALOG.pop, "multi_req_test", None)
        self.addCleanup(core._PLUGIN_TEST_FNS.pop, "multi_req_test", None)
        partial = rdcd.Rdcd(
            "r", "R",
            {"odometry": rdcd.Capability("odometry", "/odom", "nav_msgs/msg/Odometry")},
        )
        with tempfile.TemporaryDirectory() as d:
            runner = core.TestRunner(
                FakeSensorNode(), core.HistoryStore(Path(d) / "h.db"), rdcd=partial
            )
            res = runner.run("multi_req_test")
        self.assertEqual(res["result"], "NOT_SUPPORTED")
        self.assertIn("imu", res["summary"])

    def test_load_entry_point_tests(self):
        class _EP:
            name = "fake_test"

            def load(self):
                def fn(runner):
                    return "PASS", "from entry point", []
                fn.name = "Fake"
                fn.description = "d"
                return fn

        with mock.patch("importlib.metadata.entry_points", return_value=[_EP()]):
            loaded = core.load_entry_point_tests()
        self.assertEqual(loaded, ["fake_test"])
        self.assertIn("fake_test", core.TEST_CATALOG)
        self.addCleanup(core.TEST_CATALOG.pop, "fake_test", None)
        self.addCleanup(core._PLUGIN_TEST_FNS.pop, "fake_test", None)


class TestHostResources(unittest.TestCase):
    def test_explicit_host_questions_match(self):
        for q in ("how is the CPU occupancy now", "现在CPU占用率多少", "内存还剩多少", "磁盘还剩多少空间",
                  "disk usage", "主机温度多少", "CPU温度", "what is the system load", "how hot is the jetson board"):
            self.assertTrue(core.is_host_resource_query(q), q)

    def test_robot_questions_are_not_hijacked(self):
        for q in ("motor temperature", "imu temp topic", "检查机械臂负载", "现在机器人健康吗", "imu的话题是什么",
                  "电机温度正常吗", "what is the payload", "check joint load", "battery temperature",
                  "/imu/data temperature", "温度传感器话题"):
            self.assertFalse(core.is_host_resource_query(q), q)

    def test_host_resources_reads_proc(self):
        res = core.host_resources()
        self.assertTrue(res["ok"])
        self.assertIn("load_avg", res)
        self.assertIn("memory", res)
        self.assertTrue(res["disk"] and res["disk"][0]["path"] == "/")

    def test_all_thermal_zones_are_read(self):
        class _Zone:
            def __init__(self, name, kind, raw):
                self.name, self._kind, self._raw = name, kind, raw

            def __lt__(self, other):
                return self.name < other.name

            def __truediv__(self, item):
                text = self._kind if item == "type" else self._raw
                return mock.Mock(read_text=lambda encoding=None: text)

        zones = [_Zone("thermal_zone0", "cpu-thermal", "45000\n"), _Zone("thermal_zone1", "gpu-thermal", "61500\n"),
                 _Zone("thermal_zone2", "bogus", "-300000\n")]
        with mock.patch.object(core.Path, "glob", return_value=zones):
            self.assertEqual(core._thermal_temperatures(), {"cpu-thermal": 45.0, "gpu-thermal": 61.5})


class TestJevRetryPolicy(unittest.TestCase):
    def _http_error(self, code):
        import io
        import urllib.error
        return urllib.error.HTTPError("http://x", code, "err", {}, io.BytesIO(b"{}"))

    def _call(self, code):
        client = jev.JevClient(api_key="k", base_url="http://x")
        with mock.patch("urllib.request.urlopen", side_effect=self._http_error(code)) as m, \
                mock.patch("time.sleep"):
            with self.assertRaises(jev.JevError) as ctx:
                client.system_one({}, {})
        return m.call_count, ctx.exception

    def test_auth_errors_are_fatal_and_not_retried(self):
        for code in (401, 403):
            calls, exc = self._call(code)
            self.assertEqual(calls, 1)
            self.assertTrue(exc.fatal)

    def test_other_client_errors_pause_instead_of_disabling(self):
        for code in (400, 404, 451):
            calls, exc = self._call(code)
            self.assertEqual(calls, 1)
            self.assertFalse(exc.fatal)
            self.assertGreater(exc.cooldown, 0)

    def test_rate_limit_is_retried(self):
        calls, exc = self._call(429)
        self.assertEqual(calls, 4)
        self.assertFalse(exc.fatal)

    def test_server_error_is_retried(self):
        calls, exc = self._call(503)
        self.assertEqual(calls, 4)
        self.assertFalse(exc.fatal)


class TestInterfaceShapeNormalization(unittest.TestCase):
    """Offline coverage for the message-type → canonical-shape mapping used by
    QYRO's aimdk_msgs interfaces (and, unchanged, the standard sensor_msgs)."""

    def test_joint_state_standard_parallel_arrays(self):
        joints = core.normalize_joint_sample(
            "sensor_msgs/msg/JointState",
            {"name": ["a", "b"], "position": [0.1, 0.2], "velocity": [0.0, 0.0], "effort": [1.0, 2.0]},
        )
        self.assertEqual(set(joints), {"a", "b"})
        self.assertEqual(joints["a"]["position"], 0.1)
        self.assertEqual(joints["b"]["effort"], 2.0)

    def test_joint_state_array_qyro(self):
        joints = core.normalize_joint_sample(
            "aimdk_msgs/msg/JointStateArray",
            {"joints": [
                {"name": "left_knee_joint", "position": 0.5, "velocity": 0.0, "effort": 1.5,
                 "coil_temp": 40, "motor_temp": 41, "motor_vol": 24},
                {"name": "right_knee_joint", "position": 0.6, "velocity": 0.0, "effort": 1.6,
                 "coil_temp": 42, "motor_temp": 43, "motor_vol": 24},
            ]},
        )
        self.assertEqual(set(joints), {"left_knee_joint", "right_knee_joint"})
        self.assertEqual(joints["left_knee_joint"]["coil_temp"], 40)
        self.assertEqual(joints["right_knee_joint"]["position"], 0.6)

    def test_battery_state_standard(self):
        b = core.normalize_battery_sample(
            "sensor_msgs/msg/BatteryState",
            {"percentage": 0.8, "voltage": 15.6, "present": True, "power_supply_status": 2},
        )
        self.assertEqual(b["percentage"], 0.8)
        self.assertEqual(b["voltage"], 15.6)
        self.assertEqual(b["power_supply_status"], 2)

    def test_bms_units_and_status_bits(self):
        # 35640 mV, 1500 mA charging, 83%, bit0 (charging) set.
        b = core.normalize_battery_sample(
            "aimdk_msgs/msg/Bms",
            {"voltage": 35640, "current": 1500, "remaining_capacity_percentage": 83,
             "temperature": 33.5, "status": 1},
        )
        self.assertEqual(b["voltage"], 35.64)
        self.assertEqual(b["current"], 1.5)
        self.assertEqual(b["percentage"], 0.83)
        self.assertEqual(b["power_supply_status"], 1)  # charging
        self.assertEqual(b["temperature"], 33.5)

    def test_bms_discharging_status_bit(self):
        b = core.normalize_battery_sample(
            "aimdk_msgs/msg/Bms",
            {"voltage": 30000, "current": -500, "remaining_capacity_percentage": 40, "status": 4},
        )
        self.assertEqual(b["power_supply_status"], 2)  # discharging

    def test_twist_standard(self):
        t = core.normalize_twist_sample(
            "geometry_msgs/msg/Twist",
            {"linear": {"x": 0.1, "y": 0.0, "z": 0.0}, "angular": {"x": 0.0, "y": 0.0, "z": 0.2}},
        )
        self.assertEqual(t["linear"]["x"], 0.1)
        self.assertEqual(t["angular"]["z"], 0.2)

    def test_mc_velocity_folds_onto_twist_axes(self):
        t = core.normalize_twist_sample(
            "aimdk_msgs/msg/McLocomotionVelocity",
            {"forward_velocity": 0.5, "lateral_velocity": 0.1, "angular_velocity": 0.3},
        )
        self.assertEqual(t["linear"]["x"], 0.5)
        self.assertEqual(t["linear"]["y"], 0.1)
        self.assertEqual(t["angular"]["z"], 0.3)
        self.assertNotIn("z", t["linear"])  # missing axes are omitted, not zero

    def test_unknown_type_falls_back_to_raw_twist_shape(self):
        t = core.normalize_twist_sample("", {"linear": {"x": 1.0}, "angular": {"z": 2.0}})
        self.assertEqual(t["linear"]["x"], 1.0)
        self.assertEqual(t["angular"]["z"], 2.0)


class TestQyroTypeAwareTests(unittest.TestCase):
    """Exercise the health tests against QYRO-shaped sample payloads."""

    def _run(self, test_id, node):
        from robodiag_rdcd import load_rdcd
        rdcd = load_rdcd(Path(core.__file__).parent / "rdcd" / "qyro_q1.yaml")
        # NOTE: runner.run() must stay inside the tempdir block — HistoryStore
        # opens SQLite lazily, so running after the block would hit a deleted path.
        with tempfile.TemporaryDirectory() as d:
            runner = core.TestRunner(node, core.HistoryStore(Path(d) / "h.db"), rdcd=rdcd)
            return runner.run(test_id)

    def test_expected_rate_uses_receipts_not_retained_samples(self):
        for hz, expected in [(20, "FAIL"), (249, "FAIL"), (250, "WARN"), (399, "WARN"), (400, "PASS"), (500, "PASS")]:
            with self.subTest(hz=hz):
                node = mock.Mock()
                node.sample_topic.return_value = {
                    "ok": True, "samples": 25, "effective_rate_hz": 10, "received_rate_hz": hz,
                    "type": "aimdk_msgs/msg/JointStateArray",
                    "last": {"joints": [{"name": "knee", "position": 0.5}]},
                }
                result = self._run("joint_states_health", node)
                self.assertEqual(result["result"], expected, result["summary"])
                self.assertEqual(result["evidence"][0]["value"]["received_ratio"], hz / 500)

    def test_rate_profile_overrides_and_validation(self):
        node = mock.Mock()
        node.sample_topic.return_value = dict(ok=True, samples=10, received_rate_hz=200, last={"_joints": {"a": {"position": 0}}})
        with mock.patch.dict("os.environ", ROBODIAG_RATE_FAIL_RATIO="0.2", ROBODIAG_RATE_WARN_RATIO="0.4"):
            self.assertEqual(self._run("joint_states_health", node)["result"], "PASS")
        with mock.patch.dict("os.environ", ROBODIAG_RATE_FAIL_RATIO="0.9", ROBODIAG_RATE_WARN_RATIO="0.6"):
            with self.assertRaises(ValueError):
                core.rate_thresholds()

    def test_joint_states_health_parses_joint_state_array(self):
        node = mock.Mock()
        node.sample_topic.return_value = {
            "ok": True, "type": "aimdk_msgs/msg/JointStateArray",
            "samples": 10, "effective_rate_hz": 500.0,
            "last": {"joints": [{"name": "left_knee_joint", "position": 0.5, "velocity": 0.0, "effort": 1.0}]},
        }
        res = self._run("joint_states_health", node)
        self.assertEqual(res["result"], "PASS")

    def test_battery_health_reads_bms_normalized_state(self):
        node = mock.Mock()
        node.battery_state.return_value = {
            "available": True, "age_s": 0.5, "percentage": 0.83, "voltage": 35.64,
            "present": True, "power_supply_status": 2,
        }
        res = self._run("battery_health", node)
        self.assertEqual(res["result"], "PASS")

    def test_velocity_command_health_reads_mc_velocity(self):
        node = mock.Mock()
        node.sample_topic.return_value = {
            "ok": True, "type": "aimdk_msgs/msg/McLocomotionVelocity",
            "samples": 20, "effective_rate_hz": 20.0, "statistics": {},
            "last": {"forward_velocity": 0.5, "lateral_velocity": 0.0, "angular_velocity": 0.3},
        }
        res = self._run("velocity_command_health", node)
        self.assertEqual(res["result"], "PASS")

    def test_velocity_command_health_flags_out_of_bounds_mc_velocity(self):
        node = mock.Mock()
        node.sample_topic.return_value = {
            "ok": True, "type": "aimdk_msgs/msg/McLocomotionVelocity",
            "samples": 20, "effective_rate_hz": 20.0, "statistics": {},
            "last": {"forward_velocity": 10.0, "lateral_velocity": 0.0, "angular_velocity": 0.0},
        }
        res = self._run("velocity_command_health", node)
        self.assertEqual(res["result"], "WARN")

    def test_graph_health_uses_rdcd_joint_topic(self):
        node = mock.Mock()
        node.inspect_graph.return_value = {
            "summary": {"nodes": 12, "topics": 1, "services": 0},
            "topics": [{"name": "/aima/hal/joint/state", "types": ["aimdk_msgs/msg/JointStateArray"]}],
        }
        res = self._run("graph_health", node)
        self.assertEqual(res["result"], "PASS")
        self.assertIn("/aima/hal/joint/state", res["summary"])


if __name__ == "__main__":
    unittest.main(verbosity=2)
