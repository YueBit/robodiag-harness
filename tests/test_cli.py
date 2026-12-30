"""ROS adapter tests using a local fake graph, without starting DDS."""
import io
import json
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest.mock import Mock, patch

try:
    import rclpy  # noqa: F401
except ImportError:
    raise unittest.SkipTest("ROS 2 is not installed")

import robodiag_ros2 as ros


class TestCLI(unittest.TestCase):
    def test_batch_json_and_exit_codes(self):
        catalog = {"graph_health": {}, "system_health": {}, "write_plugin": {"writes": True}}
        with tempfile.TemporaryDirectory() as d, patch.object(ros, "TEST_CATALOG", catalog), \
                patch.object(ros, "host_resources", return_value={}), patch.object(ros, "play_banner") as banner:
            runner = ros.TestRunner(None, ros.HistoryStore(Path(d) / "db", device_id="unit-1"))
            report = Path(d) / "report.md"
            for state, ok, code in [("PASS", True, 0), ("WARN", True, 1), ("FAIL", False, 2),
                                    ("FAIL", True, 3), ("SKIP", True, 4)]:
                with self.subTest(state=state, ok=ok):
                    stdout = io.StringIO()
                    row = dict(test_id="graph_health", result=state, summary="check", ok=ok, evidence=[])
                    with patch.object(runner, "run", return_value=row) as run, redirect_stdout(stdout), \
                            patch.object(ros, "_start", side_effect=lambda args, _: ros.run_batch(runner, args)):
                        status = ros.main(["--healthcheck", "--json", "--report", "md", "--report-path", str(report)])
                    data = json.loads(stdout.getvalue())
                    self.assertEqual(status, code)
                    self.assertEqual(data["meta"]["device_id"], "unit-1")
                    self.assertEqual(data["overall"], "INCONCLUSIVE" if state == "SKIP" else state)
                    self.assertIn(data["overall"], report.read_text())
                    run.assert_called_once_with("graph_health")
            banner.assert_not_called()

    def test_interactive_progress_and_summary(self):
        buf = io.StringIO()
        runner = Mock()
        runner.run.side_effect = lambda tid: dict(test_id=tid, result="SKIP", summary="not measured")
        with patch.object(ros, "console", ros.Console(file=buf, width=120, force_terminal=True, color_system=None)), \
                patch.object(ros, "TEST_CATALOG", {"imu_health": {}, "tf_health": {}}):
            ros.run_healthcheck(runner)
        output = buf.getvalue()
        self.assertIn("1/2", output)
        self.assertIn("INCONCLUSIVE", output)
        self.assertIn("Coverage: 0% (0/2)", output)

    def test_doctor_detects_missing_packages_and_clock_skew(self):
        node = Mock()
        node.rdcd = ros.resolve_rdcd("qyro_q1")
        node.inspect_graph.return_value = {"summary": {"nodes": 1, "topics": 1, "services": 0},
                                           "topics": [{"name": "/tf", "types": ["tf2_msgs/msg/TFMessage"]}]}
        node.sample_tf.return_value = {"edges": [{"count": 2, "stamp_offset_s": 2.0}]}
        with patch.object(ros, "get_message", side_effect=ImportError):
            rows = {name: status for name, status, _ in ros.doctor(node)}
        for name in ("Robot discovery", "RDCD", "Message packages", "Clock sync"):
            self.assertEqual(rows[name], "WARN")
        node.sample_tf.return_value = {"edges": [{"count": 0, "stamp_offset_s": 0}]}
        self.assertEqual(dict((k, s) for k, s, _ in ros.doctor(node))["Clock sync"], "SKIP")

    def test_no_banner_flag_and_environment(self):
        with patch.object(ros, "play_banner") as banner, patch.object(ros.rclpy, "init", side_effect=KeyboardInterrupt):
            for argv, setting in [(["--no-banner"], "0"), ([], "1")]:
                with patch.dict("os.environ", ROBODIAG_NO_BANNER=setting), self.assertRaises(KeyboardInterrupt):
                    ros.main(argv)
            banner.assert_not_called()
