"""Deterministic ROS adapter tests; no DDS graph or hardware required."""
import unittest
from unittest.mock import Mock, patch

try:
    import rclpy  # noqa: F401
except ImportError:
    raise unittest.SkipTest("ROS 2 is not installed")

from geometry_msgs.msg import Twist

import robodiag_ros2 as ros


class TestSampling(unittest.TestCase):
    def test_shared_window_counts_before_downsampling_and_resets(self):
        collectors = {t: ros._TopicCollector("geometry_msgs/msg/Twist") for t in ("/a", "/b")}
        node = Mock(rdcd=None)
        node._dynamic_subscription.side_effect = lambda t: (collectors[t], collectors[t].type_name, None)
        msg = Twist()
        with patch.object(ros, "time") as clock:
            clock.monotonic.return_value = 100.0

            def deliver(duration):
                self.assertEqual(duration, 1.0)
                for i in range(501):
                    clock.monotonic.return_value = 100 + i / 500
                    collectors["/a"].on_message(msg)
                    if i % 5 == 0:
                        collectors["/b"].on_message(msg)

            clock.sleep.side_effect = deliver
            (a, frames), (b, _) = ros.HarnessNode.sample_topics(node, ("/a", "/b"), 1, 10)
            self.assertEqual(a["received_rate_hz"], 500)
            self.assertEqual(b["received_rate_hz"], 100)
            self.assertEqual(a["effective_rate_hz"], 10)
            self.assertEqual(len(frames), 10)
            self.assertEqual(ros._fmt_joint_state_rate(a), "/a: 500.0 Hz\nReceived: 500 over 1.0 s")
            clock.sleep.side_effect = None
            (empty, frames), = ros.HarnessNode.sample_topics(node, ("/a",), 1, 10)
            self.assertFalse(empty["ok"])
            self.assertEqual(empty["received"], 0)
            self.assertEqual(frames, [])
