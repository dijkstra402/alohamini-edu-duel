import math
from collections import deque
from types import SimpleNamespace
from unittest.mock import Mock

from alohamini_navigation.scan_gate import ScanGate, moved
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


def test_initial_scan_is_retried_until_slam_acknowledges_a_map():
    gate = SimpleNamespace(
        poses=deque([(1_000_000_000, (0.0, 0.0, 0.0))]),
        previous=None,
        last_stamp=None,
        mapping_ready=False,
        stationary_only=False,
        publisher=Mock(),
        distance=0.05,
        heading=0.05,
    )
    scan = LaserScan()
    scan.header.stamp.sec = 1
    ScanGate.scan(gate, scan)
    scan.header.stamp.nanosec = 20_000_000
    ScanGate.scan(gate, scan)
    assert gate.publisher.publish.call_count == 2
    gate.mapping_ready = True
    scan.header.stamp.nanosec = 40_000_000
    ScanGate.scan(gate, scan)
    assert gate.publisher.publish.call_count == 2


def test_motion_gate_keeps_pure_rotation_without_stationary_duplicate_scans():
    assert moved(None, (0, 0, 0))
    assert moved((0, 0, 0), (0, 0, 0.06))
    assert moved((0, 0, 0), (0.06, 0, 0))
    assert not moved((0, 0, 0), (0.01, 0.01, 0.01))
    assert not moved((0, 0, math.pi - 0.01), (0, 0, -math.pi + 0.01))


def test_stationary_scan_requires_settling_and_pose_after_the_last_beam():
    gate = SimpleNamespace(
        poses=deque([(1_000_000_000, (0.0, 0.0, 0.4))]),
        previous=(0.0, 0.0, 0.0),
        last_stamp=None,
        mapping_ready=True,
        stationary_only=True,
        stationary_since=None,
        pending=None,
        publisher=Mock(),
        distance=0.05,
        heading=0.05,
    )
    scan = LaserScan()
    scan.header.stamp.sec = 1
    scan.scan_time = 0.10
    ScanGate.scan(gate, scan)
    gate.stationary_since = 800_000_000
    ScanGate.scan(gate, scan)
    gate.publisher.publish.assert_not_called()
    assert gate.pending is None

    gate.stationary_since = 600_000_000
    ScanGate.scan(gate, scan)
    gate.publisher.publish.assert_not_called()
    assert gate.pending is scan

    gate.poses.append((1_110_000_000, (0.0, 0.0, 0.4)))
    ScanGate.scan(gate, scan)
    gate.publisher.publish.assert_called_once_with(scan)
    assert gate.last_stamp == 1_000_000_000


def test_stationary_scan_drops_pending_frame_if_motion_resumes():
    odom = Odometry()
    odom.child_frame_id = "base_link"
    odom.header.stamp.sec = 1
    odom.header.stamp.nanosec = 90_000_000
    odom.pose.pose.orientation.w = 1.0
    odom.twist.twist.angular.z = 0.2
    gate = SimpleNamespace(
        poses=deque([(1_060_000_000, (0.0, 0.0, 0.0))]),
        stationary_only=True,
        stationary_since=600_000_000,
        pending=LaserScan(),
        scan=Mock(),
    )
    ScanGate.odom(gate, odom)
    assert gate.stationary_since is None
    assert gate.pending is None
    gate.scan.assert_not_called()
