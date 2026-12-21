"""speed_step_planner: the flat profile by default, and it detects another trajectory publisher."""
import os

import pytest

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('autoware_planning_msgs.msg')


@pytest.fixture
def ros():
    os.environ.setdefault('ROS_DOMAIN_ID', '74')
    rclpy.init()
    yield
    rclpy.try_shutdown()


def _spin(nodes, seconds):
    import time
    from rclpy.executors import SingleThreadedExecutor
    ex = SingleThreadedExecutor()
    for n in nodes:
        ex.add_node(n)
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        ex.spin_once(timeout_sec=0.05)


def test_flat_profile_is_the_default(ros):
    from autosdv_vehicle_calibration.speed_step_planner_node import SpeedStepPlanner
    node = SpeedStepPlanner()
    try:
        assert node.flat is True
    finally:
        node.destroy_node()


def test_counts_other_trajectory_publishers(ros):
    from autoware_planning_msgs.msg import Trajectory
    from rclpy.parameter import Parameter
    from autosdv_vehicle_calibration.speed_step_planner_node import SpeedStepPlanner
    topic = '/test_speed_step/trajectory'
    node = SpeedStepPlanner(parameter_overrides=[Parameter('trajectory_topic', value=topic)])
    other = rclpy.create_node('other_planner')
    try:
        assert node.other_trajectory_publishers() == 0
        node.start()                       # its own publisher does not count
        _spin([node, other], 0.3)
        assert node.other_trajectory_publishers() == 0
        other.create_publisher(Trajectory, topic, 1)
        _spin([node, other], 1.0)
        assert node.other_trajectory_publishers() == 1
    finally:
        other.destroy_node()
        node.destroy_node()
