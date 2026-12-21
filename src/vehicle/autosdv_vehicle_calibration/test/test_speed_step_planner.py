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


def _mode(mode):
    from autoware_adapi_v1_msgs.msg import OperationModeState
    return OperationModeState(mode=mode)


def test_schedule_does_not_run_before_start(ros):
    """Already AUTONOMOUS during the discovery wait: the first step keeps its full hold."""
    from autoware_adapi_v1_msgs.msg import OperationModeState
    from autosdv_vehicle_calibration.speed_step_planner_node import SpeedStepPlanner
    node = SpeedStepPlanner()
    clock = [100.0]
    node.now_sec = lambda: clock[0]
    try:
        node.on_mode(_mode(OperationModeState.AUTONOMOUS))
        assert node.state == 'idle'
        clock[0] = 102.0                   # the discovery wait
        node.start()
        assert node.state == 'running'
        assert node.t_start == 102.0
        node.on_mode(_mode(OperationModeState.STOP))
        assert node.state == 'idle'
        clock[0] = 110.0                   # a later engage restarts it
        node.on_mode(_mode(OperationModeState.AUTONOMOUS))
        assert (node.state, node.t_start) == ('running', 110.0)
    finally:
        node.destroy_node()


def test_start_without_autonomous_waits(ros):
    from autosdv_vehicle_calibration.speed_step_planner_node import SpeedStepPlanner
    node = SpeedStepPlanner()
    try:
        node.start()
        assert node.state == 'idle'
    finally:
        node.destroy_node()


def test_publisher_appearing_later_stops_the_planner(ros):
    from autoware_planning_msgs.msg import Trajectory
    from nav_msgs.msg import Odometry
    from rclpy.parameter import Parameter
    from autosdv_vehicle_calibration.speed_step_planner_node import SpeedStepPlanner
    topic = '/test_speed_step/late_trajectory'
    node = SpeedStepPlanner(parameter_overrides=[Parameter('trajectory_topic', value=topic)])
    other = rclpy.create_node('late_planner')
    sent = []
    try:
        node.start()
        node.pub_traj.publish = sent.append
        node.on_odom(Odometry())
        node.on_timer()
        assert len(sent) == 1 and not node.conflict
        other.create_publisher(Trajectory, topic, 1)
        _spin([node, other], 1.0)
        assert node.conflict
        sent.clear()
        node.on_odom(Odometry())
        node.on_timer()
        assert sent == []                  # never publishes against the other one
    finally:
        other.destroy_node()
        node.destroy_node()
