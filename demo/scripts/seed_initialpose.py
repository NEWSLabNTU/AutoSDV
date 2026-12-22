#!/usr/bin/env python3
"""Publish an initial pose on /initialpose, the way RViz's "2D Pose Estimate" does.

The COSS bag's GNSS is single-point with about 20 m of scatter and disagrees
with the direction of travel, so letting it seed localization puts the vehicle
somewhere different on every run. This publishes a fixed pose instead, so a
replay is reproducible and needs no human at the RViz window.

The default is the pose the operator set by hand on 2026-07-28 and confirmed
against the map; NDT's align refined it to (0.117, -8.350, 9.312).

The pose initializer runs an NDT align, which needs a running /clock and a scan
NDT has already received. A fixed delay after starting the bag raced that on a
loaded host: the pose arrived about 1 s before the first cloud, the align found
"No sensor points available", and the run recorded no poses. So this waits for
/clock, then for the first message on NDT's input cloud, publishes, and repeats
until the AD API reports the localization INITIALIZED.

    python3 seed_initialpose.py                       # the recorded COSS pose
    python3 seed_initialpose.py --x 3 --y -8 --yaw 3.06
"""
import argparse
import math
import sys
import time

import rclpy
from autoware_adapi_v1_msgs.msg import LocalizationInitializationState
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2

# Operator's click, COSS map, 2026-07-28. Yaw is about 175.4 deg.
DEFAULT_X, DEFAULT_Y = -1.839, -8.280
DEFAULT_YAW = 2 * math.atan2(0.9992, 0.0397)
COV_XY, COV_YAW = 0.25, 0.06853892326654787


def main():
    p = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--x", type=float, default=DEFAULT_X)
    p.add_argument("--y", type=float, default=DEFAULT_Y)
    p.add_argument("--yaw", type=float, default=DEFAULT_YAW, help="[rad] in the map frame")
    p.add_argument("--clock-timeout", type=float, default=60.0,
                   help="[s] to wait for /clock before giving up")
    p.add_argument("--scan-topic", default="/localization/util/downsample/pointcloud",
                   help="NDT's input cloud; the pose is published only after it carries a message")
    p.add_argument("--scan-timeout", type=float, default=60.0,
                   help="[s] to wait for that cloud after /clock")
    p.add_argument("--init-timeout", type=float, default=60.0,
                   help="[s] to keep publishing until the localization is INITIALIZED")
    p.add_argument("--period", type=float, default=3.0, help="[s] between publications")
    args = p.parse_args()

    rclpy.init()
    node = Node("initialpose_seeder")
    node.set_parameters([rclpy.parameter.Parameter("use_sim_time", value=True)])
    pub = node.create_publisher(PoseWithCovarianceStamped, "/initialpose", 1)

    scans = []
    node.create_subscription(PointCloud2, args.scan_topic,
                             lambda m: scans.append(1), qos_profile_sensor_data)
    state = [None]
    node.create_subscription(
        LocalizationInitializationState, "/api/localization/initialization_state",
        lambda m: state.__setitem__(0, m.state),
        QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def wait_for(cond, timeout):
        deadline = time.time() + timeout
        while not cond() and time.time() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
        return cond()

    def fail(text):
        node.get_logger().error(text)
        node.destroy_node()
        rclpy.shutdown()
        return 1

    # Wait for the bag to start driving the clock, so the stamp is sim time.
    if not wait_for(lambda: node.get_clock().now().nanoseconds != 0, args.clock_timeout):
        return fail("no /clock after %.0f s -- is the bag playing with --clock?"
                    % args.clock_timeout)
    if not wait_for(lambda: scans, args.scan_timeout):
        return fail("no message on %s after %.0f s: NDT has nothing to align"
                    % (args.scan_topic, args.scan_timeout))
    node.get_logger().info("first cloud on %s; seeding" % args.scan_topic)

    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = "map"
    msg.pose.pose.position.x = args.x
    msg.pose.pose.position.y = args.y
    msg.pose.pose.orientation.z = math.sin(args.yaw / 2.0)
    msg.pose.pose.orientation.w = math.cos(args.yaw / 2.0)
    msg.pose.covariance[0] = COV_XY
    msg.pose.covariance[7] = COV_XY
    msg.pose.covariance[35] = COV_YAW

    initialized = lambda: state[0] == LocalizationInitializationState.INITIALIZED  # noqa: E731
    deadline = time.time() + args.init_timeout
    tries = 0
    while not initialized() and time.time() < deadline:
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        tries += 1
        node.get_logger().info(
            "published /initialpose at (%.3f, %.3f) yaw %.1f deg (try %d)"
            % (args.x, args.y, math.degrees(args.yaw), tries))
        wait_for(initialized, args.period)
    if not initialized():
        return fail("localization not INITIALIZED %.0f s after the first pose (%d tries)"
                    % (args.init_timeout, tries))
    node.get_logger().info("localization INITIALIZED after %d tr%s"
                           % (tries, "y" if tries == 1 else "ies"))
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
