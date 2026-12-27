#!/usr/bin/env python3
"""Read-only, short-window check of a running NDT or CUDA NDT localization stack."""

import argparse
from dataclasses import dataclass, field
import math
import struct
import sys
import time

from health import oc_counters, rate_stats, read
from preflight import FAIL, INIT_STATES, PASS, POSE_HZ, SKIP, WARN, rate_level

INPUT = '/sensing/lidar/concatenated/pointcloud'
MAP = '/map/pointcloud_map'
INIT = '/api/localization/initialization_state'
RAW = ('/sensing/lidar/iv_points', '/sensing/lidar/velodyne_points',
       '/sensing/lidar/bf_lidar/points_raw')

# Check both inputs to localization before judging the estimates. Rates are
# screening thresholds in Hz, not driver specifications. EKF follows preflight.
# IMU and twist follow waypoint_preflight, velocity follows topics.yaml.
STAGES = {
    'Raw LiDAR': ((1, 5), 'Check the driver and sensor link.'),
    'Input cloud': ((1, 5), 'Check the configured input_pointcloud and LiDAR concatenation.'),
    'Filtered cloud': ((1, 5), 'Check the crop, voxel and downsample filters.'),
    'IMU': ((20, 30), 'Check the IMU source, imu_corrector, TF and QoS.'),
    'Velocity': ((1, 5), 'Check velocity_status from the vehicle interface or player.'),
    'Twist': ((5, 10), 'Check gyro_odometer and IMU/velocity time alignment.'),
    'NDT': ((1, 5), 'Check the pose prior, scan matcher activation and map coverage.'),
    'EKF': (POSE_HZ, 'Check pose and twist inputs to the EKF.'),
}


def raw_topic(request, input_topic, published):
    """Only infer a driver for the standard concatenation path."""
    if request != 'auto':
        return request
    candidates = [t for t in RAW if t in published]
    if input_topic == INPUT and len(candidates) == 1:
        return candidates[0]
    return None


def cloud_header(buf):
    """Read Header and dimensions without deserializing the PointCloud2 array."""
    if buf[:2] not in (b'\x00\x00', b'\x00\x01'):
        raise ValueError('expected ROS 2 CDR')
    order = '<' if buf[1] else '>'
    sec, ns, size = struct.unpack_from(order + 'iII', buf, 4)
    if ns >= 10**9 or size < 2 or size > len(buf) - 16 or buf[15 + size] != 0:
        raise ValueError('invalid cloud frame')
    frame = buf[16:15 + size].decode()
    height, width = struct.unpack_from(order + 'II', buf, (16 + size + 3) & ~3)
    return sec + ns * 1e-9, frame, height * width


@dataclass
class Stream:
    topic: str
    times: list = field(default_factory=list)
    frame: str = ''
    error: str = ''
    max_age: float = -math.inf
    last_stamp: float = 0.0

    def sample(self, receipt, stamp, frame, points=None):
        self.times.append(receipt)
        self.frame = frame
        self.max_age = max(self.max_age, receipt - stamp)
        if points == 0:
            self.error = 'empty point cloud'
        elif stamp <= 0 or stamp > receipt + 0.1:
            self.error = 'invalid/future stamp (check clocks)'
        self.last_stamp = stamp

    def check(self, start, end, publishers, limits, timeout):
        if self.error:
            return FAIL, self.error
        if not self.times:
            return FAIL, ('no publisher' if not publishers else 'publisher present, no samples')
        stats = rate_stats(self.times, start, end, bin_s=end - start)
        hz = stats['n'] / (end - start)
        # Discovery has already finished. Include silence before the first sample.
        gap = max(self.times[0] - start, stats['max_gap_s'] or 0)
        detail = f'{hz:6.2f} Hz  max gap {gap:.3f}s  max age {self.max_age:.3f}s'
        if max(gap, self.max_age, end - self.last_stamp) > timeout:
            return FAIL, detail + ' (stale or interrupted)'
        return rate_level(hz, limits), detail


def evaluate(streams, pubs, start, end, timeout, state):
    """Return ordered (level, stage, evidence, next check) rows."""
    init = state['init']
    for name, (limits, hint) in STAGES.items():
        if name == 'NDT':
            yield (*state['map'], f'Check {MAP}, map frame and transient-local QoS.')
            yield (PASS if init == 'INITIALIZED' else FAIL, 'Initialization',
                   init or 'no state received', f'Check {INIT} and the initial pose.')
        if name not in streams:
            yield SKIP, name, 'raw probe disabled or no unique driver selected', ''
            continue
        stream = streams[name]
        if name in ('NDT', 'EKF') and init != 'INITIALIZED' and not stream.times:
            yield SKIP, name, 'waiting for initialization', ''
            continue
        level, detail = stream.check(start, end, pubs[name], limits, timeout)
        yield level, name, f'{detail}  {stream.topic}', hint
        if name in state['missing_tf']:
            yield (FAIL, 'Sensor TF', f'{stream.frame or "<empty>"} -> base_link',
                   'Check the sensor frame and static transforms to base_link.')
    if init == 'INITIALIZED':
        yield (PASS if state['map_tf'] else FAIL, 'Vehicle TF', 'map -> base_link',
               'Check the localization TF publisher.')


def counters():
    """Optional host-wide evidence. A delta cannot identify the affected topic."""
    values = oc_counters()
    udp = [line.split() for line in (read('/proc/net/snmp') or '').splitlines()
           if line.startswith('Udp:')]
    if len(udp) == 2:
        drops = dict(zip(*udp)).get('RcvbufErrors', '')
        if drops.isdigit():
            values['UDP RcvbufErrors'] = int(drops)
    return values


def collect(args):
    import rclpy
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener
    from autoware_adapi_v1_msgs.msg import LocalizationInitializationState
    from autoware_vehicle_msgs.msg import VelocityReport
    from geometry_msgs.msg import PoseWithCovarianceStamped, TwistWithCovarianceStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, PointCloud2

    rclpy.init(args=[])
    node = rclpy.create_node('localization_check', enable_rosout=False,
                             parameter_overrides=[Parameter('use_sim_time', value=args.use_sim_time)])
    streams = {}
    state = {'map': (FAIL, 'Map', 'no map received'), 'init': None}
    sampling = False

    previous = None

    def now():
        nonlocal previous
        current = node.get_clock().now().nanoseconds * 1e-9
        if previous is not None and current < previous:
            state['clock_reset'] = True
        previous = current
        return current

    def spin(seconds):
        deadline = time.monotonic() + seconds
        while (left := deadline - time.monotonic()) > 0:
            rclpy.spin_once(node, timeout_sec=min(left, .1))

    def receive_map(buf):
        try:
            _, frame, count = cloud_header(buf)
            state['map'] = (PASS if frame == 'map' and count else FAIL,
                            'Map', f'{count} points in frame {frame!r}')
        except (struct.error, ValueError):
            state['map'] = FAIL, 'Map', 'invalid PointCloud2 header'

    def receive_init(msg):
        state['init'] = INIT_STATES.get(msg.state, 'UNKNOWN')

    def watch(name, topic, msg_type):
        stream = streams[name] = Stream(topic)
        cloud = msg_type is PointCloud2

        def receive(msg):
            if not sampling:
                return
            if cloud:
                try:
                    stream.sample(now(), *cloud_header(msg))
                except (struct.error, ValueError):
                    stream.error = 'invalid PointCloud2 header'
            else:
                stamp = msg.header.stamp
                stream.sample(now(), stamp.sec + stamp.nanosec * 1e-9, msg.header.frame_id)

        node.create_subscription(msg_type, topic, receive,
                                 cloud_qos if cloud else qos_profile_sensor_data, raw=cloud)

    try:
        tf = Buffer()
        TransformListener(tf, node)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        cloud_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        node.create_subscription(PointCloud2, MAP, receive_map, latched, raw=True)
        node.create_subscription(LocalizationInitializationState, INIT, receive_init, latched)
        watch('Input cloud', args.input_pointcloud, PointCloud2)
        watch('Filtered cloud', '/localization/util/downsample/pointcloud', PointCloud2)
        watch('IMU', '/sensing/imu/imu_data', Imu)
        watch('Velocity', '/vehicle/status/velocity_status', VelocityReport)
        watch('Twist', '/localization/twist_estimator/twist_with_covariance', TwistWithCovarianceStamped)
        watch('NDT', '/localization/pose_estimator/pose_with_covariance', PoseWithCovarianceStamped)
        watch('EKF', '/localization/kinematic_state', Odometry)
        spin(1.5)
        published = [t for t in RAW if node.count_publishers(t)]
        raw = raw_topic(args.raw_topic, args.input_pointcloud, published)
        if raw:
            watch('Raw LiDAR', raw, PointCloud2)
        spin(1.0)
        before = counters()
        start = now()
        sampling = True
        spin(args.window)
        end = now()
        after = counters()
        pubs = {name: node.count_publishers(s.topic) for name, s in streams.items()}
        state['missing_tf'] = {
            name for name, s in streams.items()
            if s.times and name in ('Raw LiDAR', 'Input cloud', 'Filtered cloud', 'IMU')
            and (not s.frame or not tf.can_transform('base_link', s.frame, Time()))
        }
        state['map_tf'] = tf.can_transform('map', 'base_link', Time())
        return streams, pubs, start, end, state, before, after
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--window', type=float, default=5., help='wall seconds after discovery')
    parser.add_argument('--timeout', type=float, default=1., help='maximum gap or age in ROS seconds')
    parser.add_argument('--input-pointcloud', default=INPUT, help='localization input_pointcloud')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--raw-topic', default='auto', help='driver PointCloud2 topic to require')
    group.add_argument('--no-raw', dest='raw_topic', action='store_const', const=None,
                       help='skip the extra raw cloud subscription')
    parser.add_argument('--use-sim-time', action='store_true', help='use /clock for bag replay')
    args = parser.parse_args(argv)
    if not (1 <= args.window < math.inf and 0 < args.timeout < math.inf):
        parser.error('use a window of at least one second and a positive finite timeout')
    print(f'Discovering publishers, then sampling for {args.window:g} s...', flush=True)
    streams, pubs, start, end, state, before, after = collect(args)
    if end <= start or state.get('clock_reset') or (args.use_sim_time and start == 0):
        print('FAIL  Clock: check /clock, paused playback or a replay loop.')
        return 1
    rows = list(evaluate(streams, pubs, start, end, args.timeout, state))
    for level, name, detail, _ in rows:
        print(f'{level:4}  {name:15}  {detail}')
    for key in sorted(before.keys() & after.keys()):
        delta = after[key] - before[key]
        if delta > 0:
            print(f'WARN  Host counter {key} increased by {delta}')
    for level, name, _, hint in rows:
        if level == FAIL:
            print(f'First failed check: {name}. {hint}')
            return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
