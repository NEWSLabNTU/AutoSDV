"""`just map record`: a mapping bag, or a run bag with the localization output.

    record --vehicle-id car_b [--kind map|run] [--map DIR] [--name NAME]
           [--out-dir rosbags] [--sensor vlp16|robin_w] [--no-check]

Wraps `ros2 bag record` with the topic lists in config/record/ (the test keeps them
equal): map_topics.txt for a mapping drive, run_topics.txt for a run on a map. Run it
in a second terminal while the stack runs in the first (`just map stack VEHICLE_ID`
for a mapping drive). Ctrl-C stops the recording; a mapping bag is then checked at
once (`check_bag`), so a bag GLIM cannot use is found at the site, not afterwards.

The LiDAR topic follows the car's LiDAR family, read from its individual_params
preset (sensor_suite); --sensor overrides it. Besides the topics, the bag carries a
latched /map_tools/record_meta (JSON: kind, vehicle, LiDAR, AutoSDV commit, and for a
run the map folder's hash), also written beside it as record_meta.json.
"""

import argparse
import json
import os
import signal
import subprocess
import sys
import time

from autosdv_map_tools import mapdir, sensors

META_TOPIC = '/map_tools/record_meta'
SIDECAR = 'record_meta.json'

# a run on a map: besides the sensors, the localization, its NDT internals, the initial
# pose, the route, the operation mode, the control output and the plan
RUN_EXTRA = [
    '/localization/kinematic_state',
    '/localization/pose_estimator/pose_with_covariance',
    '/localization/pose_estimator/transform_probability',
    '/localization/pose_estimator/nearest_voxel_transformation_likelihood',
    '/localization/pose_estimator/iteration_num',
    '/api/localization/initialization_state',
    '/api/routing/state',
    '/api/operation_mode/state',
    '/control/command/control_cmd',      # the control output: speed, acceleration, steering
    '/vehicle/status/steering_status',
    '/planning/scenario_planning/trajectory',   # the plan the controller follows
    '/api/fail_safe/mrm_state',           # an emergency stop and its reason
    '/planning/mission_planning/route',   # each route's goal
    '/initialpose',                       # a pose set in RViz
    '/api/planning/velocity_factors',     # why planning slows or holds the car
    '/planning/scenario_planning/max_velocity',   # the speed limit in force (autosdv_speed_limit, RViz)
    '/api/planning/steering_factors',
    '/map/pointcloud_map',                # the map, for the scan-to-map measure
    '/localization/util/downsample/pointcloud',  # NDT's own input: the scan-to-map measure
]


def topics_for(kind: str, sensor: str):
    base = [sensors.LIDAR_TOPIC[sensor], sensors.IMU_RAW, sensors.IMU, '/tf_static', '/tf',
            sensors.VELOCITY, sensors.TWIST]
    if kind == 'map':
        return base
    return base + RUN_EXTRA


def build_meta(kind, vehicle_id, sensor, map_dir=None):
    meta = {'kind': kind, 'vehicle_id': vehicle_id, 'sensor': sensor,
            'lidar_topic': sensors.LIDAR_TOPIC[sensor], 'autosdv': mapdir.git_rev(),
            'time': time.strftime('%Y-%m-%dT%H:%M:%S%z')}
    if map_dir:
        meta['map_dir'] = os.path.abspath(map_dir)
        meta['map_hash'] = mapdir.folder_hash(map_dir)
    return meta


def meta_publisher(meta_json: str):
    import rclpy
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('map_tools_record')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    pub = node.create_publisher(String, META_TOPIC, latched)
    node.create_timer(1.0, lambda: pub.publish(String(data=meta_json)))
    pub.publish(String(data=meta_json))
    return node


def main(argv=None):
    ap = argparse.ArgumentParser(prog='record', description='Record a mapping or run bag.')
    ap.add_argument('--vehicle-id', required=True,
                    help='the car (individual_params/config/<vehicle_id>/), for its LiDAR')
    ap.add_argument('--sensor', choices=sensors.SENSORS,
                    help="the LiDAR family (default: from the car's preset sensor_suite)")
    ap.add_argument('--kind', choices=('map', 'run'), default='map',
                    help='map: a mapping drive (default); run: a run on a map')
    ap.add_argument('--map', dest='map_dir', help='run: the map folder the stack loaded')
    ap.add_argument('--name', default='', help='bag name (default: kind and time)')
    ap.add_argument('--out-dir', default='rosbags')
    ap.add_argument('--no-check', action='store_true', help='skip the check after recording')
    args = ap.parse_args(argv)

    if args.kind == 'run' and not args.map_dir:
        print('record: a run bag needs --map DIR, the folder the stack loaded',
              file=sys.stderr)
        return 2
    try:
        sensor = args.sensor or sensors.sensor_of_vehicle(args.vehicle_id)
    except (ValueError, LookupError) as e:
        print(f'record: {e}; pass --sensor', file=sys.stderr)
        return 2
    meta = build_meta(args.kind, args.vehicle_id, sensor, args.map_dir)
    name = args.name or f'{args.kind}_{time.strftime("%Y%m%d_%H%M%S")}'
    out = os.path.join(args.out_dir, name)
    if os.path.exists(out):
        print(f'record: {out} exists; pick another --name', file=sys.stderr)
        return 2
    os.makedirs(args.out_dir, exist_ok=True)

    node = meta_publisher(json.dumps(meta, sort_keys=True))
    import rclpy
    cmd = ['ros2', 'bag', 'record', '-o', out, *topics_for(args.kind, sensor), META_TOPIC]
    print(f'{args.kind} bag, {args.vehicle_id} ({sensor}) -> {out}')
    if args.kind == 'map':
        # GLIM's map origin is the car's pose when the bag starts
        print('drive: 10 s still where the map origin should be, the site at <= 0.8 m/s '
              'closing the loop twice, 10 s still; then Ctrl-C')
    else:
        print('run: start this before the 2D Pose Estimate, so the bag holds the '
              'initialization; Ctrl-C when the run ends')
    proc = subprocess.Popen(cmd, start_new_session=True)
    stop = {'now': False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(now=True))
    signal.signal(signal.SIGTERM, lambda *_: stop.update(now=True))
    try:
        while proc.poll() is None and not stop['now']:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGINT)
            try:
                proc.wait(30)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
        node.destroy_node()
        rclpy.try_shutdown()
    if not os.path.isdir(out):
        print('record: nothing was recorded', file=sys.stderr)
        return 1
    with open(os.path.join(out, SIDECAR), 'w') as f:
        json.dump(meta, f, indent=2, sort_keys=True)
    if args.kind == 'map' and not args.no_check:
        from autosdv_map_tools import check_bag
        print()
        return check_bag.main([out])
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
