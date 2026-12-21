"""The mapping-bag checker on small synthetic bags written with rosbag2_py."""

import json

import pytest

rosbag2_py = pytest.importorskip('rosbag2_py')
from rclpy.serialization import serialize_message  # noqa: E402

from autosdv_map_tools import sensors, check_bag  # noqa: E402

LIDAR = sensors.LIDAR_TOPIC['robin_w']


def _msgs():
    from autoware_vehicle_msgs.msg import VelocityReport
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from sensor_msgs.msg import Imu, PointCloud2, PointField
    from tf2_msgs.msg import TFMessage
    return VelocityReport, PoseWithCovarianceStamped, TransformStamped, Imu, PointCloud2, \
        PointField, TFMessage


def write_bag(path, *, duration=70.0, vmax=0.6, time_field=True,
              tf_chain=True, imu_hz=200.0, still=10.0, imu_tf_dynamic=False):
    VelocityReport, Pose, TransformStamped, Imu, PointCloud2, PointField, TFMessage = _msgs()
    w = rosbag2_py.SequentialWriter()
    w.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    for i, (name, typ) in enumerate([
            (LIDAR, 'sensor_msgs/msg/PointCloud2'), (sensors.IMU_RAW, 'sensor_msgs/msg/Imu'),
            ('/tf_static', 'tf2_msgs/msg/TFMessage'), ('/tf', 'tf2_msgs/msg/TFMessage'),
            (sensors.VELOCITY, 'autoware_vehicle_msgs/msg/VelocityReport')]):
        w.create_topic(rosbag2_py.TopicMetadata(name=name, type=typ,
                                                serialization_format='cdr'))
    ns = lambda t: int((1000.0 + t) * 1e9)  # noqa: E731

    tf, dyn = TFMessage(), TFMessage()
    for parent, child in (('base_link', 'sensor_kit_base_link'),
                          ('sensor_kit_base_link', 'robin_w'),
                          ('sensor_kit_base_link', 'zed_imu_link')):
        if not tf_chain and child == 'zed_imu_link':
            continue
        t = TransformStamped()
        t.header.frame_id, t.child_frame_id = parent, child
        # the ZED driver publishes its camera -> IMU edge on /tf
        (dyn if imu_tf_dynamic and child == 'zed_imu_link' else tf).transforms.append(t)
    w.write('/tf_static', serialize_message(tf), ns(0.0))
    if dyn.transforms:
        w.write('/tf', serialize_message(dyn), ns(0.5))

    cloud = PointCloud2()
    cloud.header.frame_id = 'robin_w'
    names = ['x', 'y', 'z', 'intensity'] + (['timestamp'] if time_field else [])
    cloud.fields = [PointField(name=n, offset=4 * k, datatype=PointField.FLOAT32, count=1)
                    for k, n in enumerate(names)]
    imu = Imu()
    imu.header.frame_id = 'zed_imu_link'
    t = 0.0
    while t <= duration:
        if abs(t * 10 - round(t * 10)) < 1e-6:
            w.write(LIDAR, serialize_message(cloud), ns(t))
            v = VelocityReport()
            moving = still < t < duration - still
            v.longitudinal_velocity = vmax if moving else 0.0
            w.write(sensors.VELOCITY, serialize_message(v), ns(t))
        w.write(sensors.IMU_RAW, serialize_message(imu), ns(t))
        t = round(t + 1.0 / imu_hz, 6)
    del w
    (path / 'record_meta.json').write_text(json.dumps({'lidar_topic': LIDAR}))
    return str(path)


def verdict(path, **kw):
    return {name: ok for name, ok, _ in check_bag.check(check_bag.scan_bag(path), 0.8, 60.0)}


def test_good_bag_passes(tmp_path):
    rows = verdict(write_bag(tmp_path / 'good'))
    assert all(rows.values()), rows
    assert check_bag.main([str(tmp_path / 'good')]) == 0


@pytest.mark.parametrize('kw, failing', [
    (dict(vmax=1.2), 'speed <= 0.8 m/s'),
    (dict(time_field=False), 'LiDAR intensity and per-point time'),
    (dict(tf_chain=False), 'TF links LiDAR and IMU'),
    (dict(duration=40.0), 'duration >= 60 s'),
    (dict(imu_hz=50.0), 'IMU >= 100 Hz'),
    (dict(still=3.0), 'still >= 8 s at start and end'),
])
def test_each_requirement_fails_alone(tmp_path, kw, failing):
    rows = verdict(write_bag(tmp_path / 'bag', **kw))
    assert [n for n, ok in rows.items() if not ok] == [failing], rows


def test_imu_edge_on_tf_counts(tmp_path):
    rows = verdict(write_bag(tmp_path / 'bag', imu_tf_dynamic=True))
    assert all(rows.values()), rows


def test_connected_either_direction():
    edges = [('a', 'b'), ('c', 'b')]
    assert check_bag.connected(edges, 'a', 'c')
    assert not check_bag.connected(edges, 'a', 'd')
