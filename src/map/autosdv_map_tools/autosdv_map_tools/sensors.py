"""The sensor topics the mapping tools record and check, and each car's LiDAR family.

The topics are what the drivers actually publish (pointcloud_preprocessor.launch.py's
LIDAR_TOPICS, imu.launch.xml), not the launch-argument defaults that override them.
A car's LiDAR family comes from its individual_params preset (sensor_suite), the same
file autosdv.launch.yaml includes for vehicle_id:=<car>.
"""

import os
from typing import Optional

import yaml

SENSORS = ('vlp16', 'robin_w')

LIDAR_TOPIC = {
    'vlp16': '/sensing/lidar/velodyne_points',
    'robin_w': '/sensing/lidar/iv_points',
}
LIDAR_FRAME = {'vlp16': 'vlp16', 'robin_w': 'robin_w'}

IMU_RAW = '/sensing/camera/zedxm/imu/data'
IMU = '/sensing/imu/imu_data'
VELOCITY = '/vehicle/status/velocity_status'
TWIST = '/sensing/vehicle_velocity_converter/twist_with_covariance'


def sensor_of_suite(suite: str) -> str:
    """The LiDAR family of a sensor_suite (vlp16_zed -> vlp16, robin_zed -> robin_w)."""
    if suite.startswith('vlp16'):
        return 'vlp16'
    if suite.startswith('robin'):
        return 'robin_w'
    raise ValueError(f"sensor_suite '{suite}' has no LiDAR the mapping tools are set up for "
                     f"({', '.join(SENSORS)})")


def preset_path(vehicle_id: str) -> str:
    """individual_params/config/<vehicle_id>/autosdv.preset.yaml, installed."""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('individual_params'), 'config',
                        vehicle_id, 'autosdv.preset.yaml')


def preset_suite(path: str) -> Optional[str]:
    """The sensor_suite default of an autosdv.preset.yaml launch file, or None."""
    with open(path) as f:
        doc = yaml.safe_load(f) or {}
    for item in doc.get('launch', []) or []:
        a = item.get('arg', {}) if isinstance(item, dict) else {}
        if a.get('name') == 'sensor_suite':
            return str(a.get('default', ''))
    return None


def sensor_of_vehicle(vehicle_id: str, path: Optional[str] = None) -> str:
    path = path or preset_path(vehicle_id)
    if not os.path.isfile(path):
        raise ValueError(f'no preset for vehicle_id {vehicle_id!r} ({path})')
    suite = preset_suite(path)
    if not suite:
        raise ValueError(f'{path} sets no sensor_suite')
    return sensor_of_suite(suite)
