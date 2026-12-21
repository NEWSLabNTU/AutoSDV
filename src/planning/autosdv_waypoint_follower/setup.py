import os
from glob import glob

from setuptools import setup

package_name = 'autosdv_waypoint_follower'


def route_files():
    out = []
    for d in sorted(glob('config/routes/*')):
        if os.path.isdir(d):
            out.append((os.path.join('share', package_name, d),
                        sorted(f for f in glob(os.path.join(d, '*')) if os.path.isfile(f))))
    return out


setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.xml')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        # a compatibility link to autosdv_aruco_localization's: ar_tag.param.yaml files
        # generated before the ArUco localization moved there name this path
        (os.path.join('share', package_name, 'config', 'dictionaries'),
         glob('config/dictionaries/*.dict')),
    ] + route_files(),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aeon',
    maintainer_email='jerry73204@gmail.com',
    description='AutoSDV waypoint follower: a route as /planning/trajectory, a pluggable '
                'path tracker (pure pursuit by default), and the localization monitor.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'waypoint_path_publisher = autosdv_waypoint_follower.waypoint_path_publisher_node:main',
            'path_tracker = autosdv_waypoint_follower.path_tracker_node:main',
            'localization_monitor = autosdv_waypoint_follower.localization_monitor_node:main',
            'make_route_map = autosdv_waypoint_follower.route:main',
            'make_uturn_route = autosdv_waypoint_follower.uturn:main',
            'make_straight_route = autosdv_waypoint_follower.straight:main',
            'record_waypoint_run = autosdv_waypoint_follower.record:main',
            'steer_cal = autosdv_waypoint_follower.steer_cal:main',
            'bench_straight_driver = autosdv_waypoint_follower.bench_straight_driver_node:main',
        ],
    },
)
