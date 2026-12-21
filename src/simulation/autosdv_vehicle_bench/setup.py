from setuptools import setup

package_name = 'autosdv_vehicle_bench'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aeon',
    maintainer_email='jerry73204@gmail.com',
    description='AutoSDV vehicle bench: the car hardware model, and simulator stand-ins.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vehicle_bench_plant = autosdv_vehicle_bench.vehicle_bench_plant_node:main',
            'sim_pose_init = autosdv_vehicle_bench.sim_pose_init:main',
            'drive_gear_hold = autosdv_vehicle_bench.drive_gear_hold:main',
        ],
    },
)
