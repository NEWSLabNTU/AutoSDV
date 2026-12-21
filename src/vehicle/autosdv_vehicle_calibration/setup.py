from setuptools import setup

package_name = 'autosdv_vehicle_calibration'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name, package_name + '.calibration'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aeon',
    maintainer_email='jerry73204@gmail.com',
    description='AutoSDV vehicle field calibration: speed steps, motor fit, braking report.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'speed_step_planner = autosdv_vehicle_calibration.speed_step_planner_node:main',
            'fit_motor = autosdv_vehicle_calibration.calibration.motor_fit:main',
            'braking_report = autosdv_vehicle_calibration.calibration.braking:main',
        ],
    },
)
