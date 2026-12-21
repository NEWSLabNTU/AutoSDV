import os

from setuptools import setup

package_name = 'autosdv_map_tools'


def tree(src):
    """data_files for every file under src/, keeping the layout under share/."""
    out = []
    for d, _, files in sorted(os.walk(src)):
        if files:
            out.append((os.path.join('share', package_name, d),
                        sorted(os.path.join(d, f) for f in files)))
    return out


setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ] + tree('config'),
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aeon',
    maintainer_email='jerry73204@gmail.com',
    description='AutoSDV map tools: mapping bags, GLIM point cloud maps, lanelet2 checks, localization report.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'record = autosdv_map_tools.record:main',
            'check_bag = autosdv_map_tools.check_bag:main',
            'glim = autosdv_map_tools.glim:main',
            'downsample = autosdv_map_tools.downsample:main',
            'check_lanelet = autosdv_map_tools.lanelet_check:main',
            'lanelet_speed = autosdv_map_tools.lanelet_speed:main',
            'localization_report = autosdv_map_tools.localization_report:main',
        ],
    },
)
