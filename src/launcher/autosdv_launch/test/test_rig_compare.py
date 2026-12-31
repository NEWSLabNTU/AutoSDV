# Copyright 2026 AutoSDV
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
"""
Resolve rig_compare.launch.xml with play_launch and check its nodes.

Skipped where play_launch, Autoware or the rigloc packages (a private submodule) are absent.
"""

import os
import shutil
import subprocess

from ament_index_python.packages import get_packages_with_prefixes

import pytest

import yaml

NEEDED = ('rigloc_localizer', 'rigloc_launch', 'autosdv_sensor_kit_launch',
          'cuda_ndt_matcher_launch')


@pytest.fixture(scope='module')
def nodes(tmp_path_factory):
    """Return the resolved launch's nodes."""
    if shutil.which('play_launch') is None or not set(NEEDED) <= set(get_packages_with_prefixes()):
        pytest.skip('needs play_launch and ' + ', '.join(NEEDED))
    tmp = tmp_path_factory.mktemp('rig_compare')
    params = tmp / 'rig.yaml'
    params.write_text('/**:\n  ros__parameters:\n    imu_camera: R\n')
    model = tmp / 'model.yaml'
    r = subprocess.run(
        ['play_launch', 'dump', 'launch', 'autosdv_launch', 'rig_compare.launch.xml',
         'vehicle_id:=car_c', f'map_path:={tmp}',
         f'rig_params:={params}', 'viewer_display:=:5', '-o', str(model)],
        env=dict(os.environ, ROS_DOMAIN_ID='97'), capture_output=True, text=True, timeout=100)
    assert r.returncode == 0, r.stdout + r.stderr
    return yaml.safe_load(model.read_text())['structure']['nodes']


def test_rviz_the_tracker_and_the_viewer_are_there(nodes):
    """The viewer's include, with rviz:=false, does not turn RViz off."""
    execs = [n.get('exec') for n in nodes.values()]
    for e in ('rviz2', 'rigloc_localizer_node', 'rig_viz.py', 'velocity_report'):
        assert execs.count(e) == 1, (e, sorted(nodes))


def test_only_the_tracker_opens_cameras_and_nothing_drives(nodes):
    """Only one program can have a ZED open."""
    keys = ('exec', 'pkg', 'plugin')
    text = yaml.safe_dump({k: [v.get(x) for x in keys] for k, v in nodes.items()}).lower()
    for word in ('zed', 'actuator', 'imu_corrector', 'trajectory_follower'):
        assert word not in text, word


def test_the_tracker_gives_autoware_the_imu(nodes):
    """The IMU goes to Autoware, the tracker's twist does not."""
    tracker = next(n for n in nodes.values() if n.get('exec') == 'rigloc_localizer_node')
    inline = {p['name']: p['value'] for p in tracker['param_sources'] if p['kind'] == 'inline'}
    assert inline['imu_out_topic'] == '/sensing/imu/imu_data'
    assert 'twist_topic' not in inline
