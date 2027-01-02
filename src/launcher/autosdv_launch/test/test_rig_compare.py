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


def resolve(tmp, *args):
    """Return the launch's nodes with these further arguments."""
    if shutil.which('play_launch') is None or not set(NEEDED) <= set(get_packages_with_prefixes()):
        pytest.skip('needs play_launch and ' + ', '.join(NEEDED))
    params = tmp / 'rig.yaml'
    params.write_text('/**:\n  ros__parameters:\n    imu_camera: R\n')
    model = tmp / 'model.yaml'
    r = subprocess.run(
        ['play_launch', 'dump', 'launch', 'autosdv_launch', 'rig_compare.launch.xml',
         'vehicle_id:=car_c', f'map_path:={tmp}',
         f'rig_params:={params}', 'viewer_display:=:5', *args, '-o', str(model)],
        env=dict(os.environ, ROS_DOMAIN_ID='97'), capture_output=True, text=True, timeout=100)
    assert r.returncode == 0, r.stdout + r.stderr
    return yaml.safe_load(model.read_text())['structure']['nodes']


@pytest.fixture(scope='module')
def nodes(tmp_path_factory):
    """Return the resolved launch's nodes."""
    return resolve(tmp_path_factory.mktemp('rig_compare'))


def one(nodes, name):
    """Return the node with this executable and its own parameters."""
    node, = [n for n in nodes.values() if n.get('exec') == name]
    params = {p['name']: p['value'] for p in node['param_sources'] if p['kind'] == 'inline'}
    return node, params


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


def test_nothing_is_recorded_without_a_folder(nodes):
    """No out_dir: no bag, no video."""
    assert 'rig_record_topics.py' not in [n.get('exec') for n in nodes.values()]
    assert one(nodes, 'rigloc_localizer_node')[1]['record_dir'] == ''


@pytest.mark.parametrize('args, raw', [((), True), (('record:=false',), False)])
def test_what_is_recorded(tmp_path, args, raw):
    """All of it by default; no raw lidar and no video with record:=false."""
    nodes = resolve(tmp_path, 'out_dir:=/runs/a', *args)
    topics = one(nodes, 'rig_record_topics.py')[0]['args']
    assert topics[0] == '/runs/a/lidar' and '/rigloc/odom' in topics and '/initialpose' in topics
    assert ('/sensing/lidar/iv_points' in topics) == raw
    tracker, params = one(nodes, 'rigloc_localizer_node')
    assert params['record_dir'] == ('/runs/a/cameras' if raw else '')
    assert ('rig_aside.sh' in str(tracker.get('launch_prefix'))) == raw


def test_a_replay_opens_no_sensor(tmp_path):
    """The bag takes the sensors' place; all but RViz follow its clock."""
    nodes = resolve(tmp_path, 'replay:=/runs/a', 'out_dir:=/runs/a/replays/b')
    execs = [n.get('exec') for n in nodes.values()]
    for e in ('rigloc_localizer_node', 'velocity_report', 'seyond_node', 'rig_record_topics.py'):
        assert e not in execs, e
    assert one(nodes, 'rig_replay_drive.py')[1]['use_sim_time'] is True
    assert one(nodes, 'rig_viz.py')[1]['use_sim_time'] is True
    assert one(nodes, 'rviz2')[1]['use_sim_time'] is False


def test_a_replay_with_the_tracker_beside_ndt(tmp_path):
    """The tracker reads the recorded video on the bag's clock; the IMU for NDT is the bag's."""
    nodes = resolve(tmp_path, 'replay:=/runs/a', 'out_dir:=/runs/a/replays/b', 'together:=true')
    assert one(nodes, 'rig_replay_drive.py')[1]['tracker_runs'] is True
    _, params = one(nodes, 'rigloc_localizer_node')
    assert params['svo_dir'] == '/runs/a/cameras' and params['use_sim_time'] is True
    assert params['out_dir'] == '/runs/a/replays/b/tracker'
    assert 'imu_out_topic' not in params and 'record_dir' not in params
