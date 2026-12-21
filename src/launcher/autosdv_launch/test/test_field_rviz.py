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
"""Check the two field layouts without a ROS graph or a display server."""

from pathlib import Path

import pytest
import yaml

RVIZ = Path(__file__).resolve().parents[1] / 'rviz'


def enabled_topics(manager):
    """Index enabled displays by their ROS topic."""
    return {
        d['Topic']['Value']: d['Topic'] for d in manager['Displays']
        if d['Enabled'] and d['Value'] and 'Topic' in d
    }


@pytest.mark.parametrize('name', ['localization', 'driving'])
def test_scan_overlay(name):
    """A late-starting viewer needs latched maps and best-effort scan compatibility."""
    config = yaml.safe_load((RVIZ / f'field_{name}.rviz').read_text())
    manager = config['Visualization Manager']
    assert manager['Global Options']['Fixed Frame'] == 'map'
    assert manager['Views']['Current']['Target Frame'] == 'map'
    topics = enabled_topics(manager)
    for topic in ['/map/pointcloud_map', '/map/vector_map_marker']:
        assert topics[topic]['Durability Policy'] == 'Transient Local'
        assert topics[topic]['Reliability Policy'] == 'Reliable'
    scan = topics['/localization/util/downsample/pointcloud']
    assert scan['Reliability Policy'] == 'Best Effort'
    assert scan['Durability Policy'] == 'Volatile'


@pytest.mark.parametrize('name', ['localization', 'driving'])
def test_field_tools(name):
    """Keep the goal tool and driving controls out of the localization layout."""
    config = yaml.safe_load((RVIZ / f'field_{name}.rviz').read_text())
    manager = config['Visualization Manager']
    tools = {t['Class']: t['Topic']['Value'] for t in manager['Tools'] if 'Topic' in t}
    assert tools['rviz_default_plugins/SetInitialPose'] == '/initialpose'
    panels = {p['Class'] for p in config['Panels']}
    if name == 'localization':
        assert 'rviz_default_plugins/SetGoal' not in tools
        assert 'rviz_plugins::AutowareStatePanel' not in panels
    else:
        assert tools['rviz_default_plugins/SetGoal'] == '/planning/mission_planning/goal'
        assert 'rviz_plugins::AutowareStatePanel' in panels
        topics = enabled_topics(manager)
        assert '/planning/mission_planning/route_marker' in topics
        assert '/planning/scenario_planning/trajectory' in topics
