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
"""vehicle_param_path: the vehicle description's file wins, else autosdv_launch's."""

import os

from autosdv_launch.vehicle_param import vehicle_param_path

import pytest

SUB = 'planning/x.yaml'


def _package(prefix, name, files=()):
    marker = prefix / 'share' / 'ament_index' / 'resource_index' / 'packages'
    marker.mkdir(parents=True, exist_ok=True)
    (marker / name).write_text('')
    share = prefix / 'share' / name
    share.mkdir(parents=True, exist_ok=True)
    for rel in files:
        path = share / 'config' / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text('{}\n')
    return share


@pytest.fixture
def prefix(tmp_path, monkeypatch):
    """Make an ament prefix holding only autosdv_launch, with config/<SUB>."""
    monkeypatch.setenv('AMENT_PREFIX_PATH', str(tmp_path))
    _package(tmp_path, 'autosdv_launch', [SUB])
    return tmp_path


def test_vehicle_file_wins(prefix):
    """The description package's file is returned when it exists."""
    share = _package(prefix, 'fake_description', [SUB])
    assert vehicle_param_path('fake', SUB) == os.path.join(str(share), 'config', SUB)


def test_sample_vehicle_falls_back(prefix):
    """A description package without the file falls back to autosdv_launch."""
    _package(prefix, 'sample_vehicle_description')
    expected = os.path.join(str(prefix), 'share', 'autosdv_launch', 'config', SUB)
    assert vehicle_param_path('sample_vehicle', SUB) == expected


def test_unknown_vehicle_falls_back(prefix):
    """A missing description package falls back, without an exception."""
    expected = os.path.join(str(prefix), 'share', 'autosdv_launch', 'config', SUB)
    assert vehicle_param_path('nope', SUB) == expected
