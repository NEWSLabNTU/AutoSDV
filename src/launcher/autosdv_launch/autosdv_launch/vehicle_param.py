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
Resolve a parameter file to the vehicle's copy when the vehicle has one.

A vehicle description package may carry its own copy of any file of
autosdv_launch's config/ tree, at the same sub-path:
``<vehicle_model>_description/config/<sub_path>``. Where it does, that copy is
used; otherwise autosdv_launch's (Autoware's stock values). The RC car's
planning changes live in autosdv_vehicle_description this way, so they apply
whenever ``vehicle_model:=autosdv_vehicle`` and never to ``sample_vehicle``.

Launch use, through launch/vehicle_param.launch.py (not $(eval): play_launch
evaluates $(eval) without __import__)::

    <include file="$(find-pkg-share autosdv_launch)/launch/vehicle_param.launch.py">
      <arg name="vehicle_param_name" value="vehicle_velocity_smoother_param_path"/>
      <arg name="vehicle_param_sub_path" value="planning/.../velocity_smoother.param.yaml"/>
    </include>
"""

import os

from ament_index_python.packages import get_package_share_directory
from ament_index_python.packages import PackageNotFoundError


def vehicle_param_path(vehicle_model: str, sub_path: str) -> str:
    """Return the vehicle description's config/<sub_path>, else autosdv_launch's."""
    try:
        share = get_package_share_directory(f'{vehicle_model}_description')
    except PackageNotFoundError:
        share = None
    if share is not None:
        candidate = os.path.join(share, 'config', sub_path)
        if os.path.isfile(candidate):
            return candidate
    return os.path.join(get_package_share_directory('autosdv_launch'), 'config', sub_path)
