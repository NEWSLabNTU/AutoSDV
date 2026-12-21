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
Set one launch configuration to a parameter file resolved by vehicle_param_path().

    <include file="$(find-pkg-share autosdv_launch)/launch/vehicle_param.launch.py">
      <arg name="vehicle_param_name" value="vehicle_velocity_smoother_param_path"/>
      <arg name="vehicle_param_sub_path" value="planning/.../velocity_smoother.param.yaml"/>
    </include>
    ... value="$(var vehicle_velocity_smoother_param_path)"

The value is the vehicle description's config/<sub_path> when vehicle_model's
description package has that file, else autosdv_launch's. It is a launch file and
not an $(eval) because play_launch evaluates $(eval) without __import__. An XML
<include> is not scoped, so the configuration it sets is visible to the includer.
"""

from autosdv_launch.vehicle_param import vehicle_param_path
from launch import LaunchDescription
from launch.actions import OpaqueFunction
from launch.actions import SetLaunchConfiguration
from launch.substitutions import LaunchConfiguration


def _resolve(context):
    name = LaunchConfiguration('vehicle_param_name').perform(context)
    sub_path = LaunchConfiguration('vehicle_param_sub_path').perform(context)
    vehicle_model = LaunchConfiguration('vehicle_model').perform(context)
    return [SetLaunchConfiguration(name, vehicle_param_path(vehicle_model, sub_path))]


def generate_launch_description():
    """Resolve vehicle_param_sub_path into the configuration vehicle_param_name."""
    return LaunchDescription([OpaqueFunction(function=_resolve)])
