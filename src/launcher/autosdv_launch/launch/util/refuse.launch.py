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
Stop the launch with a named reason.

Included where a launch argument asks for something this build cannot run, so the
user reads why instead of getting a stack that silently lacks it:

    <include file="$(find-pkg-share autosdv_launch)/launch/util/refuse.launch.py"
             if="$(var some_unsupported_switch)">
      <arg name="reason" value="..."/>
    </include>
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _refuse(context):
    raise RuntimeError('AutoSDV: ' + LaunchConfiguration('reason').perform(context))


def generate_launch_description():
    """Raise with the reason when executed."""
    return LaunchDescription([
        DeclareLaunchArgument('reason', description='why the launch cannot go on'),
        OpaqueFunction(function=_refuse),
    ])
