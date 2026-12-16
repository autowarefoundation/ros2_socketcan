# Copyright 2021 the Autoware Foundation
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Co-developed by Tier IV, Inc. and Apex.AI, Inc.


from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    socket_can_sender_node = LifecycleNode(
        package='ros2_socketcan',
        executable='socket_can_sender_node_exe',
        name='socket_can_sender',
        namespace=TextSubstitution(text=''),
        parameters=[{
            'interface': LaunchConfiguration('interface'),
            'enable_can_fd': LaunchConfiguration('enable_can_fd'),
            'enable_frame_loopback': LaunchConfiguration('enable_frame_loopback'),
            'timeout_sec':
            LaunchConfiguration('timeout_sec'),
            # The node runs these transitions itself. Requests from this launch process
            # could be lost while the node is still discovering it.
            'auto_configure': ParameterValue(
                LaunchConfiguration('auto_configure'), value_type=bool),
            'auto_activate': ParameterValue(
                LaunchConfiguration('auto_activate'), value_type=bool),
        }],
        remappings=[('to_can_bus', LaunchConfiguration('to_can_bus_topic')),
                    ('to_can_bus_fd', LaunchConfiguration('to_can_bus_topic'))],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('interface', default_value='can0'),
        DeclareLaunchArgument('enable_can_fd', default_value='false'),
        DeclareLaunchArgument('enable_frame_loopback', default_value='false'),
        DeclareLaunchArgument('timeout_sec', default_value='0.01'),
        DeclareLaunchArgument('auto_configure', default_value='true',
                              description='The node configures itself when it starts.'),
        DeclareLaunchArgument('auto_activate', default_value='true',
                              description='The node activates itself after each successful '
                                          'configure transition.'),
        DeclareLaunchArgument('to_can_bus_topic', default_value='to_can_bus_fd',
                              condition=IfCondition(LaunchConfiguration('enable_can_fd'))),
        DeclareLaunchArgument('to_can_bus_topic', default_value='to_can_bus',
                              condition=UnlessCondition(LaunchConfiguration('enable_can_fd'))),
        socket_can_sender_node,
    ])
