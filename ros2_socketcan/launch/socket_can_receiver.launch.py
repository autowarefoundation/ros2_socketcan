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
    socket_can_receiver_node = LifecycleNode(
        package='ros2_socketcan',
        executable='socket_can_receiver_node_exe',
        name='socket_can_receiver',
        namespace=TextSubstitution(text=''),
        parameters=[{
            'interface': LaunchConfiguration('interface'),
            'enable_can_fd': LaunchConfiguration('enable_can_fd'),
            'interval_sec':
            LaunchConfiguration('interval_sec'),
            'filters': LaunchConfiguration('filters'),
            'use_bus_time': LaunchConfiguration('use_bus_time'),
            'warn_on_receive_timeout': LaunchConfiguration('warn_on_receive_timeout'),
            # The node runs these transitions itself. Requests from this launch process
            # could be lost while the node is still discovering it.
            'auto_configure': ParameterValue(
                LaunchConfiguration('auto_configure'), value_type=bool),
            'auto_activate': ParameterValue(
                LaunchConfiguration('auto_activate'), value_type=bool),
        }],
        remappings=[('from_can_bus', LaunchConfiguration('from_can_bus_topic')),
                    ('from_can_bus_fd', LaunchConfiguration('from_can_bus_topic'))],
        output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('interface', default_value='can0'),
        DeclareLaunchArgument('enable_can_fd', default_value='false'),
        DeclareLaunchArgument('interval_sec', default_value='0.01'),
        DeclareLaunchArgument('use_bus_time', default_value='false'),
        DeclareLaunchArgument('warn_on_receive_timeout', default_value='true',
                              description='Warn when no CAN frame arrives within '
                                          'interval_sec. Set to false on a bus that is '
                                          'idle by design. Real receive errors are '
                                          'always logged, whatever this value is.'),
        DeclareLaunchArgument('filters', default_value='0:0',
                              description='Comma separated filters can be specified for each given'
                                          ' CAN interface.\n'
                                          '\t<can_id>:<can_mask>\n'
                                          '\t\t(matches when <received_can_id> & mask == can_id & '
                                          'mask)\n'
                                          '\t<can_id>~<can_mask>\n'
                                          '\t\t(matches when <received_can_id> & mask != can_id & '
                                          'mask)\n'
                                          '\t#<error_mask>\n'
                                          '\t\t(set error frame filter, see include/linux/can/'
                                          'error.h)\n'
                                          '\t[j|J]\n'
                                          '\t\t(join the given CAN filters - logical AND '
                                          'semantic)\n\n'
                                          '\tCAN IDs, masks and data content are given and '
                                          'expected in hexadecimal values. When can_id and '
                                          'can_mask are both 8 digits, they are assumed to '
                                          "be 29 bit EFF. '0:0' default filter will accept "
                                          'all data frames.\n'
                                          '\tFor more information about syntax check: '
                                          'https://manpages.ubuntu.com/manpages/jammy/'
                                          'man1/candump.1.html'),
        DeclareLaunchArgument('auto_configure', default_value='true',
                              description='The node configures itself when it starts.'),
        DeclareLaunchArgument('auto_activate', default_value='true',
                              description='The node activates itself after each successful '
                                          'configure transition.'),
        DeclareLaunchArgument('from_can_bus_topic', default_value='from_can_bus_fd',
                              condition=IfCondition(LaunchConfiguration('enable_can_fd'))),
        DeclareLaunchArgument('from_can_bus_topic', default_value='from_can_bus',
                              condition=UnlessCondition(LaunchConfiguration('enable_can_fd'))),
        socket_can_receiver_node,
    ])
