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


import threading
import time

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, GroupAction,
                            OpaqueFunction, RegisterEventHandler)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessStart
from launch.events import matches_action
import launch.logging
from launch.substitutions import LaunchConfiguration, TextSubstitution
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from launch_ros.ros_adapters import get_ros_node
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import ChangeState as ChangeStateSrv
from lifecycle_msgs.srv import GetState

# Used when poll_lifecycle_state is true. The lifecycle transitions are then requested by
# polling get_state and calling change_state with a timeout, instead of being chained on
# transition events. A transition event, and a service response, can be lost when the node
# handles a request before it has discovered the readers of this launch process, which
# happens when many processes start at once. The event-driven chain then never requests the
# activation, and the node silently stays inactive. Reading the state back before each step
# makes the sequence recover from such a loss.
CALL_TIMEOUT_SEC = 1.0  # how long to wait for one service response
MAX_GET_STATE_TIMEOUT_SEC = 8.0  # the get_state wait is doubled after each timeout, up to this
POLL_INTERVAL_SEC = 0.2  # interval between get_state polls
RESEND_INTERVAL_SEC = 5.0  # the same transition is not requested again within this time
REPORT_INTERVAL_SEC = 10.0  # interval of the warning while the goal state is not reached


def _call(client, request, timeout_sec):
    """
    Call a service and return the response, or None if it did not arrive in time.

    None is also returned at once when the service is not available. The caller polls, so it
    is the caller that waits for the service to appear.
    """
    if not client.service_is_ready():
        return None
    done = threading.Event()
    future = client.call_async(request)
    future.add_done_callback(lambda _: done.set())
    if not done.wait(timeout_sec):
        client.remove_pending_request(future)
        return None
    try:
        return future.result()
    except Exception:  # noqa: B902
        return None


def _drive_lifecycle(context, node_name, get_state, change_state, transitions, goal):
    """Request transitions until the node reaches the goal state or the launch shuts down."""
    logger = launch.logging.get_logger('ros2_socketcan.lifecycle')
    last_sent = {}
    get_state_timeout_sec = CALL_TIMEOUT_SEC
    started = last_report = time.monotonic()

    while not context.is_shutdown:
        ready = get_state.service_is_ready() and change_state.service_is_ready()
        response = None
        if ready:
            response = _call(get_state, GetState.Request(), get_state_timeout_sec)
        if response is not None:
            state, label = response.current_state.id, response.current_state.label
        else:
            state, label = None, 'no response' if ready else 'service not available'
            if ready:
                # A slow node answers late. Wait longer the next time, or its answers would
                # be discarded again and again.
                get_state_timeout_sec = min(
                    get_state_timeout_sec * 2.0, MAX_GET_STATE_TIMEOUT_SEC)
        now = time.monotonic()

        if state == goal:
            logger.info("'{}' reached '{}' in {:.1f}s".format(node_name, label, now - started))
            return
        if state == State.PRIMARY_STATE_FINALIZED:
            logger.error("'{}' is finalized, giving up".format(node_name))
            return

        transition_id = transitions.get(state)
        if (
            transition_id is not None and
            now - last_sent.get(transition_id, float('-inf')) >= RESEND_INTERVAL_SEC
        ):
            request = ChangeStateSrv.Request()
            request.transition.id = transition_id
            # The response is not needed to go on, so this wait stays short: the state read
            # next tells what the node did with the request.
            result = _call(change_state, request, CALL_TIMEOUT_SEC)
            last_sent[transition_id] = time.monotonic()
            if result is not None and not result.success:
                logger.warning(
                    "'{}' did not accept transition {}".format(node_name, transition_id))
            # Whatever happened to the response, read the state again to decide the next step.
            continue

        # With auto_configure off, an unconfigured node is waiting for its user: not a problem.
        idle = state == State.PRIMARY_STATE_UNCONFIGURED and transition_id is None
        if not idle and now - last_report >= REPORT_INTERVAL_SEC:
            last_report = now
            logger.warning(
                "'{}' is still '{}' after {:.0f}s".format(node_name, label, now - started))
        time.sleep(POLL_INTERVAL_SEC)


def _start_lifecycle_poller(context, node_action, transitions, goal):
    """Start the thread that requests the transitions. Called when the process has started."""
    node_name = node_action.node_name
    ros_node = get_ros_node(context)
    get_state = ros_node.create_client(GetState, '{}/get_state'.format(node_name))
    change_state = ros_node.create_client(ChangeStateSrv, '{}/change_state'.format(node_name))
    threading.Thread(
        target=_drive_lifecycle,
        args=(context, node_name, get_state, change_state, transitions, goal),
        daemon=True,
    ).start()


def _register_lifecycle_poller(context, node_action):
    """Read the launch arguments and start the poller once the node process has started."""
    auto_configure = IfCondition(LaunchConfiguration('auto_configure')).evaluate(context)
    auto_activate = IfCondition(LaunchConfiguration('auto_activate')).evaluate(context)
    # auto_configure: configure an unconfigured node. auto_activate: activate an inactive
    # node, whoever configured it.
    transitions = {}
    if auto_configure:
        transitions[State.PRIMARY_STATE_UNCONFIGURED] = Transition.TRANSITION_CONFIGURE
    if auto_activate:
        transitions[State.PRIMARY_STATE_INACTIVE] = Transition.TRANSITION_ACTIVATE
    if not transitions:
        return
    goal = State.PRIMARY_STATE_ACTIVE if auto_activate else State.PRIMARY_STATE_INACTIVE

    # The arguments are read here, in the scope of this launch file. The poller itself starts
    # with the process, so that the elapsed time and the warnings do not count the time the
    # launch process takes to start it.
    return [RegisterEventHandler(
        OnProcessStart(
            target_action=node_action,
            on_start=[OpaqueFunction(
                function=_start_lifecycle_poller,
                args=[node_action, transitions, goal],
            )],
        ),
    )]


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
        }],
        remappings=[('from_can_bus', LaunchConfiguration('from_can_bus_topic')),
                    ('from_can_bus_fd', LaunchConfiguration('from_can_bus_topic'))],
        output='screen')

    socket_can_receiver_configure_event_handler = RegisterEventHandler(
        event_handler=OnProcessStart(
            target_action=socket_can_receiver_node,
            on_start=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(socket_can_receiver_node),
                        transition_id=Transition.TRANSITION_CONFIGURE,
                    ),
                ),
            ],
        ),
        condition=IfCondition(LaunchConfiguration('auto_configure')),
    )

    socket_can_receiver_activate_event_handler = RegisterEventHandler(
        event_handler=OnStateTransition(
            target_lifecycle_node=socket_can_receiver_node,
            start_state='configuring',
            goal_state='inactive',
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(socket_can_receiver_node),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    ),
                ),
            ],
        ),
        condition=IfCondition(LaunchConfiguration('auto_activate')),
    )

    # By default the transitions are chained on lifecycle transition events.
    socket_can_receiver_event_handlers = GroupAction(
        actions=[
            socket_can_receiver_configure_event_handler,
            socket_can_receiver_activate_event_handler,
        ],
        scoped=False,
        condition=UnlessCondition(LaunchConfiguration('poll_lifecycle_state')),
    )

    # With poll_lifecycle_state, they are requested by polling the node state instead.
    socket_can_receiver_lifecycle_poller = OpaqueFunction(
        function=_register_lifecycle_poller,
        args=[socket_can_receiver_node],
        condition=IfCondition(LaunchConfiguration('poll_lifecycle_state')),
    )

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
        DeclareLaunchArgument('auto_configure', default_value='true'),
        DeclareLaunchArgument('auto_activate', default_value='true'),
        DeclareLaunchArgument('poll_lifecycle_state', default_value='false',
                              description='Request the lifecycle transitions by polling the '
                                          'node state instead of waiting for transition '
                                          'events. A lost transition event or service '
                                          'response then does not leave the node inactive.'),
        DeclareLaunchArgument('from_can_bus_topic', default_value='from_can_bus_fd',
                              condition=IfCondition(LaunchConfiguration('enable_can_fd'))),
        DeclareLaunchArgument('from_can_bus_topic', default_value='from_can_bus',
                              condition=UnlessCondition(LaunchConfiguration('enable_can_fd'))),
        socket_can_receiver_node,
        socket_can_receiver_event_handlers,
        socket_can_receiver_lifecycle_poller,
    ])
