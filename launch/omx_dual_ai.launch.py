"""Bring up several OMX leader/follower sets in one ROS graph.

Each set runs under its own namespace:

    /<set>/...          follower (OMX-F)
    /<set>/leader/...   leader (OMX-L)

Per set the order follows open_manipulator_bringup omx_ai.launch.py:
follower -> start pose -> leader. Two things differ. The start pose leaves the
base joint where it is unless move_base:=true, and the leader is connected to
the follower only once its pose is close to the follower pose.
With leader:=false only the followers start, as upstream omx_f_follower_ai.launch.py does.
"""
import os
import re

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.actions import LogInfo
from launch.actions import OpaqueFunction
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import xacro
import yaml

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))
DEFAULT_SETS_FILE = os.path.join(REPO_ROOT, 'configs', 'sets.yaml')
SET_NAME = re.compile(r'^[a-z][a-z0-9_]*$')
REAL_PLUGIN = 'dynamixel_hardware_interface/DynamixelHardware'
CONNECT_GUARD = os.path.join(REPO_ROOT, 'scripts', 'connect_guard.py')
BASE_JOINT = 'joint1'
ARM_JOINTS = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5']


def load_sets(sets_file, selection, use_mock, need_leader=True):
    """Return {name: {leader_port, follower_port}} for the sets to start."""
    if not os.path.isfile(sets_file):
        raise RuntimeError(
            f'{sets_file} not found. Copy configs/sets.example.yaml to '
            'configs/sets.yaml and fill in the ports.'
        )
    with open(sets_file, encoding='utf-8') as f:
        sets = (yaml.safe_load(f) or {}).get('sets') or {}
    if not isinstance(sets, dict) or not sets:
        raise RuntimeError(f'{sets_file}: "sets" must list at least one set.')

    ports = []
    for name, entry in sets.items():
        if not isinstance(name, str) or not SET_NAME.match(name) or name == 'leader':
            raise RuntimeError(
                f'{sets_file}: set name "{name}" must match {SET_NAME.pattern} '
                'and must not be "leader".'
            )
        for key in ('leader_port', 'follower_port'):
            if not isinstance(entry, dict) or not entry.get(key):
                raise RuntimeError(f'{sets_file}: set "{name}" needs {key}.')
            ports.append(os.path.realpath(entry[key]))
    if len(set(ports)) != len(ports):
        raise RuntimeError(f'{sets_file}: the same port is used more than once.')

    names = [n for n in selection.split(',') if n] or list(sets)
    unknown = [n for n in names if n not in sets]
    if unknown or len(set(names)) != len(names):
        raise RuntimeError(
            f'sets:={selection} does not match the sets in {sets_file}: {list(sets)}'
        )
    if not use_mock:
        for name in names:
            for key in (('leader_port', 'follower_port') if need_leader else ('follower_port',)):
                if not os.path.exists(sets[name][key]):
                    raise RuntimeError(
                        f'Set "{name}" {key} {sets[name][key]} does not exist. '
                        'Check the USB cable and the follower 12 V power.'
                    )
    return {name: sets[name] for name in names}


def robot_description(model, port_name, use_mock):
    """Render the upstream URDF of one arm (model is omx_f or omx_l)."""
    path = os.path.join(
        get_package_share_directory('open_manipulator_description'),
        'urdf', model, f'{model}.urdf.xacro',
    )
    urdf = xacro.process_file(path, mappings={
        'prefix': '',
        'use_sim': 'false',
        'use_mock_hardware': 'true' if use_mock else 'false',
        'mock_sensor_commands': 'false',
        'ros2_control_type': model,
        'port_name': port_name,
    }).toxml()
    if use_mock and REAL_PLUGIN in urdf:
        raise RuntimeError(f'{model}: mock hardware requested but {REAL_PLUGIN} is selected.')
    return ParameterValue(urdf, value_type=str)


def start_pose_parameters(name, move_base):
    """Upstream start pose of the follower, addressed to this set."""
    path = os.path.join(
        get_package_share_directory('open_manipulator_bringup'),
        'config', 'omx_f_follower_ai', 'initial_positions.yaml',
    )
    with open(path, encoding='utf-8') as f:
        params = dict(yaml.safe_load(f)['joint_trajectory_executor']['ros__parameters'])
    if not move_base and BASE_JOINT in params['joint_names']:
        base = params['joint_names'].index(BASE_JOINT)
        params['joint_names'] = [j for j in params['joint_names'] if j != BASE_JOINT]
        for step in params['step_names']:
            params[step] = [v for i, v in enumerate(params[step]) if i != base]
    params['action_topic'] = f'/{name}/arm_controller/follow_joint_trajectory'
    params['joint_states_topic'] = f'/{name}/joint_states'
    return params


def one_set(name, ports, use_mock, options):
    """Actions that start one leader/follower set."""
    bringup_config = os.path.join(
        get_package_share_directory('open_manipulator_bringup'), 'config')
    follower_ns = name
    leader_ns = f'{name}/leader'

    follower_urdf = robot_description('omx_f', ports['follower_port'], use_mock)
    follower_control = Node(
        package='controller_manager',
        executable='ros2_control_node',
        namespace=follower_ns,
        parameters=[
            {'robot_description': follower_urdf},
            os.path.join(
                bringup_config, 'omx_f_follower_ai', 'hardware_controller_manager.yaml'),
        ],
        remappings=[(
            f'/{name}/arm_controller/joint_trajectory',
            f'/{name}/leader/joint_trajectory',
        )],
        output='both',
    )
    follower_spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace=follower_ns,
        arguments=['arm_controller', 'joint_state_broadcaster'],
        output='both',
    )
    follower_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=follower_ns,
        parameters=[{
            'robot_description': follower_urdf,
            'frame_prefix': f'{name}_',
        }],
        output='both',
    )
    start_pose = Node(
        package='open_manipulator_bringup',
        executable='joint_trajectory_executor',
        namespace=follower_ns,
        parameters=[start_pose_parameters(name, options['move_base'])],
        output='screen',
    )

    leader_urdf = robot_description('omx_l', ports['leader_port'], use_mock)
    leader_control = Node(
        package='controller_manager',
        executable='ros2_control_node',
        namespace=leader_ns,
        parameters=[
            {'robot_description': leader_urdf},
            os.path.join(
                bringup_config, 'omx_l_leader_ai', 'hardware_controller_manager.yaml'),
        ],
        output='both',
    )
    leader_spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace=leader_ns,
        arguments=['joint_state_broadcaster', 'trigger_position_controller'],
        output='both',
    )
    connect_guard = ExecuteProcess(
        name=f'{name}_connect_guard',
        cmd=[
            'python3', CONNECT_GUARD,
            '--leader-states', f'/{name}/leader/joint_states',
            '--follower-states', f'/{name}/joint_states',
            '--joints', *ARM_JOINTS,
            '--max-diff', str(options['connect_max_diff']),
            '--timeout', str(options['connect_timeout']),
            '--ros-args', '-r', f'__ns:=/{name}',
        ],
        output='screen',
    )
    connect_spawner = Node(
        package='controller_manager',
        executable='spawner',
        namespace=leader_ns,
        arguments=['joint_trajectory_command_broadcaster'],
        output='both',
    )
    leader_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        namespace=leader_ns,
        parameters=[{
            'robot_description': leader_urdf,
            'frame_prefix': f'{name}_leader_',
        }],
        output='both',
    )
    trigger_command = ExecuteProcess(
        name=f'{name}_trigger_position_command',
        cmd=[
            'ros2', 'topic', 'pub',
            '-r', '50',
            '-t', '50',
            '-p', '50',
            f'/{name}/leader/trigger_position_controller/commands',
            'std_msgs/msg/Float64MultiArray',
            'data: [-0.7]',
        ],
    )

    def after_follower_spawner(event, context):
        if event.returncode != 0:
            return [LogInfo(msg=f'[{name}] follower controllers failed. Start pose skipped.')]
        if not options['leader']:
            return [LogInfo(msg=f'[{name}] follower ready. Leader not started.')]
        return [
            LogInfo(msg=f'[{name}] follower ready. Moving to the start pose.'),
            start_pose,
        ]

    def after_start_pose(event, context):
        if event.returncode != 0:
            return [LogInfo(msg=f'[{name}] start pose did not finish. Leader not started.')]
        return [
            LogInfo(msg=f'[{name}] start pose reached. Starting the leader.'),
            leader_control,
            leader_spawner,
            leader_state_publisher,
        ]

    def after_leader_spawner(event, context):
        if event.returncode != 0:
            return [LogInfo(msg=f'[{name}] leader controllers failed.')]
        return [
            LogInfo(msg=(
                f'[{name}] leader ready. Move the leader to the follower pose. '
                'It connects when they match.')),
            trigger_command,
            connect_guard,
        ]

    def after_connect_guard(event, context):
        if event.returncode != 0:
            return [LogInfo(msg=f'[{name}] leader and follower did not match. Not connected.')]
        return [
            LogInfo(msg=f'[{name}] connecting the leader to the follower.'),
            connect_spawner,
        ]

    return [
        LogInfo(msg=f'[{name}] starting the follower.'),
        follower_control,
        follower_spawner,
        follower_state_publisher,
        RegisterEventHandler(OnProcessExit(
            target_action=follower_spawner, on_exit=after_follower_spawner)),
        RegisterEventHandler(OnProcessExit(
            target_action=start_pose, on_exit=after_start_pose)),
        RegisterEventHandler(OnProcessExit(
            target_action=leader_spawner, on_exit=after_leader_spawner)),
        RegisterEventHandler(OnProcessExit(
            target_action=connect_guard, on_exit=after_connect_guard)),
    ]


def launch_setup(context):
    use_mock = LaunchConfiguration('use_mock_hardware').perform(context).lower() == 'true'
    leader = LaunchConfiguration('leader').perform(context).lower() == 'true'
    sets = load_sets(
        LaunchConfiguration('sets_file').perform(context),
        LaunchConfiguration('sets').perform(context).replace(' ', ''),
        use_mock,
        need_leader=leader,
    )
    options = {
        'leader': leader,
        'move_base': LaunchConfiguration('move_base').perform(context).lower() == 'true',
        'connect_max_diff': float(LaunchConfiguration('connect_max_diff').perform(context)),
        'connect_timeout': float(LaunchConfiguration('connect_timeout').perform(context)),
    }
    actions = []
    for name, ports in sets.items():
        actions += one_set(name, ports, use_mock, options)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'sets_file',
            default_value=DEFAULT_SETS_FILE,
            description='YAML file with the ports of each set.',
        ),
        DeclareLaunchArgument(
            'sets',
            default_value='',
            description='Comma separated set names to start. Empty starts all.',
        ),
        DeclareLaunchArgument(
            'use_mock_hardware',
            default_value='false',
            description='Use mock hardware instead of the arms.',
        ),
        DeclareLaunchArgument(
            'leader',
            default_value='true',
            description='false starts the followers only, with no start pose, for a model to move them.',
        ),
        DeclareLaunchArgument(
            'move_base',
            default_value='false',
            description='Move the base joint to 0 in the start pose, as upstream does.',
        ),
        DeclareLaunchArgument(
            'connect_max_diff',
            default_value='0.5',
            description='Largest leader/follower joint difference (rad) at which they connect.',
        ),
        DeclareLaunchArgument(
            'connect_timeout',
            default_value='600',
            description='Seconds to wait for the leader to match the follower.',
        ),
        OpaqueFunction(function=launch_setup),
    ])
