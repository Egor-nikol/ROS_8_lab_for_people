import os
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    RegisterEventHandler,
    SetEnvironmentVariable,
    Shutdown,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    package = Path(get_package_share_directory('aircraft_inspector_description'))

    model = xacro.process_file(str(package / 'urdf' / 'inspector_gazebo.urdf')).toxml()

    server = ExecuteProcess(
        cmd=[
            'gz', 'sim', '-r', '-s', '-v', '3',
            str(package / 'worlds' / 'inspection.sdf'),
        ],
        output='screen',
    )

    gui = ExecuteProcess(
        cmd=['gz', 'sim', '-g'],
        condition=IfCondition(LaunchConfiguration('gui')),
        output='screen',
    )

    publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': ParameterValue(model, value_type=str),
            'use_sim_time': True,
        }],
        output='screen',
    )

    clock = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/model/aircraft_inspector/joint_state'
            '@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/model/aircraft_inspector/pose'
            '@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
        ],
        remappings=[
            ('/model/aircraft_inspector/joint_state',
             '/gazebo/joint_states'),
            ('/model/aircraft_inspector/pose',
             '/gazebo/poses'),
        ],
        output='screen',
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-world', 'inspection',
            '-name', 'aircraft_inspector',
            '-topic', '/robot_description',
            '-x', '0', '-y', '0', '-z', '0.02',
        ],
        output='screen',
    )

    controllers = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            'base_controller',
            'arm_controller',
            '--controller-manager-timeout', '120',
        ],
        output='screen',
    )

    resource_path = os.pathsep.join(filter(None, [
        str(package.parent),
        os.environ.get('GZ_SIM_RESOURCE_PATH', ''),
    ]))

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', resource_path),
        RegisterEventHandler(
            OnProcessExit(
                target_action=server,
                on_exit=[Shutdown(reason='Gazebo завершён')],
            )
        ),
        server,
        clock,
        publisher,
        spawn,
        controllers,
        gui,
    ])