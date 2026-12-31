"""ROS 2 launch file for the Unity port of rugged_sim.

Mirrors launch/gazebo.launch.py arguments and launches robot_state_publisher
(use_sim_time:=true), magnetometer_for_simulation.py, and optionally a
compiled Unity standalone Linux binary.
"""
import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('rugged_sim')

    robots = {
        'vl400': {
            'xacro': os.path.join(pkg_share, 'urdf', 'vl400.xacro'),
            'xacro_args': ('gpu', 'organize_cloud'),
        },
        'bunker': {
            'xacro': os.path.join(pkg_share, 'urdf', 'bunker.xacro'),
            'xacro_args': (),
        },
    }

    world = LaunchConfiguration('world')
    robot = LaunchConfiguration('robot')
    gpu = LaunchConfiguration('gpu')
    organize_cloud = LaunchConfiguration('organize_cloud')
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    yaw = LaunchConfiguration('yaw')
    headless = LaunchConfiguration('headless')
    fog_enabled = LaunchConfiguration('fog_enabled')
    fog_x = LaunchConfiguration('fog_x')
    fog_y = LaunchConfiguration('fog_y')
    fog_z = LaunchConfiguration('fog_z')
    fog_intensity = LaunchConfiguration('fog_intensity')
    fog_size = LaunchConfiguration('fog_size')
    wind_x = LaunchConfiguration('wind_x')
    wind_y = LaunchConfiguration('wind_y')
    wind_z = LaunchConfiguration('wind_z')
    unity_binary = LaunchConfiguration('unity_binary')

    def launch_nodes(context):
        robot_arg = robot.perform(context)
        cfg = robots.get(robot_arg)
        if cfg is None:
            raise RuntimeError(
                f"unknown robot '{robot_arg}', expected one of: "
                + ', '.join(sorted(robots)))

        xacro_cmd = ['xacro', cfg['xacro']]
        for arg in cfg['xacro_args']:
            xacro_cmd.append(arg + ':=' + LaunchConfiguration(arg).perform(context))
        urdf_out = os.path.join(tempfile.gettempdir(), f'{robot_arg}_unity.urdf')
        with open(urdf_out, 'w') as f:
            subprocess.run(xacro_cmd, check=True, stdout=f)
        with open(urdf_out) as f:
            urdf_text = f.read()

        actions = [
            Node(
                package='robot_state_publisher',
                executable='robot_state_publisher',
                parameters=[{'robot_description': urdf_text, 'use_sim_time': True}],
                output='screen',
            ),
            Node(
                package='rugged_sim',
                executable='magnetometer_for_simulation.py',
                output='screen',
            ),
        ]

        binary = unity_binary.perform(context).strip()
        if binary:
            cmd = [
                binary,
                '--world', os.path.basename(world.perform(context)),
                '--robot', robot_arg,
                '--yaw', yaw.perform(context),
                '--fog-enabled', fog_enabled.perform(context),
            ]
            if headless.perform(context).strip().lower() == 'true':
                cmd.append('-batchmode')
            for flag, lc in (
                ('--x', x), ('--y', y), ('--z', z),
                ('--fog-x', fog_x), ('--fog-y', fog_y), ('--fog-z', fog_z),
                ('--fog-intensity', fog_intensity), ('--fog-size', fog_size),
                ('--wind-x', wind_x), ('--wind-y', wind_y), ('--wind-z', wind_z),
            ):
                val = lc.perform(context).strip()
                if val:
                    cmd.extend([flag, val])
            actions.append(ExecuteProcess(cmd=cmd, output='screen'))

        return actions

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='forest_ground-50-medium.world'),
        DeclareLaunchArgument(
            'robot', default_value='bunker', choices=list(robots),
            description='Robot to simulate: vl400 or bunker'),
        DeclareLaunchArgument('gpu', default_value='true'),
        DeclareLaunchArgument('organize_cloud', default_value='false'),
        DeclareLaunchArgument('x', default_value=''),
        DeclareLaunchArgument('y', default_value=''),
        DeclareLaunchArgument('z', default_value=''),
        DeclareLaunchArgument('yaw', default_value='-1.57'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('fog_enabled', default_value='false'),
        DeclareLaunchArgument('fog_x', default_value=''),
        DeclareLaunchArgument('fog_y', default_value=''),
        DeclareLaunchArgument('fog_z', default_value=''),
        DeclareLaunchArgument('fog_intensity', default_value=''),
        DeclareLaunchArgument('fog_size', default_value=''),
        DeclareLaunchArgument('wind_x', default_value=''),
        DeclareLaunchArgument('wind_y', default_value=''),
        DeclareLaunchArgument('wind_z', default_value=''),
        DeclareLaunchArgument(
            'unity_binary', default_value='',
            description='Path to compiled Unity Linux standalone executable. Leave empty when running inside Unity Editor.'),
        OpaqueFunction(function=launch_nodes),
    ])
