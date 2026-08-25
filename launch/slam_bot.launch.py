import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, TimerAction
from launch_ros.actions import Node
import xacro

def generate_launch_description():

    pkg = get_package_share_directory('slam_bot')

    # Process xacro → URDF
    xacro_file = os.path.join(pkg, 'urdf', 'robot.urdf.xacro')
    robot_description = xacro.process_file(xacro_file).toxml()

    world_file = os.path.join(pkg, 'worlds', 'slam_world.world')

    spawn_entity_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_entity',
        output='screen',
        arguments=['-topic', 'robot_description',
                   '-entity', 'slam_bot',
                   '-x', '0', '-y', '0', '-z', '0.1',
                   '-timeout', '60']  # más colchón, por si Gazebo tarda
    )

    return LaunchDescription([

        # Gazebo
        ExecuteProcess(
            cmd=['gazebo', '--verbose', world_file, '-s', 'libgazebo_ros_factory.so'],
            output='screen'
        ),

        # Robot State Publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description,
                         'use_sim_time': True}]
        ),

        # Spawn robot in Gazebo — retrasado 8s para darle tiempo de cabeza
        # a Gazebo antes de empezar a contar su propio timeout.
        TimerAction(
            period=8.0,
            actions=[spawn_entity_node]
        ),
    ])