#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    IncludeLaunchDescription,
    ExecuteProcess,
    RegisterEventHandler,
    LogInfo
)
from launch.event_handlers import OnProcessStart, OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    """Launch file for MPC robot simulation with full visualization"""
    
    # Get package directories
    pkg_dir = get_package_share_directory('mpc_professional_controller')
    
    # File paths
    urdf_file = os.path.join(pkg_dir, 'urdf', 'mpc_robot.urdf')
    world_file = os.path.join(pkg_dir, 'worlds', 'empty_world.world')
    rviz_config = os.path.join(pkg_dir, 'config', 'rviz', 'mpc_display.rviz')
    params_file = os.path.join(pkg_dir, 'config', 'mpc_params.yaml')
    
    # Process URDF
    doc = xacro.parse(open(urdf_file))
    xacro.process_doc(doc)
    robot_description = doc.toxml()
    
    # 1. Start Gazebo with ROS factory plugin
    start_gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'world': world_file,
            'verbose': 'true',
            'extra_gazebo_args': '--verbose'
        }.items()
    )
    
    # 2. Spawn robot in Gazebo
    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        name='spawn_mpc_robot',
        arguments=[
            '-entity', 'mpc_robot',
            '-topic', 'robot_description',
            '-x', '0.0',
            '-y', '0.0',
            '-z', '0.1'
        ],
        output='screen'
    )
    
    # 3. Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'robot_description': robot_description}],
        output='screen'
    )
    
    # 4. Joint State Publisher (for manual control)
    joint_state_publisher = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui',
        condition=LaunchConfiguration('gui', default=True)
    )
    
    # 5. RViz for visualization
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config],
        output='screen'
    )
    
    # 6. MPC Controller Node
    mpc_controller = Node(
        package='mpc_professional_controller',
        executable='mpc_controller',
        name='mpc_controller',
        parameters=[params_file],
        output='screen',
        emulate_tty=True
    )
    
    # 7. Performance Monitor Node
    performance_monitor = Node(
        package='mpc_professional_controller',
        executable='performance_monitor',
        name='performance_monitor',
        output='screen'
    )
    
    # Event handlers for sequential startup
    start_after_spawn = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[LogInfo(msg="Robot spawned, starting controller..."), mpc_controller]
        )
    )
    
    return LaunchDescription([
        # Declare launch arguments
        DeclareLaunchArgument('gui', default_value='true', description='Launch GUI'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Use simulation time'),
        
        # Core nodes
        start_gazebo,
        robot_state_publisher,
        joint_state_publisher,
        spawn_robot,
        rviz_node,
        performance_monitor,
        
        # Event handlers
        start_after_spawn
    ])
