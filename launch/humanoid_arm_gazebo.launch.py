#!/usr/bin/env python3
"""
Launch file for 4-DOF Humanoid Arm in Gazebo with full control system
"""

import os
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, PathJoinSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    # Declare arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            "gui",
            default_value="true",
            description="Start RViz2 automatically with this launch file.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_gazebo",
            default_value="true", 
            description="Use Gazebo simulation",
        )
    )

    # Initialize Arguments
    gui = LaunchConfiguration("gui")
    use_gazebo = LaunchConfiguration("use_gazebo")
    
    # Set multiple environment variables for Gazebo mesh loading
    gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=os.pathsep.join([
            '/home/widemic/ros2_ws/install/humanoid_arm_control/share/humanoid_arm_control',
            '/home/widemic/ros2_ws/src/humanoid_arm_control',
            '/home/widemic/ros2_ws/install',
            '/home/widemic/ros2_ws/src'
        ])
    )
    
    # Also set ROS package path
    ros_package_path = SetEnvironmentVariable(
        name='ROS_PACKAGE_PATH',
        value=os.pathsep.join([
            '/home/widemic/ros2_ws/install/humanoid_arm_control/share/humanoid_arm_control',
            '/home/widemic/ros2_ws/src/humanoid_arm_control',
            os.environ.get('ROS_PACKAGE_PATH', '')
        ])
    )

    # Get URDF via xacro
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name="xacro")]),
            " ",
            PathJoinSubstitution(
                [
                    FindPackageShare("humanoid_arm_control"),
                    "urdf",
                    "humanoid_arm.urdf.xacro",
                ]
            ),
        ]
    )
    robot_description = {"robot_description": robot_description_content}

    # Controller configuration
    robot_controllers = PathJoinSubstitution(
        [
            FindPackageShare("humanoid_arm_control"),
            "config",
            "humanoid_arm_controllers.yaml",
        ]
    )

    # Robot state publisher
    node_robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        output="screen",
        parameters=[robot_description],
    )

    # ros2_control node (needed for controller_manager)
    control_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[robot_description, robot_controllers],
        output="both",
    )

    # Gazebo (using IncludeLaunchDescription like example_9)
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"]
        ),
        launch_arguments=[("gz_args", " -r -v 3 empty.sdf")],
        condition=IfCondition(use_gazebo),
    )
    gazebo_headless = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [FindPackageShare("ros_gz_sim"), "/launch/gz_sim.launch.py"]
        ),
        launch_arguments=[("gz_args", ["--headless-rendering -s -r -v 3 empty.sdf"])],
        condition=UnlessCondition(use_gazebo),
    )

    # Gazebo bridge (simplified like example_9)
    gazebo_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        output="screen",
    )

    # Spawn robot in Gazebo
    gz_spawn_entity = Node(
        package="ros_gz_sim",
        executable="create",
        output="screen",
        arguments=[
            "-topic",
            "/robot_description",
            "-name",
            "humanoid_arm",
            "-allow_renaming",
            "true",
            "-z",
            "1.0",
        ],
    )

    # Joint state broadcaster
    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
    )

    # Position controller
    robot_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["forward_position_controller", "--param-file", robot_controllers],
    )

    # GUI Control
    humanoid_arm_gui = Node(
        package="humanoid_arm_control",
        executable="humanoid_arm_gui.py",
        name="humanoid_arm_gui",
        condition=IfCondition(gui),
    )

    # Joy node for gamepad input
    joy_node = Node(
        package="joy",
        executable="joy_node",
        name="joy_node",
        condition=IfCondition(gui),
    )

    # DualSense controller
    dualsense_controller = Node(
        package="humanoid_arm_control",
        executable="dualsense_controller.py",
        name="dualsense_controller",
        condition=IfCondition(gui),
    )

    # Auto-PID tuner
    auto_pid_tuner = Node(
        package="humanoid_arm_control",
        executable="auto_pid_tuner.py",
        name="auto_pid_tuner",
        condition=IfCondition(gui),
    )

    # RViz
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="log",
        condition=IfCondition(gui),
    )

    nodes = [
        gz_resource_path,
        ros_package_path,
        gazebo,
        gazebo_headless,
        gazebo_bridge,
        node_robot_state_publisher,
        control_node,
        gz_spawn_entity,
        joint_state_broadcaster_spawner,
        robot_controller_spawner,
        humanoid_arm_gui,
        joy_node,
        dualsense_controller,
        auto_pid_tuner,
        rviz_node,
    ]

    return LaunchDescription(declared_arguments + nodes)