import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess, RegisterEventHandler
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from launch.event_handlers import OnProcessExit

def generate_launch_description():
    # 1. Define Package Paths
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_my_robot_description = get_package_share_directory('my_robot_description')
    pkg_my_robot_moveit_config = get_package_share_directory('my_robot_moveit_config')
    pkg_bringup = get_package_share_directory('my_robot_bringup')

    # 2. Configuration Variables
    use_sim_time = 'true'
    xacro_path = os.path.join(pkg_my_robot_description, 'urdf', 'my_robot.urdf.xacro')
    rviz_config_path = os.path.join(pkg_my_robot_moveit_config, 'config', 'moveit.rviz')
    
    # --- FIX 1: Define Path to Controller Config ---
    controller_config = os.path.join(pkg_bringup, 'config', 'ros2_controllers.yaml')

    # 3. Nodes and Launch Files

    world_path = os.path.join(pkg_my_robot_description, 'world', 'pickplace.sdf')

    # A. Gazebo Simulation
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={
            # Use the 'world_path' variable here
            'gz_args': f'-r {world_path} --physics-engine gz-physics-bullet-featherstone-plugin'
        }.items(),
    )

    # B. ROS-GZ Bridge (Clock)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen'
    )

    # C. Robot State Publisher (Runs Xacro)
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': Command(['xacro ', xacro_path]),
            'use_sim_time': True
        }]
    )

    # D. Spawn Robot in Gazebo
    # --- FIX 2: Lift robot 5cm (-z 0.05) to prevent bouncing/breaking ---
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description',
                   '-name', 'my_robot',
                   '-x', '0.0', '-y', '0.0', '-z', '0.05'],
        output='screen'
    )

# E. Updated Spawn Controllers (Fixed for Jazzy)
    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--ros-args"], # Added --ros-args to help parsing
    )

    arm_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller", "--ros-args"],
    )

    gripper_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller", "--ros-args"],
    )  

    # F. MoveIt (Move Group)
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_my_robot_moveit_config, 'launch', 'move_group.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    # G. RViz Configuration
    moveit_config = MoveItConfigsBuilder("my_robot", package_name="my_robot_moveit_config").to_moveit_configs()

    rviz_parameters = [
        moveit_config.robot_description,
        moveit_config.robot_description_semantic,
        moveit_config.robot_description_kinematics,
        moveit_config.planning_pipelines,
        moveit_config.joint_limits,
        {'use_sim_time': True}
    ]

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_path],
        parameters=rviz_parameters,
        output='screen'
    )

    # 4. Return the Launch Description
    return LaunchDescription([
        gazebo,
        bridge,
        robot_state_publisher,
        spawn_entity,
        # Launch controllers directly (spawner handles waiting for service)
        joint_state_broadcaster,
        arm_controller,
        gripper_controller,
        move_group,
        rviz,
    ])