import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

def generate_launch_description():
    # 1. Define Package Paths
    pkg_ros_gz_sim = get_package_share_directory('ros_gz_sim')
    pkg_my_robot_description = get_package_share_directory('my_robot_description')
    pkg_my_robot_moveit_config = get_package_share_directory('my_robot_moveit_config')

    # 2. Configuration Variables
    use_sim_time = 'true'
    xacro_path = os.path.join(pkg_my_robot_description, 'urdf', 'my_robot.urdf.xacro')
    rviz_config_path = os.path.join(pkg_my_robot_moveit_config, 'config', 'moveit.rviz')

    # 3. Nodes and Launch Files

    # A. Gazebo Simulation
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_ros_gz_sim, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': '-r empty.sdf --physics-engine gz-physics-bullet-featherstone-plugin'}.items(),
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
    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description',
                   '-name', 'my_robot',
                   '-z', '0.0'],
        output='screen'
    )

    # E. Spawn Controllers
    # Note: 'spawner' waits for the controller_manager service automatically
    joint_state_broadcaster = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
    )

    arm_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller"],
    )

    gripper_controller = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["gripper_controller"],
    )

    # F. MoveIt (Move Group)
    # WARNING: As discussed, ensure your move_group.launch.py actually accepts 'use_sim_time'
    move_group = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_my_robot_moveit_config, 'launch', 'move_group.launch.py')
        ),
        launch_arguments={'use_sim_time': use_sim_time}.items(),
    )

    # 1. Define the MoveIt Configuration (You likely already have this at the top)
    moveit_config = MoveItConfigsBuilder("my_robot", package_name="my_robot_moveit_config").to_moveit_configs()

    # 2. Create the Parameters List
    rviz_parameters = [
        moveit_config.robot_description,
        moveit_config.robot_description_semantic,  # <--- CRITICAL: Contains Groups (SRDF)
        moveit_config.robot_description_kinematics, # <--- CRITICAL: Contains Solver info
        moveit_config.planning_pipelines,
        moveit_config.joint_limits,
        {'use_sim_time': True}
    ]

    # 3. Launch RViz with these parameters
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', rviz_config_path],
        parameters=rviz_parameters, # <--- Pass the list here
        output='screen'
    )

    # 4. Return the Launch Description
    return LaunchDescription([
        gazebo,
        bridge,
        robot_state_publisher,
        spawn_entity,
        joint_state_broadcaster,
        arm_controller,
        gripper_controller,
        move_group,
        rviz
    ])