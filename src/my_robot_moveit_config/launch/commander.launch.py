from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='true'
    )

    # Force Sim Time on the ENTIRE PROCESS via Environment Variable
    env_vars = {
        'ROS_ARGS': '-p use_sim_time:=true'
    }

    commander_node = Node(
        package="my_robot_commander_py",
        executable="commander",
        output="screen",
        env=env_vars, 
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        use_sim_time_arg,
        commander_node
    ])