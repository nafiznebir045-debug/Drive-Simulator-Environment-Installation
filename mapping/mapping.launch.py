import os
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    here = os.path.dirname(os.path.abspath(__file__))
    params_file = os.path.join(here, 'slam_toolbox_params.yaml')
    tf_script = os.path.join(here, 'tf_bridge.py')

    return LaunchDescription([
        ExecuteProcess(
            cmd=['python3', tf_script],
            output='screen',
        ),
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[params_file, {'use_sim_time': False}],
        ),
    ])
