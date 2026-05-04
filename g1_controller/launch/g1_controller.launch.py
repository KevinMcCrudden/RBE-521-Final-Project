import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    cfg_dir = os.path.join(get_package_share_directory('g1_controller'), 'config')

    return LaunchDescription([
        Node(
            package='g1_controller',
            executable='g1_controller_node',
            name='g1_controller',
            parameters=[
                os.path.join(cfg_dir, 'gains.yaml'),
                os.path.join(cfg_dir, 'qp_gains.yaml'),
                os.path.join(cfg_dir, 'debug.yaml'),
            ],
            output='screen',
        )
    ])
