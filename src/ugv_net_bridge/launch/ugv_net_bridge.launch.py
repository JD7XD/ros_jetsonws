from launch import LaunchDescription
from launch_ros.actions import Node
import os
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_dir = get_package_share_directory('ugv_net_bridge')
    param_file = os.path.join(pkg_dir, 'param', 'ugv_net_bridge_params.yaml')

    return LaunchDescription([
        Node(
            package='ugv_net_bridge',
            executable='ugv_net_bridge_node',
            name='ugv_net_bridge_node',
            output='screen',
            parameters=[param_file],
        )
    ])
