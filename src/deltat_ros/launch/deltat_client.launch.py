from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():

    pkg_share = get_package_share_directory('deltat_ros')
    config_file = os.path.join(pkg_share, 'config', 'deltat_client.yaml')

    return LaunchDescription([
        Node(
            package='deltat_ros',
            executable='deltat_client_node',
            name='deltat_client',
            output='screen',
            parameters=[config_file]
        )
    ])
