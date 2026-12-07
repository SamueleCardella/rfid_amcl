from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    package_share_directory = get_package_share_directory('rfid_amcl_node')
    parameters_file = os.path.join(package_share_directory, 'params', 'rfid_localization_params.yaml')
    # <ws>/install/rfid_amcl_node/share/rfid_amcl_node -> <ws>
    ws_root = os.path.abspath(os.path.join(package_share_directory, '..', '..', '..', '..'))
    default_map = os.path.join(ws_root, 'src', 'data', 'worlds', '0', 'map.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'map',
            default_value=default_map,
            description='Full path to the map yaml file loaded by the map server'
        ),
        # Launch the RFID AMCL node
        Node(
            package='rfid_amcl_node',
            executable='rfid_amcl_node',
            name='rfid_amcl',
            output='screen',
            parameters=[parameters_file]
        ),
        # Launch the Navigation2 Map Server (Lifecycle Node)
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            parameters=[parameters_file, {'yaml_filename': LaunchConfiguration('map')}]
        ),
        # Launch the Lifecycle Manager
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_map',
            output='screen',
            parameters=[{
                'use_sim_time': False,  # or True, depending on your setup
                'autostart': True,
                'node_names': ['map_server']
            }]
        )
    ])
