from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, Command
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import os


def generate_launch_description():
    # Get the launch directory
    pkg_share = FindPackageShare('lio_sam').find('lio_sam')
    config_path = os.path.join(pkg_share, 'config', 'params.yaml')

    # Launch configuration variables
    project_arg = DeclareLaunchArgument(
        'project',
        default_value='lio_sam',
        description='Project name'
    )

    # Parameters - load from YAML file
    # Note: In ROS2, parameters are typically loaded via parameter files
    # You may need to adjust this based on your parameter loading mechanism

    # Lidar Timestamp Converter
    lidar_timestamp_converter_node = Node(
        package='lio_sam',
        executable='lidar_timestamp_converter',
        name='lidar_timestamp_converter',
        output='screen',
        respawn=True,
        parameters=[{
            'input_topic': '/rslidar_points',
            'output_topic': '/rslidar_points_converted',
            'timestamp_field': 'timestamp'
        }]
    )

    # LOAM nodes
    imu_preintegration_node = Node(
        package='lio_sam',
        executable='lio_sam_imuPreintegration',
        name='lio_sam_imuPreintegration',
        output='screen',
        respawn=True,
        parameters=[config_path]
    )

    image_projection_node = Node(
        package='lio_sam',
        executable='lio_sam_imageProjection',
        name='lio_sam_imageProjection',
        output='screen',
        respawn=True,
        parameters=[config_path]
    )

    feature_extraction_node = Node(
        package='lio_sam',
        executable='lio_sam_featureExtraction',
        name='lio_sam_featureExtraction',
        output='screen',
        respawn=True,
        parameters=[config_path]
    )

    map_optimization_node = Node(
        package='lio_sam',
        executable='lio_sam_mapOptmization',
        name='lio_sam_mapOptmization',
        output='screen',
        respawn=True,
        parameters=[config_path]
    )

    # Robot State Publisher
    robot_description_file = PathJoinSubstitution([
        FindPackageShare('lio_sam'),
        'launch', 'include', 'config', 'robot.urdf.xacro'
    ])
    
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        respawn=True,
        parameters=[{
            'robot_description': Command(['xacro ', robot_description_file])
        }]
    )

    # RViz
    rviz_config_path = os.path.join(pkg_share, 'launch', 'include', 'config', 'rviz.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='lio_sam_rviz',
        arguments=['-d', rviz_config_path],
        output='screen'
    )

    return LaunchDescription([
        project_arg,
        lidar_timestamp_converter_node,
        imu_preintegration_node,
        image_projection_node,
        feature_extraction_node,
        map_optimization_node,
        robot_state_publisher_node,
        rviz_node,
    ])
