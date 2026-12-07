'''

  Copyright (c) 2023

  The Verifiable & Control-Theoretic Robotics (VECTR) Lab
  University of California, Los Angeles

  Authors: Kenny J. Chen, Ryan Nemiroff, Brett T. Lopez
  Contact: {kennyjchen, ryguyn, btlopez}@ucla.edu

'''


from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition   
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    current_pkg = FindPackageShare('vectr_slam')

    # Set default arguments
    rviz = LaunchConfiguration("rviz", default="false")
    pointcloud_topic = LaunchConfiguration('pointcloud_topic', default='points')
    imu_topic = LaunchConfiguration('imu_topic', default='imu')
    robot_params = LaunchConfiguration('robot_params')

    # Define arguments
    declare_rviz_arg = DeclareLaunchArgument(
        'rviz',
        default_value=rviz,
        description='Launch RViz'
    )
    declare_pointcloud_topic_arg = DeclareLaunchArgument(
        'pointcloud_topic',
        default_value=pointcloud_topic,
        description='Pointcloud topic name'
    )
    declare_imu_topic_arg = DeclareLaunchArgument(
        'imu_topic',
        default_value=imu_topic,
        description='IMU topic name'
    )

    declare_robot_params_arg = DeclareLaunchArgument(
        'robot_params',
        default_value=PathJoinSubstitution([current_pkg, 'cfg', 'warthog1.yaml']),
        description='Robot-specific yaml (extrinsics etc), loaded after params.yaml'
    )

    # Load parameters
    vectr_slam_params_yaml_path = PathJoinSubstitution([current_pkg, 'cfg', 'params.yaml'])

    # VECTR_SLAM Odometry Node
    vectr_slam_odom_node = Node(
        package='vectr_slam',
        executable='vectr_slam_odom_node',
        output='screen',
        parameters=[vectr_slam_params_yaml_path, robot_params],
        # prefix=['xterm -e gdb -ex run --args'],
        remappings=[
            # subscriptions
            ('pointcloud', pointcloud_topic),
            ('imu', imu_topic),
            # publications
            ('vectr_slam', 'vectr_slam'),
            ('odom', 'vectr_slam/odom_node/odom'),
            ('pose', 'vectr_slam/odom_node/pose'),
            ('path', 'vectr_slam/odom_node/path'),
            ('submap', 'vectr_slam/odom_node/submap'),
            ('keyframes', 'vectr_slam/odom_node/keyframes'),
            ('deskewed_cloud', 'vectr_slam/odom_node/pointcloud'),
            ('odom2map', 'vectr_slam/odom_node/odom2map')
        ]
    )

    # VECTR_SLAM Mapping Node
    vectr_slam_map_node = Node(
        package="vectr_slam",
        executable="vectr_slam_map_node",
        output="screen",
        parameters=[vectr_slam_params_yaml_path, robot_params],
        # prefix=['xterm -e gdb -ex run --args'],
        remappings=[
            # subscriptions
            ("odom_pose", "vectr_slam/odom_node/pose"),
            ("odom2map", "vectr_slam/odom_node/odom2map"),
            # publications
            ("pose", "vectr_slam/map_node/pose"),
            ("keyframes", "vectr_slam/map_node/keyframe"),
            ("covariance", "vectr_slam/map_node/keyframes_covariance"),
            ("connectivity", "vectr_slam/map_node/connectivity"),
            ("loopclosures", "vectr_slam/map_node/loopclosures"),
            ("map", "vectr_slam/map_node/map"),
            ("loopcloud", "vectr_slam/map_node/loopcloud"),
            ("map2odom", "vectr_slam/map_node/map2odom"),
        ],
    )

    # RViz node
    rviz_config_path = PathJoinSubstitution([current_pkg, 'launch', 'vectr_slam.rviz'])
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='dlio_rviz',
        arguments=['-d', rviz_config_path],
        output='screen',
        condition=IfCondition(LaunchConfiguration('rviz'))
    )

    return LaunchDescription([
        declare_rviz_arg,
        declare_pointcloud_topic_arg,
        declare_imu_topic_arg,
        declare_robot_params_arg,
        vectr_slam_odom_node,
        vectr_slam_map_node,
        rviz_node
    ])
