from launch import LaunchDescription
import launch_ros.actions
import os
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    # some "global" parameters
    scene_file = "cube_scene.json"
    veh_file = "amiga.json"

    env_params = {'env_params':
                {"rain_rate": 10.0,
                "snow_rate": 0.0}
            }

    mavs_vehicle = launch_ros.actions.Node(
        package='mavs-ros2',
        namespace='mavs',
        executable='mavs_vehicle_node',
        name='mavs_vehicle_node',
        parameters=[
            {'scene_file': scene_file},
            {'rp3d_vehicle_file': veh_file},
            {'soil_strength': 250.0},
            {'surface_type': "dry"},
            {'Initial_X_Position': 0.0},
            {'Initial_Y_Position': 0.0},
            {'Initial_Heading': 0.0},
            {'debug_camera': True},
            {'use_human_driver': True},
            {'publish_imu': True},
            {'imu_gyro_noise_offset': 0.0},
            {'imu_gyro_noise_magnitude': 0.1},
            {'imu_accel_noise_offset': 0.0},
            {'imu_accel_noise_magnitude': 0.3},
            {'imu_magnet_noise_offset': 0.0},
            {'imu_magnet_noise_magnitude': 0.0},
            {'gps_init_lat': 47.0707},
            {'gps_init_lon': 15.4395},
            {'gps_init_alt': 350.0},
            env_params
        ],
        output='screen',
        emulate_tty=True
    )

    mavs_lidar = launch_ros.actions.Node(
            package='mavs-ros2',
            namespace='mavs',
            executable='mavs_lidar_node',
            name='mavs_lidar_node',
            parameters=[
                {'scene_file': scene_file},
                {'offset': [0.0,0.0,1.5]},
                {'orientation': [1.0, 0.0, 0.0, 0.0]},
                {'display': True},
                {'update_rate_hz': 10.0},
                {'vehicle_files': [veh_file]},
                {'lidar_type' : 'OS2'}, 
                {'register_points' : True},
                env_params
            ],
            output='screen',
            emulate_tty=True
        )


    mavs_gps = launch_ros.actions.Node(
            package='mavs-ros2',
            namespace='mavs',
            executable='mavs_gps_node',
            name='mavs_gps_node',
            parameters=[
                {'scene_file': scene_file},
                {'offset': [2.0,0.0,0.5]},
                {'orientation': [1.0, 0.0, 0.0, 0.0]},
                {'display': True},
                {'gps_type': "dual band"},
                {'update_rate_hz': 1.0},
                {"publish_gps": True},
                {'vehicle_files': [veh_file]},
                {'gps_init_lat': 47.0707},
                {'gps_init_lon': 15.4395},
                {'gps_init_alt': 350.0},
                env_params
            ],
            output='screen',
            emulate_tty=True
        )

    cfg_local = os.path.join(
        get_package_share_directory("mavs_simu"),
        "config",
        "ekf_local.yaml",
    )
    ekv_uno_node = launch_ros.actions.Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_local',
            output='screen',
            parameters=[cfg_local],
            remappings=[('/odometry/filtered', '/odometry/local')]
        )

    cfg_navsat = os.path.join(
        get_package_share_directory("mavs_simu"),
        "config",
        "navsat.yaml",
    )
    navsat_transform_node = launch_ros.actions.Node(
            package='robot_localization',
            executable='navsat_transform_node',
            name='navsat_transform',
            output='screen',
            parameters=[cfg_navsat]
        )
    
    cfg_global = os.path.join(
        get_package_share_directory("mavs_simu"),
        "config",
        "ekf_global.yaml",
    )
    ekv_duo_node = launch_ros.actions.Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_global',
            output='screen',
            parameters=[cfg_global],
            remappings=[('/odometry/filtered', '/odometry/global')]
        )

    base_to_imu_tf = launch_ros.actions.Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_to_imu_tf',
        output='screen',
        arguments=[
            '0', '0', '0',       # translation x y z
            '0', '0', '0',       # rotation roll pitch yaw
            'base_link',         # parent frame
            'imu_link'           # child frame
        ]
    )

    map_to_odom_tf = launch_ros.actions.Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='map_to_odom_tf',
        output='screen',
        arguments=[
            '0', '0', '0',
            '0', '0', '0',
            'map',
            'odom'
        ]
    )

    return LaunchDescription([
        mavs_vehicle,
        mavs_lidar,
        mavs_gps,
        ekv_uno_node,
        navsat_transform_node,
        ekv_duo_node,
        base_to_imu_tf,
        map_to_odom_tf
    ])