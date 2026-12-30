"""Jembatan ROS 2 untuk simulasi IBVS di Gazebo + ArduSub SITL.

Menjalankan:
  - ros_gz_bridge : ground truth pose (Pose_V -> TFMessage di /gz/dynamic_pose) + /clock
  - MAVROS        : langsung ke SITL tcp:5762 (tanpa MAVProxy, menghindari delay ~10 s)
                    system_id 255 supaya RC override diterima (SYSID_MYGCS default 255)
  - kamera_virtual: /detection1, /detection2, /apriltag/corners
  - imu_kamera    : /camera/imu
Node ibvs2 TIDAK dijalankan di sini; dijalankan oleh uji_ibvs (per kendali).

Argumen: fcu_url (default tcp://127.0.0.1:5762), world (default bluerov2_underwater),
         px_std, disp_std, delay
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def generate_launch_description():
    mav = get_package_share_directory('mavros')
    w = LC('world')
    args = [
        DeclareLaunchArgument('fcu_url', default_value='tcp://127.0.0.1:5762'),
        DeclareLaunchArgument('world', default_value='bluerov2_underwater'),
        DeclareLaunchArgument('px_std', default_value='0.3'),
        DeclareLaunchArgument('disp_std', default_value='0.3'),
        DeclareLaunchArgument('delay', default_value='0.05'),
    ]
    bridge = Node(
        package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge_ibvs', output='screen',
        arguments=[
            ['/world/', w, '/dynamic_pose/info@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V'],
            ['/world/', w, '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        ],
        remappings=[
            (['/world/', w, '/dynamic_pose/info'], '/gz/dynamic_pose'),
            (['/world/', w, '/clock'], '/clock'),
        ])
    mavros = Node(
        package='mavros', executable='mavros_node', output='screen',
        parameters=[
            os.path.join(mav, 'launch', 'apm_pluginlists.yaml'),
            os.path.join(mav, 'launch', 'apm_config.yaml'),
            {'fcu_url': LC('fcu_url'), 'gcs_url': '', 'tgt_system': 1, 'tgt_component': 1,
             'fcu_protocol': 'v2.0', 'system_id': 255, 'component_id': 240},
        ])
    kamera = Node(
        package='ibvs_sim', executable='kamera_virtual', output='screen',
        parameters=[{'use_sim_time': True,
                     'px_std': LC('px_std'), 'disp_std': LC('disp_std'), 'delay': LC('delay')}])
    imu = Node(package='ibvs_sim', executable='imu_kamera', output='screen',
               parameters=[{'use_sim_time': True}])
    return LaunchDescription(args + [bridge, mavros, kamera, imu])
