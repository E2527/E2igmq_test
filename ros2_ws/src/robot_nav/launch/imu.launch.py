"""
IMU とタイヤのオドメトリを合わせる(robot_localization の EKF)を起動する.

    ./sim.sh imu                     # シミュレーターで(シミュレーション用の IMU も起動する)
    ros2 launch swerve_drive swerve.launch.py imu:=true    # 実機で(IMU のドライバーは別に起動する)

/odom(タイヤ)と /imu(sensor_msgs/Imu。回る速さ angular_velocity.z を使う)を合わせて、
TF の odom → base_link と /odometry/filtered を出す。足回りの起動ファイルが imu:=true のとき、
足回りのノードの publish_tf を false にする(odom → base_link を 2 つのノードが出さないように)。

IMU が base_link と違う向きに付いているときは、base_link → IMU の座標(frame_id)の TF が要る
(robot_nav の README の「IMU」)。

引数:
    imu         … false: 何も起動しない(起動ファイルから、条件つきで読み込むため)
    params_file … 設定(config/ekf.yaml)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """起動のときの引数と、起動するもの(ノード・読み込むファイル)の一覧を作る."""
    share = get_package_share_directory('robot_nav')
    return LaunchDescription([
        DeclareLaunchArgument('imu', default_value='true'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'ekf.yaml')),
        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             output='screen', parameters=[LaunchConfiguration('params_file')],
             condition=IfCondition(LaunchConfiguration('imu'))),
    ])
