"""
スワーブとオムニで共通の部分(swerve.launch.py / omni.launch.py が読み込む).

    シミュレーションの世界(sim のとき)… フィールドの地図、シミュレーション用の LiDAR、本当の位置
    Gazebo(sim と gazebo のとき)… 物理と LiDAR を Gazebo にまかせる(robot_gazebo の gazebo.launch.py)
    battery_monitor … バッテリーの電圧を見て、低くなったら知らせる
    log_recorder … デバッグ用のログをテキストファイルに残す(log のとき。実機は robot_*.log、
                   シミュレーションは sim_*.log。PC の ./console.sh は teleop.launch.py が pc_*.log)
    bag_recorder … 走りの記録(rosbag)。ロボットコンソールの「⏺ 記録」で始める・止める(bag のとき。
                   実機は Pi の ros2_ws/bags/robot_*、シミュレーションは sim_*。見直すのは ./replay.sh)
    cmd_vel_mux … 手で操縦する指令(cmd_vel_teleop)と自動操縦の指令(cmd_vel_nav)をまとめて
                  /cmd_vel に出す。手で操縦する方が優先
    自分の位置を合わせる(amcl のとき)… robot_nav の localization.launch.py(AMCL。LiDAR で地図とのずれを直す)
    自動操縦(nav のとき)… robot_nav の nav.launch.py(Nav2)
                  sim のときは、シミュレーターの「計算の重さ」で保存した値(sim_load.yaml)を
                  nav2_params.yaml に入れたコピーを渡す(load_settings.py)
    IMU とオドメトリを合わせる(imu のとき)… robot_nav の imu.launch.py(robot_localization の EKF)
    操縦と表示 … teleop.launch.py(ロボットコンソール / シミュレーター、ゲームパッド)

引数は swerve.launch.py の説明を見る。
"""

import os

from ament_index_python.packages import get_package_share_directory, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, SetLaunchConfiguration)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from swerve_drive.load_settings import sim_nav2_params
from swerve_drive.robot_config import override_params, ROBOT_NODES


def _not(name):
    """引数の反対(true なら false、それ以外なら true。起動ファイルの引数の文字のまま)."""
    return PythonExpression(["'false' if '", LaunchConfiguration(name), "' == 'true' else 'true'"])


def _nav2_params(context):
    """
    AMCL と Nav2 に渡す設定のファイルを決める(nav2_params に入れる).

    ふだんは robot_nav の nav2_params.yaml。sim のときは、シミュレーターで保存した計算の重さ
    (sim_load.yaml)があれば、その値を入れたコピー。
    """
    try:
        path = os.path.join(get_package_share_directory('robot_nav'), 'config',
                            'nav2_params.yaml')
    except PackageNotFoundError:    # robot_nav がない(自動操縦を使わない)ときは何もしない
        return []
    if IfCondition(LaunchConfiguration('sim')).evaluate(context):
        path = sim_nav2_params(path)
    return [SetLaunchConfiguration('nav2_params', path)]


def _include(package, file, arguments, condition=None):
    """ほかのパッケージの起動ファイルを、引数を付けて読み込む(condition が合うときだけ)."""
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package), 'launch',
                                                            file])),
        launch_arguments=arguments.items(), condition=condition)


def generate_launch_description():
    """起動のときの引数と、起動するもの(ノード・読み込むファイル)の一覧を作る."""
    sim, nav = LaunchConfiguration('sim'), LaunchConfiguration('nav')
    field, amcl = LaunchConfiguration('field'), LaunchConfiguration('amcl')
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('console', default_value='false'),
        DeclareLaunchArgument('joy', default_value='false'),
        DeclareLaunchArgument('field', default_value='example'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('start', default_value=''),
        DeclareLaunchArgument('nav', default_value='false'),
        DeclareLaunchArgument('amcl', default_value='false'),
        DeclareLaunchArgument('imu', default_value='false'),
        DeclareLaunchArgument('gazebo', default_value='false'),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('log', default_value='true'),
        DeclareLaunchArgument('bag', default_value='true'),
        OpaqueFunction(function=_nav2_params),     # 下の AMCL と Nav2 より前に決める

        # シミュレーションの世界(sim のとき)。AMCL を使うときは、map → odom を AMCL にまかせる
        # Gazebo のときは、LiDAR は Gazebo が出し、本当の位置は Gazebo から受け取る
        _include('field_map', 'sim_world.launch.py',
                 {'field': field, 'start': LaunchConfiguration('start'),
                  'lidar': PythonExpression(["'false' if '", LaunchConfiguration('gazebo'),
                                             "' == 'true' else '", LaunchConfiguration('lidar'),
                                             "'"]),
                  'truth_topic': PythonExpression(["'/sim/gz_truth' if '",
                                                   LaunchConfiguration('gazebo'),
                                                   "' == 'true' else ''"]),
                  'imu': LaunchConfiguration('imu'), 'publish_map_to_odom': _not('amcl')},
                 IfCondition(sim)),
        _include('robot_gazebo', 'gazebo.launch.py',
                 {'field': field, 'start': LaunchConfiguration('start'),
                  'gui': LaunchConfiguration('gazebo_gui')},
                 IfCondition(PythonExpression(["'", sim, "' == 'true' and '",
                                               LaunchConfiguration('gazebo'), "' == 'true'"]))),

        # 手で操縦する指令と、自動操縦の指令をまとめる(手で操縦する方が優先)
        Node(package='swerve_drive', executable='cmd_vel_mux', name='cmd_vel_mux',
             parameters=override_params('cmd_vel_mux'), output='screen'),
        # バッテリーの電圧(battery)を見て、低ければ /diagnostics で知らせる(電圧が届かなければ何もしない)
        Node(package='swerve_drive', executable='battery_monitor', name='battery_monitor',
             parameters=override_params('battery_monitor'), output='screen'),
        # デバッグ用のログを、テキストファイルに残す(Wi-Fi が切れても残るように、足回りと同じ機械で)
        Node(package='swerve_drive', executable='log_recorder',
             name=PythonExpression(["'log_recorder_sim' if '", sim,
                                    "' == 'true' else 'log_recorder_robot'"]),
             parameters=[{'name': PythonExpression(["'sim' if '", sim,
                                                    "' == 'true' else 'robot'"])}],
             output='screen', condition=IfCondition(LaunchConfiguration('log'))),
        # 走りの記録(rosbag)。ボタンを押すまでは記録しない。Wi-Fi が切れても抜けないように、足回りと同じ機械で
        Node(package='swerve_drive', executable='bag_recorder',
             name=PythonExpression(["'bag_recorder_sim' if '", sim,
                                    "' == 'true' else 'bag_recorder_robot'"]),
             parameters=[{'name': PythonExpression(["'sim' if '", sim,
                                                    "' == 'true' else 'robot'"])}],
             output='screen', condition=IfCondition(LaunchConfiguration('bag'))),
        # ロボットコンソールの「設定」タブで変えた設定を、この機械に保存する(足回りと同じ機械で)
        Node(package='swerve_drive', executable='config_store', name='config_store_robot',
             parameters=[{'nodes': ROBOT_NODES}], output='screen'),

        # 自分の位置を合わせる(AMCL)。シミュレーションでは、地図のノードは上の世界が起動している
        _include('robot_nav', 'localization.launch.py',
                 {'field': field, 'map': _not('sim'), 'amcl': 'true',
                  'params_file': LaunchConfiguration('nav2_params')}, IfCondition(amcl)),
        # IMU とオドメトリを合わせて odom → base_link を出す(足回りの publish_tf は起動ファイルが false にする)
        _include('robot_nav', 'imu.launch.py', {'imu': 'true'},
                 IfCondition(LaunchConfiguration('imu'))),
        # 自動操縦(Nav2)。地図と AMCL は上で起動する
        _include('robot_nav', 'nav.launch.py',
                 {'field': field, 'map': 'false', 'amcl': 'false',
                  'params_file': LaunchConfiguration('nav2_params')}, IfCondition(nav)),

        # 操縦と表示(PC で)。PC から Wi-Fi で操縦するときは、PC で teleop.launch.py を起動する。
        # nav / amcl は、上で起動するので false を渡す(渡さないと、この起動ファイルの nav / amcl が
        # teleop.launch.py にもそのまま見えて、AMCL や Nav2 が 2 つ起動してしまう)
        # GroupAction(scoped=True) で囲むのは、ここで渡す rviz:=false などが、呼んだ側
        # (swerve.launch.py / omni.launch.py)にもどって上書きしないようにするため
        # (囲まないと ./sim.sh rviz でも rviz2 が起動しなかった)
        GroupAction(scoped=True, forwarding=True, actions=[
            _include('swerve_drive', 'teleop.launch.py',
                     {'console': LaunchConfiguration('console'), 'simulator': sim,
                      'joy': LaunchConfiguration('joy'), 'rviz': 'false',
                      'nav': 'false', 'amcl': 'false', 'log': 'false'}),   # ログは上で残す
        ]),
    ])
