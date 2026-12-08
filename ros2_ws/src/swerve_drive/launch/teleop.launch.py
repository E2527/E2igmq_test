"""
PC 側: ロボットコンソール(操縦・速さ・状態・停止)と、ゲームパッドを起動する.

    ros2 launch swerve_drive teleop.launch.py              # コンソール + ゲームパッド(./console.sh)
    ros2 launch swerve_drive teleop.launch.py joy:=false   # コンソールだけ(WASD で操縦)
    ros2 launch swerve_drive teleop.launch.py rviz:=true   # rviz2 も開く
    ros2 launch swerve_drive teleop.launch.py nav:=true field:=example   # 自動操縦(Nav2)も PC で動かす

    log       … true(./console.sh のとき): デバッグ用のログを ros2_ws/logs/pc_*.log に残す
                (シミュレーターのときは、drive_common.launch.py が sim_*.log に残す)
    simulator … true: ロボットコンソールの代わりに、シミュレーター(シミュレーションを操る機能つき)を開く。
                swerve.launch.py / omni.launch.py が sim:=true のときに使う

    nav       … true: 自動操縦(robot_nav の Nav2)を、このコンピューターで起動する(実機用。
                AMCL も起動する)。field … そのときのフィールドの名前
    amcl      … true: 自分の位置を合わせる AMCL だけを、このコンピューターで起動する(実機用。
                LiDAR の /scan で地図とのずれを直す。地図のノードも起動する)

ロボット(Pi)では swerve.launch.py か omni.launch.py を起動しておく。PC と Pi が同じ Wi-Fi にいて
ROS_DOMAIN_ID が同じなら、指令は Wi-Fi で Pi に届き、/odom や状態は PC に届く。
手で操縦する指令(コンソール・ゲームパッド)は cmd_vel_teleop に出す。Pi の cmd_vel_mux が、
自動操縦の指令(cmd_vel_nav)より優先して /cmd_vel にまとめる。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, Shutdown
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from swerve_drive.load_settings import sim_node_params
from swerve_drive.robot_config import GAMEPAD_NODES, override_params


def generate_launch_description():
    """起動のときの引数と、起動するもの(ノード・読み込むファイル)の一覧を作る."""
    share = get_package_share_directory('swerve_drive')
    joy_config = os.path.join(share, 'config', 'joy.yaml')
    # ./sim.sh check headless / exit: 動作チェックが終わってシミュレーターが閉じたら、全部止める
    # (CI で ros2 launch が終わるように。ふだんは、シミュレーターを閉じてもほかは動いたまま)
    sim_exit = [Shutdown(reason='動作チェックが終わった')] \
        if os.environ.get('SIM_CHECK_EXIT') == '1' else None
    return LaunchDescription([
        DeclareLaunchArgument('console', default_value='true'),
        DeclareLaunchArgument('joy', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('simulator', default_value='false'),
        DeclareLaunchArgument('nav', default_value='false'),
        DeclareLaunchArgument('amcl', default_value='false'),
        DeclareLaunchArgument('field', default_value='example'),
        DeclareLaunchArgument('log', default_value='true'),

        # ロボットコンソール(WASD の操縦、速さ、軌跡、状態、停止ボタン)。実機用
        Node(package='swerve_drive', executable='robot_console', name='robot_console',
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('console'), "' == 'true' and '",
                 LaunchConfiguration('simulator'), "' != 'true'"]))),
        # シミュレーター(ロボットコンソール + シミュレーションを操る機能)。sim のとき
        # 画面を描き直す回数は、シミュレーターの「計算の重さ」で変えられる(sim_load.yaml)
        Node(package='swerve_drive', executable='simulator', name='simulator',
             parameters=sim_node_params('simulator'), on_exit=sim_exit,
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('console'), "' == 'true' and '",
                 LaunchConfiguration('simulator'), "' == 'true'"]))),

        # デバッグ用のログ(PC 側。ロボット側の robot_*.log と同じことも書かれるが、Wi-Fi が切れたときに
        # どちらかに残っていれば調べられる)
        Node(package='swerve_drive', executable='log_recorder', name='log_recorder_pc',
             parameters=[{'name': 'pc'}], output='screen',
             condition=IfCondition(PythonExpression([
                 "'", LaunchConfiguration('log'), "' == 'true' and '",
                 LaunchConfiguration('console'), "' == 'true' and '",
                 LaunchConfiguration('simulator'), "' != 'true'"]))),

        # ゲームパッド → /joy → cmd_vel_teleop(LB を押している間だけ。config/joy.yaml)
        Node(package='joy', executable='joy_node', name='joy_node',
             parameters=[joy_config, *override_params('joy_node')],
             condition=IfCondition(LaunchConfiguration('joy'))),
        Node(package='teleop_twist_joy', executable='teleop_node', name='teleop_twist_joy_node',
             parameters=[joy_config, *override_params('teleop_twist_joy_node')],
             remappings=[('cmd_vel', 'cmd_vel_teleop')],
             condition=IfCondition(LaunchConfiguration('joy'))),

        # ゲームパッドの設定(「設定」タブ)を、ゲームパッドをつないだこの機械に保存する
        Node(package='swerve_drive', executable='config_store', name='config_store_gamepad',
             parameters=[{'nodes': GAMEPAD_NODES}], output='screen',
             condition=IfCondition(LaunchConfiguration('joy'))),

        # 実機で、PC で地図のノードと AMCL を動かすとき(nav でも amcl でも)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('robot_nav'), 'launch', 'localization.launch.py'])),
            launch_arguments={'field': LaunchConfiguration('field'), 'map': 'true',
                              'amcl': 'true'}.items(),
            condition=IfCondition(PythonExpression([
                "'", LaunchConfiguration('nav'), "' == 'true' or '",
                LaunchConfiguration('amcl'), "' == 'true'"]))),
        # 自動操縦(実機で、PC で Nav2 を動かすとき)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([
                FindPackageShare('robot_nav'), 'launch', 'nav.launch.py'])),
            launch_arguments={'field': LaunchConfiguration('field'), 'map': 'false',
                              'amcl': 'false'}.items(),
            condition=IfCondition(LaunchConfiguration('nav'))),

        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', os.path.join(share, 'config', 'swerve.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
