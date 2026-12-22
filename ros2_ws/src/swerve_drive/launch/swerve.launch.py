"""
スワーブの足回りを起動する.

    # 実機なしで試す(モジュールのふり + ロボットコンソール。WASD で操縦)
    ros2 launch swerve_drive swerve.launch.py sim:=true console:=true
    # STM32 のファームウェア(ゲイン・ギア比)まで含めて試す
    ros2 launch swerve_drive swerve.launch.py sim:=true firmware:=true console:=true
    # ゲームパッドでも操縦する / rviz2 も開く
    ros2 launch swerve_drive swerve.launch.py sim:=true console:=true joy:=true rviz:=true

    # 実機(stm_bridge で STM32 × 3 とつなぐ)。PC から Wi-Fi で操縦するときは joy なしで起動し、
    # PC で teleop.launch.py を起動する
    ros2 launch swerve_drive swerve.launch.py can_interface:=can0

引数:
    sim           … true: fake_modules で実機のふりをする / false: stm_bridge を起動して実機とつなぐ
    firmware      … true(sim のとき): fake_modules の代わりに、STM32 のファームウェアをそのまま動かす
                    firmware_modules を使う(app_config.h のゲイン・ギア比が動きに出る)
    console       … true: ロボットコンソール(robot_console)を開く。WASD の操縦、速さ、軌跡、
                    状態(/diagnostics)、停止ボタンが 1 つのウィンドウにまとまっている(PC 用)
    joy           … true: このコンピューターにつないだゲームパッドで /cmd_vel を出す
    rviz          … true: rviz2 でオドメトリと各モジュールの向きを表示する(PC 用)
    field         … sim のときのフィールド(field_map の fields/ の名前。example)
    lidar         … true(sim のとき): シミュレーション用の LiDAR で /scan を出す
    gazebo        … true(sim のとき): 物理と LiDAR を Gazebo(Harmonic)にまかせる(robot_gazebo。./sim.sh gz)
    gazebo_gui    … true(gazebo のとき): Gazebo の画面も開く / false: 画面なし(軽い)
    log           … true: デバッグ用のログをテキストファイルに残す(log_recorder。ros2_ws/logs/)。
                    false: 残さない
    bag           … true: 走りの記録(rosbag)をコンソールの「⏺ 記録」で始められるようにする
                    (bag_recorder。ros2_ws/bags/)。false: 記録のノードを起動しない
    nav           … true: 自動操縦(Nav2。robot_nav)も起動する(今はシミュレーション用。./sim.sh nav)
    amcl          … true: AMCL で、LiDAR と地図を重ねて自分の位置を直す(robot_nav。今はシミュレーション用)。
                    false: シミュレーションでは、置き直した位置からオドメトリのまま(ずれは直らない)
    imu           … auto(書かないとき): swerve.yaml の use_imu(drive_setup の「IMU を使う」)で決める。
                    true: IMU(ジャイロ)とオドメトリを合わせる(robot_nav の imu.launch.py。robot_localization)。
                    sim のときはシミュレーション用の IMU も起動する。実機では IMU のドライバーを別に起動して
                    /imu を出す。odom → base_link はこちらが出すので、足回りの publish_tf は false になる
    can_interface … stm_bridge の通信の線(serial:auto / can0 / serial:/dev/ttyACM0)。
                    指定しなければ環境変数 STM_INTERFACE、それもなければ bridge.yaml の値

足回りの /cmd_vel は cmd_vel_mux が出す。手で操縦する指令(ロボットコンソール・ゲームパッド)は
cmd_vel_teleop、自動操縦(Nav2)は cmd_vel_nav に出し、手で操縦する方が優先される
(共通の部分は drive_common.launch.py)。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetLaunchConfiguration)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from swerve_drive.load_settings import sim_node_params
from swerve_drive.robot_config import override_params
import yaml

# drive_common.launch.py にそのまま渡す引数
COMMON_ARGS = ('sim', 'console', 'joy', 'field', 'lidar', 'start', 'nav', 'amcl', 'imu',
               'gazebo', 'gazebo_gui', 'log', 'bag')
# IMU を使う(imu:=true)ときは、odom → base_link を robot_localization が出すので、足回りは出さない
NO_IMU = PythonExpression(["'", LaunchConfiguration('imu'), "' != 'true'"])


def _modules(context):
    """
    STM32 の側: sim なら fake_modules か firmware_modules、実機なら stm_bridge.

    どちらも ID は swerve.yaml の device_ids を使う(1 か所だけ書けばよい)。
    """
    share = get_package_share_directory('swerve_drive')
    config = os.path.join(share, 'config', 'swerve.yaml')
    with open(config, encoding='utf-8') as f:
        ids = yaml.safe_load(f)['swerve_drive']['ros__parameters']['device_ids']
    if IfCondition(LaunchConfiguration('sim')).evaluate(context):
        use_firmware = IfCondition(LaunchConfiguration('firmware')).evaluate(context)
        name = 'firmware_modules' if use_firmware else 'fake_modules'
        # fake_modules の計算の回数は、シミュレーターの「計算の重さ」で変えられる(sim_load.yaml)
        extra = [] if use_firmware else sim_node_params(name)
        return [Node(package='swerve_drive', executable=name, name=name,
                     parameters=[config, {'device_ids': ids}, *extra], output='screen')]
    bridge_config = os.path.join(get_package_share_directory('stm_bridge'), 'config',
                                 'bridge.yaml')
    overrides = {'device_ids': ids}
    interface = LaunchConfiguration('can_interface').perform(context)
    if interface:
        overrides['can_interface'] = interface
    return [Node(package='stm_bridge', executable='bridge', name='stm_bridge',
                 parameters=[bridge_config, *override_params('stm_bridge'), overrides],
                 output='screen')]


def _resolve_imu(context):
    """
    引数の imu が true / false でなければ(auto)、swerve.yaml の use_imu で決める.

    drive_setup の「IMU を使う」は use_imu を書き換える。./sim.sh imu や imu:=true が優先。
    """
    value = LaunchConfiguration('imu').perform(context).strip().lower()
    if value not in ('true', 'false'):
        config = os.path.join(get_package_share_directory('swerve_drive'), 'config', 'swerve.yaml')
        with open(config, encoding='utf-8') as f:
            params = yaml.safe_load(f)['swerve_drive']['ros__parameters']
        value = 'true' if params.get('use_imu') is True else 'false'
    return [SetLaunchConfiguration('imu', value)]


def generate_launch_description():
    """起動のときの引数と、起動するもの(ノード・読み込むファイル)の一覧を作る."""
    share = get_package_share_directory('swerve_drive')
    swerve_config = os.path.join(share, 'config', 'swerve.yaml')
    rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('firmware', default_value='false'),
        DeclareLaunchArgument('console', default_value='false'),
        DeclareLaunchArgument('joy', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('field', default_value='example'),
        DeclareLaunchArgument('lidar', default_value='true'),
        DeclareLaunchArgument('start', default_value=''),
        DeclareLaunchArgument('nav', default_value='false'),
        DeclareLaunchArgument('amcl', default_value='false'),
        DeclareLaunchArgument('imu', default_value='auto'),
        DeclareLaunchArgument('gazebo', default_value='false'),
        DeclareLaunchArgument('gazebo_gui', default_value='true'),
        DeclareLaunchArgument('log', default_value='true'),
        DeclareLaunchArgument('bag', default_value='true'),
        OpaqueFunction(function=_resolve_imu),     # 下で imu を使うより前に決める

        DeclareLaunchArgument(
            'can_interface', default_value=EnvironmentVariable('STM_INTERFACE', default_value='')),

        # 足回りの計算(/cmd_vel → 各モジュール、各モジュール → /odom)
        Node(package='swerve_drive', executable='swerve_node', name='swerve_drive',
             parameters=[swerve_config, *override_params('swerve_drive'),
                         {'publish_tf': NO_IMU}], output='screen'),

        # 実機のふり / 実機とつなぐ
        OpaqueFunction(function=_modules),

        # 共通の部分: シミュレーションの世界(sim)、指令のまとめ役(cmd_vel_mux)、
        # 自動操縦(nav)、操縦と表示(teleop.launch.py)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('swerve_drive'), 'launch', 'drive_common.launch.py')),
            launch_arguments={name: LaunchConfiguration(name) for name in COMMON_ARGS}.items()),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', os.path.join(share, 'config', 'swerve.rviz')],
             condition=IfCondition(rviz)),
    ])
