"""
オムニホイールの足回りを起動する.

    # 実機なしで試す(STM32 のふり + ロボットコンソール。WASD で操縦)
    ros2 launch omni_drive omni.launch.py sim:=true console:=true
    # STM32 のファームウェア(速度の PID)まで含めて試す
    ros2 launch omni_drive omni.launch.py sim:=true firmware:=true console:=true
    # 3 輪(120° おき。config/omni_3.yaml)
    ros2 launch omni_drive omni.launch.py sim:=true console:=true layout:=3

    # 実機(stm_bridge で STM32 とつなぐ。STM32 はモーター 2 個の速度制御の通常版)
    ros2 launch omni_drive omni.launch.py can_interface:=serial:/dev/ttyACM0

引数(swerve_drive の swerve.launch.py と同じ):
    sim           … true: fake_wheels で実機のふりをする / false: stm_bridge を起動して実機とつなぐ
    firmware      … true(sim のとき): fake_wheels の代わりに、STM32 のファームウェアをそのまま動かす
                    firmware_wheels を使う(app_config.h のゲインが動きに出る)
    console       … true: ロボットコンソール(swerve_drive の robot_console)を開く。WASD の操縦、
                    速さ、軌跡、状態、停止ボタンが 1 つのウィンドウにまとまっている(PC 用)
    joy           … true: このコンピューターにつないだゲームパッドで /cmd_vel を出す
    rviz          … true: rviz2 でオドメトリと各ホイールの矢印を表示する(PC 用)
    field         … sim のときのフィールド(field_map の fields/ の名前。example)
    lidar         … true(sim のとき): シミュレーション用の LiDAR で /scan を出す
    nav           … true: 自動操縦(Nav2。robot_nav)も起動する(今はシミュレーション用。./sim.sh omni nav)
    amcl          … true: AMCL で、LiDAR と地図を重ねて自分の位置を直す(robot_nav)
    layout        … ホイールの並びを変える(config/omni_<layout>.yaml。3 なら 3 輪)。
                    空なら config/omni.yaml のまま(4 輪の X 型)
    can_interface … stm_bridge の通信の線(can0 / serial:/dev/ttyACM0)。
                    指定しなければ環境変数 STM_INTERFACE、それもなければ bridge.yaml の値

足回りの /cmd_vel は cmd_vel_mux が出す(手で操縦する cmd_vel_teleop が、自動操縦の cmd_vel_nav より優先)。
PC から Wi-Fi で操縦するときは、PC で swerve_drive の teleop.launch.py を起動する(/cmd_vel は同じ)。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from swerve_drive.robot_config import layout_params, override_params, param_from_files

# drive_common.launch.py にそのまま渡す引数
COMMON_ARGS = ('sim', 'console', 'joy', 'field', 'lidar', 'start', 'nav', 'amcl')


def _drive(context):
    """
    足回りの計算のノードと、STM32 の側(sim なら fake_wheels か firmware_wheels、実機なら stm_bridge).

    STM32 の ID は omni.yaml(layout があればそのファイル)の device_ids に出てくる基板の ID を使う。
    """
    share = get_package_share_directory('omni_drive')
    config = os.path.join(share, 'config', 'omni.yaml')
    # 並び(3 輪など)は、保存した設定のあとに置く(ホイールの数がそろうように)
    files = [config, *override_params('omni_drive'),
             *layout_params(share, 'omni', LaunchConfiguration('layout').perform(context))]
    boards = sorted(set(param_from_files(files, 'omni_drive', 'device_ids')))
    # 足回りの計算(/cmd_vel → 各ホイール、各ホイール → /odom)
    nodes = [Node(package='omni_drive', executable='omni_node', name='omni_drive',
                  parameters=files, output='screen')]
    return nodes + _boards(context, config, boards)


def _boards(context, config, boards):
    if IfCondition(LaunchConfiguration('sim')).evaluate(context):
        use_firmware = IfCondition(LaunchConfiguration('firmware')).evaluate(context)
        name = 'firmware_wheels' if use_firmware else 'fake_wheels'
        return [Node(package='omni_drive', executable=name, name=name,
                     parameters=[config, {'boards': boards}], output='screen')]
    bridge_config = os.path.join(get_package_share_directory('stm_bridge'), 'config',
                                 'bridge.yaml')
    overrides = {'device_ids': boards}
    interface = LaunchConfiguration('can_interface').perform(context)
    if interface:
        overrides['can_interface'] = interface
    return [Node(package='stm_bridge', executable='bridge', name='stm_bridge',
                 parameters=[bridge_config, *override_params('stm_bridge'), overrides],
                 output='screen')]


def generate_launch_description():
    share = get_package_share_directory('omni_drive')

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
        DeclareLaunchArgument('layout', default_value=''),

        DeclareLaunchArgument(
            'can_interface', default_value=EnvironmentVariable('STM_INTERFACE', default_value='')),

        # 足回りの計算 + 実機のふり / 実機とつなぐ
        OpaqueFunction(function=_drive),

        # 共通の部分: シミュレーションの世界(sim)、指令のまとめ役(cmd_vel_mux)、
        # 自動操縦(nav)、操縦と表示(teleop.launch.py)
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('swerve_drive'), 'launch', 'drive_common.launch.py')),
            launch_arguments={name: LaunchConfiguration(name) for name in COMMON_ARGS}.items()),
        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(share, 'config', 'omni.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
