"""
左スティックと十字キーで動かすだけの、小さい足回りを起動する(stick_drive).

    ros2 launch swerve_drive stick.launch.py sim:=true     # 実機なしで試す(STM32 のふりをする)
    ros2 launch swerve_drive stick.launch.py               # ゲームパッドも STM32 も、この機械につなぐ
    ros2 launch swerve_drive stick.launch.py joy:=false    # Pi: STM32 だけ(ゲームパッドは PC)
    ros2 launch swerve_drive stick.launch.py drive:=false  # PC: ゲームパッドだけ(STM32 は Pi)

引数:
    sim   … true: STM32 の代わりに fake_modules を使う
    joy   … true: この機械につないだゲームパッドを読む
    pad   … ゲームパッドを読むノード。game_controller_node(ふつう)は、どのゲームパッドでも番号が同じ。
            ゲームパッドの種類が分からず動かないときは、pad:=joy_node にする
    drive … true: この機械で stick_drive と、STM32 との通信(stm_bridge)を動かす

swerve.launch.py(Pi の drive)と同時に動かさない(同じ STM32 に、ちがう指令を送ってしまう)。
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from swerve_drive.robot_config import override_params
import yaml


def _nodes(context):
    """引数に合わせて、起動するノードを決める(ID と位置は swerve.yaml の値)."""
    def on(name):
        return IfCondition(LaunchConfiguration(name)).evaluate(context)

    share = get_package_share_directory('swerve_drive')
    with open(os.path.join(share, 'config', 'swerve.yaml'), encoding='utf-8') as f:
        params = yaml.safe_load(f)['swerve_drive']['ros__parameters']
    ids = {'device_ids': params['device_ids']}
    # タイヤの速さの上限は渡さない(ENCODER=0 に合わせた、小さい値を stick_drive が持っている)
    shape = {name: params[name] for name in ('module_x', 'module_y', 'wheel_radius')}
    nodes = []
    if on('joy'):
        nodes.append(Node(package='joy', executable=LaunchConfiguration('pad'),
                          name='joy_node', output='screen',     # 名前は joy.yaml に合わせる
                          parameters=[os.path.join(share, 'config', 'joy.yaml')]))
    if not on('drive'):
        return nodes
    nodes.append(Node(package='swerve_drive', executable='stick_drive', name='stick_drive',
                      parameters=[ids, shape], output='screen'))
    if on('sim'):
        nodes.append(Node(package='swerve_drive', executable='fake_modules', name='fake_modules',
                          parameters=[ids], output='screen'))
        return nodes
    bridge = os.path.join(get_package_share_directory('stm_bridge'), 'config', 'bridge.yaml')
    interface = LaunchConfiguration('can_interface').perform(context)
    if interface:
        ids['can_interface'] = interface
    nodes.append(Node(package='stm_bridge', executable='bridge', name='stm_bridge',
                      parameters=[bridge, *override_params('stm_bridge'), ids], output='screen'))
    return nodes


def generate_launch_description():
    """起動のときの引数と、起動するノードの一覧を作る."""
    return LaunchDescription([
        DeclareLaunchArgument('sim', default_value='false'),
        DeclareLaunchArgument('joy', default_value='true'),
        DeclareLaunchArgument('pad', default_value='game_controller_node'),
        DeclareLaunchArgument('drive', default_value='true'),
        DeclareLaunchArgument(
            'can_interface', default_value=EnvironmentVariable('STM_INTERFACE', default_value='')),
        OpaqueFunction(function=_nodes),
    ])
