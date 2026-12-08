"""
Nav2(自動操縦)を起動する.

    # シミュレーションで(./sim.sh nav が、足回りの起動ファイル経由でこれを読み込む)
    ./sim.sh nav
    # 実機で(PC で。ロボットコンソールと一緒に)
    ./console.sh nav:=true field:=example

引数:
    field       … フィールドの名前(field_map の fields/)。map:=true のときに使う
    map         … true: フィールドの地図のノード(field_map_node)も起動する。
                  シミュレーションでは sim_world.launch.py が起動するので false
    amcl        … true: AMCL で自分の位置を合わせる(LiDAR と地図を重ねる。localization.launch.py)。
                  false: ほかで起動している AMCL か、シミュレーションの sim_world_node の map → odom を使う
    params_file … Nav2 の設定(config/nav2_params.yaml)

出すもの: /cmd_vel_nav(足回りの cmd_vel_mux が /cmd_vel にまとめる)、/plan(探した道)
受け取るもの: ゴール(navigate_to_pose。ロボットコンソールの「自動操縦」タブで地図をクリック)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 部品の「生きているよ」の合図(bond)を待つ時間 [s]。Nav2 の標準は 4 秒だが、シミュレーションなどで
# PC の CPU が忙しいと合図が遅れ、「止まった」とみなして全部を止めて起動し直すのをくり返す
# (状態に「An error has occurred during a node state transition」が出たり消えたりする)ので、長めにする
BOND_TIMEOUT_S = 10.0

# 自動操縦の部品(この順番で起動する)
NAV_NODES = ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator']

# 部品が落ちたら、この秒数のあとに起動し直す(respawn)。lifecycle_manager は、落ちた部品が戻るのを
# RESPAWN_WAIT_S 秒まで待って、全部を起動し直す(待たないと、自動操縦が止まったままになる。
# 前に、nan のゴールで planner_server が落ちて、ロボットコンソールを起動し直すまで走れなくなった)
RESPAWN_DELAY_S = 2.0
RESPAWN_WAIT_S = 30.0


def generate_launch_description():
    """起動のときの引数と、起動するもの(ノード・読み込むファイル)の一覧を作る."""
    share = get_package_share_directory('robot_nav')
    params = LaunchConfiguration('params_file')
    # Nav2 は cmd_vel に出すので、cmd_vel_nav に名前を変える(手で操縦する方が優先されるように)
    to_nav = [('cmd_vel', 'cmd_vel_nav')]
    return LaunchDescription([
        DeclareLaunchArgument('field', default_value='example'),
        DeclareLaunchArgument('map', default_value='true'),
        DeclareLaunchArgument('amcl', default_value='true'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'nav2_params.yaml')),

        # フィールドの地図と、自分の位置を合わせる(AMCL)。localization.launch.py
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch',
                                                       'localization.launch.py')),
            launch_arguments={'field': LaunchConfiguration('field'),
                              'map': LaunchConfiguration('map'),
                              'amcl': LaunchConfiguration('amcl'),
                              'params_file': params}.items()),

        # 道を探して、道に沿って走る
        Node(package='nav2_controller', executable='controller_server',
             name='controller_server', output='screen',
             respawn=True, respawn_delay=RESPAWN_DELAY_S,
             parameters=[params], remappings=to_nav),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', respawn=True, respawn_delay=RESPAWN_DELAY_S, parameters=[params]),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', respawn=True, respawn_delay=RESPAWN_DELAY_S,
             parameters=[params], remappings=to_nav),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', respawn=True, respawn_delay=RESPAWN_DELAY_S, parameters=[params]),
        # 上の部品を順番に起動する(Nav2 の部品は「設定 → 起動」の 2 段階で動き出す)
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'autostart': True, 'node_names': NAV_NODES,
                          'bond_timeout': BOND_TIMEOUT_S,
                          'attempt_respawn_reconnection': True,
                          'bond_respawn_max_duration': RESPAWN_WAIT_S}]),
    ])
