"""
自分の位置を合わせる(AMCL)を起動する。自動操縦(nav.launch.py)がなくても使える.

    ./sim.sh            # シミュレーターでは、ふつうに起動する(./sim.sh noamcl で使わない)
    ./console.sh amcl:=true field:=example     # 実機で(PC で)

LiDAR の点(/scan)と、LiDAR に映る物だけの地図(/lidar_map)を重ねて、ロボットが地図のどこにいるかを
直し、TF の map → odom を出す。タイヤが滑ってオドメトリがずれても、地図とのずれが直る。

    ロボットが動いたとき … AMCL が自分で直す(update_min_d / update_min_a だけ動くたび)
    止まっているとき     … relocalize が period_s 秒ごとに、AMCL に直すように頼む

引数:
    map         … true: フィールドの地図のノード(field_map_node)も起動する
    amcl        … false: 何も起動しない(起動ファイルから、条件つきで読み込むため)
    field       … フィールドの名前(map:=true のとき)
    params_file … 設定(config/nav2_params.yaml の amcl と relocalize)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# 部品の「生きているよ」の合図(bond)を待つ時間 [s]。Nav2 の標準は 4 秒だが、シミュレーションなどで
# PC の CPU が忙しいと合図が遅れ、「止まった」とみなして全部を止めて起動し直すのをくり返す
# (状態に「An error has occurred during a node state transition」が出たり消えたりする)ので、長めにする
BOND_TIMEOUT_S = 10.0


def generate_launch_description():
    """起動のときの引数と、起動するもの(ノード・読み込むファイル)の一覧を作る."""
    share = get_package_share_directory('robot_nav')
    params = LaunchConfiguration('params_file')
    amcl = IfCondition(LaunchConfiguration('amcl'))
    return LaunchDescription([
        DeclareLaunchArgument('field', default_value='example'),
        DeclareLaunchArgument('map', default_value='true'),
        DeclareLaunchArgument('amcl', default_value='true'),
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(share, 'config', 'nav2_params.yaml')),

        # フィールドの地図(/map と /lidar_map)
        Node(package='field_map', executable='field_map_node', name='field_map', output='screen',
             parameters=[{'field': LaunchConfiguration('field')}],
             condition=IfCondition(LaunchConfiguration('map'))),

        # AMCL。地図が届いてから動き出す
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[params], condition=amcl),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'autostart': True, 'node_names': ['amcl'],
                          'bond_timeout': BOND_TIMEOUT_S}], condition=amcl),
        # 止まっているときも、定期的に直す
        Node(package='robot_nav', executable='relocalize', name='relocalize', output='screen',
             parameters=[params], condition=amcl),
    ])
