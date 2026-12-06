"""
Gazebo(Harmonic)でシミュレーションの世界を動かす(./sim.sh gz。drive_common.launch.py が読み込む).

    field  … field_map の fields/ のフィールドの名前(example)。そのファイルから世界(SDF)を作る
    start  … スタート位置の名前(red など)。空なら red、なければ (0, 0)
    gui    … true: Gazebo の画面も開く / false: 画面なしで動かす(軽い)

起動するもの:
    gz sim            … 作った世界(/tmp/robot_gazebo/フィールドの名前.sdf)を動かす
    ros_gz_bridge     … Gazebo と ROS のトピックをつなぐ(速さの指令、本当の位置、LiDAR)
    gz_link           … 今までのシミュレーションとつなぐ(robot_gazebo/gz_link.py の説明を見る)

フィールドの地図(/map)、本当の位置(/sim/truth)、置き直しは、今までどおり field_map の
sim_world_node が受け持つ(sim_world.launch.py の truth_topic:=/sim/gz_truth)。
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

OUT_DIR = '/tmp/robot_gazebo'


def _setup(context):
    """フィールドのファイルから世界(SDF)を作って書き出し、Gazebo・ブリッジ・gz_link を起動する."""
    from field_map import field as fm
    from robot_gazebo import sdf
    name = context.launch_configurations['field']
    field = fm.load_field(fm.resolve_field_path(name))
    start = sdf.start_pose(field, context.launch_configurations.get('start', ''))
    os.makedirs(OUT_DIR, exist_ok=True)
    path = os.path.join(OUT_DIR, f'{os.path.splitext(os.path.basename(name))[0]}.sdf')
    with open(path, 'w', encoding='utf-8') as f:
        f.write(sdf.world_sdf(field, start))
    gui = context.launch_configurations.get('gui', 'true') == 'true'
    # -r: すぐ動かし始める / -s: 画面なし(サーバーだけ)
    gz_args = f'-r {path}' if gui else f'-r -s {path}'
    robot = sdf.ROBOT
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                FindPackageShare('ros_gz_sim').perform(context), 'launch', 'gz_sim.launch.py')),
            launch_arguments={'gz_args': gz_args, 'on_exit_shutdown': 'true'}.items()),
        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
             output='screen',
             arguments=[f'/model/{robot}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                        f'/model/{robot}/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                        f'/{sdf.LIDAR_TOPIC}@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan'],
             remappings=[(f'/{sdf.LIDAR_TOPIC}', '/gz/scan')]),
        Node(package='robot_gazebo', executable='gz_link', name='gz_link', output='screen',
             parameters=[{'world': sdf.WORLD, 'robot': robot}]),
    ]


def generate_launch_description():
    """起動のときの引数(field / start / gui)を決める."""
    return LaunchDescription([
        DeclareLaunchArgument('field', default_value='example'),
        DeclareLaunchArgument('start', default_value=''),
        DeclareLaunchArgument('gui', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
