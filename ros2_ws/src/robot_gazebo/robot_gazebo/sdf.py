"""
フィールドのファイル(field_map の fields/*.yaml)から、Gazebo の世界(SDF)を作る.

ROS にも Gazebo にも依存しないので、PC だけでテストできる(test/test_sdf.py)。

    世界の名前は WORLD(field)、ロボットのモデルの名前は ROBOT(robot)。
    座標はフィールドのファイルと同じ(x が前、y が左、単位は m)。Gazebo の世界の原点 = 地図の原点。

ロボットは、上から見て四角い箱(ROBOT_SIZE)。タイヤは作らず、床との摩擦を 0 にして、
VelocityControl(足回りが「こう動いた」という速さを、そのまま体に与える)ですべらせる。
スワーブでもオムニでも同じ動きになる(タイヤの動きは、今までどおり fake_modules などが計算する)。
壁や障害物にはぶつかって止まる(物理は Gazebo)。

    LiDAR   … gpu_lidar(トピック LIDAR_TOPIC)。高さはフィールドの lidar_height
    本当の位置 … OdometryPublisher(/model/robot/odometry。世界の座標)

試しに作って見るとき:
    ros2 run robot_gazebo make_world example > /tmp/field.sdf
    gz sim /tmp/field.sdf
"""

import math
import sys
from xml.sax.saxutils import escape

WORLD = 'field'
ROBOT = 'robot'
LIDAR_TOPIC = 'lidar'
ROBOT_SIZE = 0.38           # ロボットの四角の 1 辺 [m](robot_radius 0.27 の円に入る大きさ。本物は凸の形)
ROBOT_HEIGHT = 0.30         # 箱の高さ [m]
ROBOT_MASS = 15.0           # [kg]
CEILING = 2.0               # 「天井まで」の図形(z_max なし)を、この高さの物にする [m]
WALL_HEIGHT = 0.5           # まわりの壁の高さ [m]
LIDAR_DEFAULT_HEIGHT = 0.2  # フィールドに lidar_height がないときの LiDAR の高さ [m]


def _f(v):
    """SDF に書く数(小さい桁は切る)."""
    text = f'{v:.6f}'.rstrip('0').rstrip('.')
    return '0' if text in ('-0', '') else text


def _pose(x=0.0, y=0.0, z=0.0, yaw=0.0):
    """世界のファイル(SDF)の <pose> を作る(高さ z と向き yaw だけ)."""
    return f'<pose>{_f(x)} {_f(y)} {_f(z)} 0 0 {_f(yaw)}</pose>'


def box_from_corners(points):
    """
    4 つの角(field の box の並び)から、(中心 x, 中心 y, 大きさ x, 大きさ y, 向き rad).

    長方形でなければ None(多角形として扱う)。
    """
    if len(points) != 4:
        return None
    (x0, y0), (x1, y1), (x2, y2), (x3, y3) = points
    ax, ay = x0 - x1, y0 - y1      # 1 → 0(x の向きの辺)
    bx, by = x1 - x2, y1 - y2      # 2 → 1(y の向きの辺)
    la, lb = math.hypot(ax, ay), math.hypot(bx, by)
    if la < 1e-9 or lb < 1e-9:
        return None
    if abs(ax * bx + ay * by) > 1e-6 * la * lb:     # 直角でない
        return None
    if abs((x0 - x3) - (x1 - x2)) > 1e-6 or abs((y0 - y3) - (y1 - y2)) > 1e-6:
        return None                                  # 平行四辺形でない
    cx, cy = (x0 + x1 + x2 + x3) / 4.0, (y0 + y1 + y2 + y3) / 4.0
    return cx, cy, la, lb, math.atan2(ay, ax)


def _z_range(shape):
    """形の下と上の高さ(上が決まっていなければ天井まで)."""
    z_max = shape.z_max if math.isfinite(shape.z_max) else CEILING
    return shape.z_min, max(shape.z_min + 0.001, z_max)


def _static_model(name, geometry, pose, color='0.55 0.6 0.7 1'):
    """動かない物 1 つ(見た目とぶつかる形が同じ)."""
    return (f'<model name="{escape(name)}"><static>true</static>{pose}<link name="link">'
            f'<collision name="collision"><geometry>{geometry}</geometry></collision>'
            f'<visual name="visual"><geometry>{geometry}</geometry>'
            f'<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>'
            '</visual></link></model>')


def shape_model(shape, index):
    """field.Shape 1 つを、動かない物の SDF にする."""
    z0, z1 = _z_range(shape)
    h = z1 - z0
    name = f'shape_{index}'
    if shape.kind == 'circle':
        cx, cy = shape.center
        geom = f'<cylinder><radius>{_f(shape.radius)}</radius><length>{_f(h)}</length></cylinder>'
        return _static_model(name, geom, _pose(cx, cy, z0 + h / 2))
    box = box_from_corners(shape.points) if shape.kind == 'box' else None
    if box is not None:
        cx, cy, sx, sy, yaw = box
        geom = f'<box><size>{_f(sx)} {_f(sy)} {_f(h)}</size></box>'
        return _static_model(name, geom, _pose(cx, cy, z0 + h / 2, yaw))
    # 多角形: 床の形を上に伸ばした物(polyline)
    pts = ''.join(f'<point>{_f(x)} {_f(y)}</point>' for x, y in shape.points)
    geom = f'<polyline>{pts}<height>{_f(h)}</height></polyline>'
    return _static_model(name, geom, _pose(0, 0, z0))


def border_models(field):
    """まわりの壁 4 枚(厚さ border。0 なら作らない)."""
    t = field.border
    if t <= 0:
        return []
    x0, x1, y0, y1 = field.x_min, field.x_max, field.y_min, field.y_max
    w, d = x1 - x0, y1 - y0
    z = WALL_HEIGHT / 2
    walls = [  # 名前, 中心 x, 中心 y, 大きさ x, 大きさ y(フィールドの内側に、厚さ t で置く)
        ('wall_bottom', (x0 + x1) / 2, y0 + t / 2, w, t),
        ('wall_top', (x0 + x1) / 2, y1 - t / 2, w, t),
        ('wall_left', x0 + t / 2, (y0 + y1) / 2, t, d),
        ('wall_right', x1 - t / 2, (y0 + y1) / 2, t, d),
    ]
    return [_static_model(n, f'<box><size>{_f(sx)} {_f(sy)} {_f(WALL_HEIGHT)}</size></box>',
                          _pose(cx, cy, z), '0.4 0.45 0.55 1')
            for n, cx, cy, sx, sy in walls]


def lidar_height(field):
    """光線を出す高さ(フィールドのファイルで決めた 1 つ目、なければ決まった高さ)."""
    heights = getattr(field, 'lidar_heights', ()) or ()
    return float(heights[0]) if heights else LIDAR_DEFAULT_HEIGHT


def robot_model(start=(0.0, 0.0, 0.0), lidar_z=LIDAR_DEFAULT_HEIGHT, laser=(0.0, 0.0, 0.0),
                range_max=12.0, samples=360):
    """
    ロボットのモデル(start = (x, y, 向き rad) に置く)。laser = LiDAR の (x, y, 向き rad).

    床との摩擦を 0 にして、VelocityControl で体ごと動かす。
    """
    s, h, m = ROBOT_SIZE, ROBOT_HEIGHT, ROBOT_MASS
    inertia_xy = m * (s * s + h * h) / 12.0
    inertia_z = m * (s * s + s * s) / 12.0
    lx, ly, lyaw = laser
    body = f'<box><size>{_f(s)} {_f(s)} {_f(h)}</size></box>'
    no_friction = ('<surface><friction><ode><mu>0</mu><mu2>0</mu2></ode>'
                   '<bullet><friction>0</friction><friction2>0</friction2></bullet>'
                   '</friction></surface>')
    return f"""<model name="{ROBOT}">
  {_pose(start[0], start[1], 0.0, start[2])}
  <link name="base_link">
    <pose>0 0 {_f(h / 2 + 0.005)} 0 0 0</pose>
    <inertial><mass>{_f(m)}</mass><inertia><ixx>{_f(inertia_xy)}</ixx><iyy>{_f(inertia_xy)}</iyy>
      <izz>{_f(inertia_z)}</izz><ixy>0</ixy><ixz>0</ixz><iyz>0</iyz></inertia></inertial>
    <collision name="collision"><geometry>{body}</geometry>{no_friction}</collision>
    <visual name="visual"><geometry>{body}</geometry>
      <material><ambient>0.85 0.2 0.2 1</ambient><diffuse>0.85 0.2 0.2 1</diffuse></material>
    </visual>
    <visual name="front"><pose>{_f(s / 2 - 0.04)} 0 {_f(h / 2 + 0.005)} 0 0 0</pose>
      <geometry><box><size>0.06 0.12 0.01</size></box></geometry>
      <material><ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse></material>
    </visual>
    <sensor name="lidar" type="gpu_lidar">
      <pose>{_f(lx)} {_f(ly)} {_f(lidar_z - h / 2 - 0.005)} 0 0 {_f(lyaw)}</pose>
      <topic>{LIDAR_TOPIC}</topic>
      <gz_frame_id>laser</gz_frame_id>
      <update_rate>10</update_rate>
      <always_on>true</always_on>
      <visualize>true</visualize>
      <lidar>
        <scan><horizontal><samples>{samples}</samples><resolution>1</resolution>
          <min_angle>{_f(-math.pi)}</min_angle>
          <max_angle>{_f(math.pi - 2 * math.pi / samples)}</max_angle></horizontal></scan>
        <range><min>0.12</min><max>{_f(range_max)}</max><resolution>0.01</resolution></range>
        <noise><type>gaussian</type><mean>0</mean><stddev>0.01</stddev></noise>
      </lidar>
    </sensor>
  </link>
  <plugin filename="gz-sim-velocity-control-system" name="gz::sim::systems::VelocityControl">
    <topic>/model/{ROBOT}/cmd_vel</topic>
  </plugin>
  <plugin filename="gz-sim-odometry-publisher-system" name="gz::sim::systems::OdometryPublisher">
    <odom_frame>map</odom_frame>
    <robot_base_frame>base_link</robot_base_frame>
    <odom_publish_frequency>50</odom_publish_frequency>
    <dimensions>2</dimensions>
  </plugin>
</model>"""


def world_sdf(field, start=(0.0, 0.0, 0.0), laser=(0.0, 0.0, 0.0)):
    """フィールド 1 枚分の世界(ロボットも入れる)の SDF の文字."""
    models = border_models(field)
    models += [shape_model(s, i) for i, s in enumerate(field.shapes)]
    models_text = ''.join(models)
    return f"""<?xml version="1.0"?>
<!-- {escape(field.name)} から robot_gazebo が作った世界(書き換えても、起動するたびに作り直される) -->
<sdf version="1.9">
<world name="{WORLD}">
  <physics name="1ms" type="ignored"><max_step_size>0.002</max_step_size>
    <real_time_factor>1.0</real_time_factor></physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics"/>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
    <render_engine>ogre2</render_engine>
  </plugin>
  <gravity>0 0 -9.8</gravity>
  <scene><ambient>0.8 0.8 0.8 1</ambient><background>0.9 0.92 0.95 1</background>
    <grid>false</grid></scene>
  <light type="directional" name="sun"><cast_shadows>false</cast_shadows>
    <pose>0 0 10 0 0 0</pose><diffuse>0.9 0.9 0.9 1</diffuse><specular>0.2 0.2 0.2 1</specular>
    <direction>-0.3 0.2 -1</direction></light>
  <model name="ground"><static>true</static><link name="link">
    <collision name="collision"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane>
      </geometry></collision>
    <visual name="visual"><geometry><plane><normal>0 0 1</normal><size>40 40</size></plane>
      </geometry><material><ambient>0.95 0.95 0.95 1</ambient><diffuse>0.95 0.95 0.95 1</diffuse>
      </material></visual></link></model>
  {models_text}
  {robot_model(start, lidar_height(field), laser)}
</world>
</sdf>
"""


def obstacle_sdf(name, radius, height=0.5):
    """シミュレーターで置く障害物(円柱)。gz service の文字に入れるので、" を使わない."""
    geom = f'<cylinder><radius>{_f(radius)}</radius><length>{_f(height)}</length></cylinder>'
    return (f"<?xml version='1.0'?><sdf version='1.9'><model name='{name}'><static>true</static>"
            f"<link name='link'><pose>0 0 {_f(height / 2)} 0 0 0</pose>"
            f"<collision name='c'><geometry>{geom}</geometry></collision>"
            f"<visual name='v'><geometry>{geom}</geometry><material>"
            '<ambient>0.9 0.5 0.1 1</ambient><diffuse>0.9 0.5 0.1 1</diffuse></material>'
            '</visual></link></model></sdf>')


def start_pose(field, name=''):
    """スタート位置 (x, y, 向き rad)。name がなければ red、それもなければ (0, 0, 0)."""
    poses = getattr(field, 'start_poses', {}) or {}
    pose = poses.get(name) or poses.get('red')
    if not pose:
        return (0.0, 0.0, 0.0)
    return (float(pose[0]), float(pose[1]), math.radians(float(pose[2])))


def main():
    """フィールドの名前(またはパス)を受け取り、世界の SDF を表示する."""
    from field_map import field as fm
    name = sys.argv[1] if len(sys.argv) > 1 else 'example'
    field = fm.load_field(fm.resolve_field_path(name))
    sys.stdout.write(world_sdf(field, start_pose(field)))


if __name__ == '__main__':
    main()
