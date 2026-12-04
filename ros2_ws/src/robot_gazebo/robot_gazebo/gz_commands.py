"""
Gazebo に送るものを作る計算(gz_link が使う。ROS に依存しないので、PC だけでテストできる).

    body_command        … 足回りの速さに、滑り・向きのずれを足す
    *_request           … gz service の --req に書く文字(protobuf のテキストの形)
    gz_service_command  … gz service を呼ぶコマンドの並び
"""

import math

from . import sdf


def body_command(vx, vy, wz, slip=0.0, drift_rad_s=0.0):
    """足回りの速さ(体の座標)に、滑りと向きのずれを足した、Gazebo に送る速さ."""
    k = 1.0 - min(0.9, max(0.0, slip))
    return vx * k, vy * k, wz * k + drift_rad_s


def pose_request(name, x, y, yaw, z=0.0):
    """置き直しの頼み(gz service .../set_pose の --req。gz.msgs.Pose)."""
    return (f'name: "{name}", position: {{x: {x:.4f}, y: {y:.4f}, z: {z:.4f}}}, '
            f'orientation: {{x: 0, y: 0, z: {math.sin(yaw / 2):.6f}, w: {math.cos(yaw / 2):.6f}}}')


def create_request(name, x, y, radius):
    """障害物を出す頼み(gz service .../create の --req。gz.msgs.EntityFactory)."""
    return (f'sdf: "{sdf.obstacle_sdf(name, radius)}", name: "{name}", '
            f'pose: {{position: {{x: {x:.4f}, y: {y:.4f}, z: 0}}}}')


def remove_request(name):
    """障害物を消す頼み(gz service .../remove の --req。gz.msgs.Entity)."""
    return f'name: "{name}", type: MODEL'


def gz_service_command(world, service, reqtype, request):
    """Gazebo のサービスを呼ぶコマンド(gz service)の並び."""
    return ['gz', 'service', '-s', f'/world/{world}/{service}', '--reqtype', reqtype,
            '--reptype', 'gz.msgs.Boolean', '--timeout', '2000', '--req', request]
