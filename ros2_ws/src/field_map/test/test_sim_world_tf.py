"""sim_world_node が、置き直すたびに新しい map → odom を /tf_static に出すか(ROS 2 で動かす)."""

import math
import os
import time

from field_map.sim_world_node import SimWorld, TF_STATIC_QOS
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from tf2_msgs.msg import TFMessage


@pytest.fixture
def nodes():
    # ほかのテストや、動いているシミュレーションと混ざらないように、別の番号を使う
    os.environ['ROS_DOMAIN_ID'] = '199'
    rclpy.init()
    world = SimWorld()
    probe = rclpy.create_node('tf_probe')
    executor = SingleThreadedExecutor()
    executor.add_node(world)
    executor.add_node(probe)
    yield world, probe, executor
    executor.shutdown()
    world.destroy_node()
    probe.destroy_node()
    rclpy.try_shutdown()


def _spin_until(executor, done, timeout=5.0):
    end = time.time() + timeout
    while time.time() < end and not done():
        executor.spin_once(timeout_sec=0.05)
    return done()


def _odom(x, y):
    msg = Odometry()
    msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
    msg.pose.pose.orientation.w = 1.0
    return msg


def test_map_to_odom_follows_teleport(nodes):
    world, probe, executor = nodes
    got = []
    probe.create_subscription(TFMessage, '/tf_static', got.append, TF_STATIC_QOS)

    def latest():
        for msg in reversed(got):
            for t in msg.transforms:
                if (t.header.frame_id, t.child_frame_id) == ('map', 'odom'):
                    return t.transform.translation.x, t.transform.translation.y
        return None

    # 最初のオドメトリで、赤のスタート位置 (-2.5, -1.5) に置かれる(オドメトリは (0.9, 0))
    world.on_odom(_odom(0.9, 0.0))
    assert _spin_until(executor, lambda: latest() is not None
                       and math.isclose(latest()[0], -3.4, abs_tol=1e-6))
    assert latest()[1] == pytest.approx(-1.5)

    # 置き直すと、map → odom も新しい値になる(前は最初の値のままだった)
    target = PoseStamped()
    target.pose.position.x, target.pose.position.y = 1.0, 2.0
    target.pose.orientation.w = 1.0
    world.on_teleport(target)
    assert _spin_until(executor, lambda: latest() == pytest.approx((0.1, 2.0)))
