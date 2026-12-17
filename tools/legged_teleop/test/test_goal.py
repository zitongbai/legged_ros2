from math import pi
from unittest.mock import Mock

from geometry_msgs.msg import PoseStamped, Twist
from legged_teleop.goal_manager import GoalManager, Lookahead
import pytest
import rclpy
from std_msgs.msg import Header


def test_planar_projection():
    project = Lookahead(2., 1.5, 1.5, 1.)
    origin = (1., 2., pi / 2)
    assert project.target(origin, .5, 0, .5) == pytest.approx((1, 3, pi / 2 + .75))
    assert project.target(origin, 3, 4, -9) == pytest.approx((-.2, 2.9, pi / 2 - 1))
    with pytest.raises(ValueError):
        project.target(origin, float('nan'), 0, 0)


def pose(node, x, frame='odom'):
    msg = PoseStamped()
    msg.header.frame_id = frame
    msg.header.stamp = node.get_clock().now().to_msg()
    msg.pose.orientation.w = 1.
    msg.pose.position.x = float(x)
    return msg


@pytest.fixture
def node():
    rclpy.init(args=['--ros-args', '-r', '__ns:=/goal_test'])
    manager = GoalManager()
    manager.pub.publish = Mock()
    manager.status.publish = Mock()
    try:
        manager.session(pose(manager, 0).header)
        manager.anchor(pose(manager, 1))
        yield manager
    finally:
        manager.destroy_node()
        rclpy.shutdown()


def status(node):
    node.report()
    return node.status.publish.call_args.args[0]


def reference(node, mode='hold'):
    node.pub.publish.reset_mock()
    node.tick()
    node.pub.publish.assert_called_once()
    msg = node.pub.publish.call_args.args[0]
    feedback = status(node)
    assert feedback.mode == mode
    assert msg.header.frame_id == feedback.header.frame_id == 'odom'
    assert (msg.pose.position.x, msg.pose.position.y) == (feedback.x, feedback.y)
    return msg.pose.position.x


def test_pose_and_hold(node):
    assert reference(node) == 1
    node.anchor(pose(node, 2))
    assert reference(node) == 1
    goal = pose(node, 7)
    node.goal(goal)
    node.command(Twist())
    malformed = pose(node, 9)
    malformed.header.stamp.sec = -1
    node.goal(malformed)
    node.goal(pose(node, 9, 'map'))
    node.goal(pose(node, float('nan')))
    assert reference(node, 'pose') == 7
    node.cancel(None)
    node.goal(goal)
    node.anchor(pose(node, 3))
    assert reference(node) == 2


@pytest.mark.parametrize('stop', ['zero', 'timeout', 'wall_timeout', 'invalid', 'pose'])
def test_velocity_takeover(node, stop):
    node.goal(pose(node, 7))
    cmd = Twist()
    cmd.linear.x = .5
    node.command(cmd)
    assert reference(node, 'velocity') == 2
    node.anchor(pose(node, 2))
    assert reference(node, 'velocity') == 3
    if stop == 'timeout':
        node.cmd_stamp -= 400000000
    elif stop == 'wall_timeout':
        node.cmd_received -= 1
    elif stop == 'pose':
        node.goal(pose(node, 8))
    else:
        cmd.linear.x = 0. if stop == 'zero' else float('nan')
        node.command(cmd)
    mode, expected = ('pose', 8) if stop == 'pose' else ('hold', 2)
    assert reference(node, mode) == expected
    node.anchor(pose(node, 4))
    assert reference(node, mode) == expected


def test_reset_and_session(node):
    old = pose(node, 7)
    node.goal(old)
    node.stamp -= 1000000000
    assert status(node).mode == 'waiting'
    node.tick()
    node.pub.publish.assert_not_called()
    node.anchor(pose(node, 2))
    assert reference(node) == 2
    node.goal(pose(node, 8))
    node.reset(None)
    node.anchor(pose(node, 3))
    assert reference(node) == 3
    node.session(Header())
    assert status(node).mode == 'inactive'
    node.anchor(pose(node, 4))
    node.pub.publish.reset_mock()
    node.tick()
    node.pub.publish.assert_not_called()
    node.session(pose(node, 0).header)
    node.anchor(pose(node, 5))
    node.goal(old)
    assert reference(node) == 5
