from math import pi
from unittest.mock import Mock

from geometry_msgs.msg import PoseStamped, Twist
from legged_teleop.velocity_to_goal import Lookahead, VelocityToGoal
import pytest
import rclpy


def test_planar_projection_and_hold():
    project = Lookahead(2., 1.5, 1.5, 1.)
    origin = (1., 2., pi / 2)
    assert project.target(origin, .5, 0, .5) == pytest.approx((1, 3, pi / 2 + .75))
    assert project.target(origin, 3, 4, -9) == pytest.approx((-.2, 2.9, pi / 2 - 1))
    assert project.target(origin, 0, 0, 0) == origin
    assert project.target((2., 3., 4.), 0, 0, 0) == origin
    with pytest.raises(ValueError):
        project.target(origin, float('nan'), 0, 0)


def test_goal_requires_fresh_pose():
    rclpy.init(args=['--ros-args', '-r', '__ns:=/goal_test'])
    node = VelocityToGoal()
    node.pub.publish = Mock()
    try:
        pose = PoseStamped()
        pose.header.frame_id = 'odom'
        pose.header.stamp = node.get_clock().now().to_msg()
        pose.pose.orientation.w = 1.
        cmd = Twist()
        cmd.linear.x = .5
        node.anchor(pose)
        node.command(cmd)
        assert node.pub.publish.call_args.args[0].pose.position.x == 1.
        node.stamp -= 1000000000
        node.command(cmd)
        node.reset(None)
        node.anchor(pose)
        node.command(cmd)
        assert node.pub.publish.call_count == 1
    finally:
        node.destroy_node()
        rclpy.shutdown()
