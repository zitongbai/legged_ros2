"""Exercise the Studio backend with a private ROS namespace and mocked outputs."""

from math import pi
from pathlib import Path
from time import monotonic
from unittest.mock import Mock
from uuid import uuid4

from legged_msgs.msg import GoalStatus, RLDiagnostics, StudioInput
from legged_teleop.keyboard import ZERO
from legged_teleop.studio import Studio
import pytest
import rclpy
from sensor_msgs.msg import JointState


@pytest.fixture
def studio():
    config = Path(__file__).resolve().parents[3] / 'robots/g1_description/config'
    # Load the same robot-specific keyboard profile without copying its YAML.
    rclpy.init(args=['--ros-args', '-r', '__ns:=/studio_test_' + uuid4().hex,
                     '-r', '__node:=keyboard_teleop', '--params-file',
                     str(config / 'keyboard_teleop.yaml')])
    node = Studio()
    try:
        for publisher in (node.status, node.goal, node.publisher, node.cancel_goal):
            publisher.publish = Mock()
        c = node.controllers
        c.states = {'evolution_controller': 'active', 'amp_controller': 'inactive'}
        c.updated = monotonic()
        node.joints(JointState(name=['joint']))
        node.diagnostics('evolution_controller', RLDiagnostics())
        feedback = GoalStatus(mode='hold')
        feedback.header.frame_id = 'odom'
        node.feedback(feedback)
        yield node
    finally:
        node.destroy_node()
        rclpy.shutdown()


def send(node, **kwargs):
    msg = StudioInput(**kwargs)
    msg.header.stamp = node.get_clock().now().to_msg()
    node.input(msg)
    node.tick(monotonic())


def test_motion_stop_release_and_stale_input(studio):
    send(studio, directions='wq', linear_gear=10, angular_gear=5)
    assert studio.command == (1.65, 0., .5)
    send(studio, directions='wq', stop=True)
    studio.cancel_goal.publish.assert_called_once()
    send(studio, directions='wq')
    assert studio.command == ZERO
    send(studio)
    send(studio, directions='w')
    assert studio.keys.velocity(monotonic())[0] == 1.65
    studio.tick(monotonic() + .35)
    assert studio.command == ZERO
    studio.input(StudioInput(directions='w'))
    assert not studio.keys.pressed


def test_goal_and_projection(studio):
    send(studio, goal=True, x=4., y=2., yaw=pi)
    goal = studio.goal.publish.call_args.args[0]
    assert goal.header.frame_id == 'odom'
    assert goal.pose.position.x == 4.
    assert goal.pose.orientation.z == pytest.approx(1)
    studio.mapping = True
    send(studio, goal=True, x=3.)
    studio.goal.publish.assert_called_once()
    studio.world = (4., 2., pi/2), monotonic()
    studio.odom = (0., 0., 0.), monotonic()
    send(studio, goal=True, x=4., y=3., yaw=pi/2)
    goal = studio.goal.publish.call_args.args[0]
    assert goal.pose.position.x == pytest.approx(1.)
    assert goal.pose.position.y == pytest.approx(0.)
    studio.feedback(GoalStatus(mode='pose', x=1.))
    studio.report()
    feedback = studio.status.publish.call_args.args[0]
    assert (feedback.x, feedback.y, feedback.yaw) == pytest.approx((4., 3., pi/2))
    studio.feedback(GoalStatus(mode='inactive'))
    send(studio, goal=True)
    assert studio.goal.publish.call_count == 2


def test_release_requires_fresh_confirmation(studio):
    c = studio.controllers
    c.request = Mock()
    send(studio, release_id=42)
    studio.report()
    assert not studio.status.publish.call_args.args[0].released_id
    c.updated = monotonic()
    studio.report()
    c.request.assert_called_once()
    assert c.request.call_args.args[0] is None
    assert not studio.status.publish.call_args.args[0].released_id
    c.states['evolution_controller'] = 'inactive'
    c.updated = monotonic()
    studio.report()
    assert studio.status.publish.call_args.args[0].released_id == 42
    send(studio, release_id=43)
    studio.report()
    assert not studio.status.publish.call_args.args[0].released_id
