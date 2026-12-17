"""Inspect launch plans without starting ROS processes or drivers."""

from pathlib import Path
from unittest.mock import patch

from launch import LaunchDescription, LaunchService
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from launch_ros.utilities import evaluate_parameters
from legged_description.bringup import include
import pytest


@pytest.fixture(params=['g1_description', 'go2_description'])
def package(request):
    return request.param


@pytest.fixture
def plan():
    return _launch_plan


def _launch_plan(package, entry, *, reject=False, **args):
    nodes = []

    def inspect(node, context):
        executable = node.node_executable
        if not isinstance(executable, str):
            executable = executable.perform(context)
        params = evaluate_parameters(context, node._Node__parameters)
        if executable == 'spawner':
            params = [context.perform_substitution(arg[0]) for arg in node.cmd[1:]]
        if executable == 'rviz2':
            params = [Path(context.perform_substitution(node.cmd[2][0]))]
        nodes.append((executable, params))

    service = LaunchService()
    service.include_launch_description(LaunchDescription([include(package, entry, **args)]))
    with patch.object(Node, 'execute', inspect), \
            patch.object(ExecuteProcess, 'execute', side_effect=AssertionError):
        status = service.run()
    if reject:
        assert status != 0 and not nodes
    else:
        assert status == 0
    return nodes
