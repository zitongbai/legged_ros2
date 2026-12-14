#!/usr/bin/env python3
"""Manage only the onboard lidar_driver via the Unitree ROS 2 RobotState API."""

import argparse
import json
import time

import rclpy
from rclpy.node import Node
from unitree_api.msg import Request, Response


SERVICE_LIST = 1003
SERVICE_SWITCH = 1001
SERVICE = 'lidar_driver'
STATUS = {0: 'enabled', 1: 'disabled'}


class RobotState(Node):
    def __init__(self):
        super().__init__('unitree_lidar', start_parameter_services=False)
        self.sub = self.create_subscription(
            Response, '/api/robot_state/response', self.receive, 10)
        self.pub = self.create_publisher(Request, '/api/robot_state/request', 10)
        self.pending = None
        self.reply = None

    def receive(self, msg):
        if msg.header.identity == self.pending:
            self.reply = msg

    def call(self, api_id, parameter=None):
        deadline = time.monotonic() + 5
        while not (self.pub.get_subscription_count() and
                   self.count_publishers(self.sub.topic_name)):
            if time.monotonic() >= deadline:
                raise RuntimeError('No robot_state service. Check DDS interface and domain.')
            rclpy.spin_once(self, timeout_sec=0.05)
        # DDS discovery can precede delivery on the response topic. Retry reads only.
        waits = (0.5, 1.0, 3.5) if api_id == SERVICE_LIST else (5.0,)
        for wait in waits:
            if self.count_publishers(self.sub.topic_name) != 1:
                raise RuntimeError('Expected exactly one robot_state responder on this DDS domain')
            req = Request()
            req.header.identity.api_id = api_id
            req.header.identity.id = time.monotonic_ns()
            if parameter is not None:
                req.parameter = json.dumps(parameter)
            self.pending, self.reply = req.header.identity, None
            self.pub.publish(req)
            deadline = time.monotonic() + wait
            while self.reply is None and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.05)
            if self.reply is None:
                continue
            if self.reply.header.status.code:
                raise RuntimeError(f'API {api_id} returned {self.reply.header.status.code}')
            return json.loads(self.reply.data)
        raise RuntimeError(f'API {api_id} timed out. Check status before retrying.')


def status(call):
    services = call(SERVICE_LIST)
    entries = [s for s in services if s['name'] == SERVICE]
    if len(entries) != 1 or entries[0]['status'] not in STATUS:
        raise RuntimeError('Missing or ambiguous lidar_driver status')
    return entries[0]


def manage(call, command):
    entry = status(call)
    if command == 'status':
        return entry
    target = {'enable': 0, 'disable': 1}[command]
    if entry['status'] == target:
        return entry
    if entry['protect']:
        raise RuntimeError('lidar_driver is protected')
    # Unitree switch=1 enables a service, while status=0 means enabled.
    call(SERVICE_SWITCH, {'name': SERVICE, 'switch': int(command == 'enable')})
    entry = status(call)
    if entry['status'] != target:
        raise RuntimeError(f'Switch not confirmed. Current state: {STATUS[entry["status"]]}')
    return entry


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('command', choices=('status', 'enable', 'disable'))
    args = parser.parse_args()
    rclpy.init(args=[])
    node = RobotState()
    try:
        entry = manage(node.call, args.command)
        print(f'{SERVICE} {STATUS[entry["status"]]} (protected={bool(entry["protect"])})')
    except (RuntimeError, ValueError, KeyError, TypeError) as exc:
        raise SystemExit(f'{SERVICE}: {exc}') from exc
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
