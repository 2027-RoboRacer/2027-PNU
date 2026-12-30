#!/usr/bin/env python3
# Copyright 2026 2026_IFAC contributors
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Verify that losing obstacle messages stops the car and that it recovers afterwards."""

import math
import sys
import time

from f110_msgs.msg import Obstacle, ObstacleArray, OTWpntArray, StateMachine
from f110_msgs.msg import Wpnt, WpntArray
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

STALE_TIMEOUT_SEC = 1.0  # obstacle_stale_timeout_sec


def latched_qos():
    """Return the transient-local QoS used by global waypoints and state."""
    qos = QoSProfile(depth=1)
    qos.reliability = ReliabilityPolicy.RELIABLE
    qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
    return qos


class StaleObstacleMemoryProbe(Node):
    """Silence perception after commitment, then bring it back."""

    def __init__(self):
        super().__init__('stale_obstacle_memory_probe')
        self.global_pub = self.create_publisher(
            WpntArray, '/global_waypoints', latched_qos())
        self.obstacle_pub = self.create_publisher(
            ObstacleArray, '/confirmed_static_obs', 10)
        self.odom_pub = self.create_publisher(
            Odometry, '/car_state/frenet/odom', 10)
        self.state_pub = self.create_publisher(
            StateMachine, '/state', latched_qos())
        self.avoid_sub = self.create_subscription(
            OTWpntArray, '/avoid_waypoints', self.on_avoid, 10)

        self.stage = 'initial'
        self.ego_s = 0.0
        self.publish_obstacles = True
        self.sensor_cut_time = None
        self.speed = 1.0
        self.stop_outputs = 0
        self.passed = False
        self.failure = ''
        self.timer = self.create_timer(0.025, self.publish_inputs)

    @staticmethod
    def reference():
        """Create an ordered straight race line with finite track widths."""
        message = WpntArray()
        message.header.frame_id = 'map'
        for index in range(300):
            waypoint = Wpnt()
            waypoint.id = index
            waypoint.s_m = 0.1 * index
            waypoint.x_m = waypoint.s_m
            waypoint.y_m = 0.0
            waypoint.psi_rad = 0.0
            waypoint.kappa_radpm = 0.0
            waypoint.vx_mps = 2.0
            waypoint.d_left = 1.5
            waypoint.d_right = 1.5
            message.wpnts.append(waypoint)
        return message

    @staticmethod
    def obstacle():
        """Create one detector-style static obstacle near the race line."""
        obstacle = Obstacle()
        obstacle.id = 41
        obstacle.has_cartesian = True
        obstacle.is_static = True
        obstacle.is_visible = True
        obstacle.x_center = 7.0
        obstacle.y_center = 0.0
        obstacle.x_min = 6.8
        obstacle.x_max = 7.2
        obstacle.y_min = -0.2
        obstacle.y_max = 0.2
        obstacle.s_start = 6.8
        obstacle.s_end = 7.2
        obstacle.s_center = 7.0
        obstacle.d_right = -0.2
        obstacle.d_left = 0.2
        obstacle.d_center = 0.0
        obstacle.radius = 0.5 * math.hypot(0.4, 0.4)
        obstacle.size = 2.0 * obstacle.radius
        return obstacle

    def publish_inputs(self):
        """Keep localization fresh while deliberately stopping obstacle input."""
        stamp = self.get_clock().now().to_msg()
        reference = self.reference()
        reference.header.stamp = stamp
        self.global_pub.publish(reference)

        if self.publish_obstacles:
            obstacles = ObstacleArray()
            obstacles.header.stamp = stamp
            obstacles.header.frame_id = 'map'
            obstacles.obstacles.append(self.obstacle())
            self.obstacle_pub.publish(obstacles)

        odometry = Odometry()
        odometry.header.stamp = stamp
        odometry.header.frame_id = 'map'
        odometry.pose.pose.position.x = self.ego_s
        odometry.pose.pose.position.y = 0.0
        odometry.twist.twist.linear.x = self.speed
        self.odom_pub.publish(odometry)

        state = StateMachine()
        state.header.stamp = stamp
        state.header.frame_id = 'map'
        state.state = StateMachine.STATE_AVOID
        self.state_pub.publish(state)

    def on_avoid(self, message):
        """Expect: avoidance, then a stop while perception is silent, then avoidance again."""
        if self.stage == 'initial':
            if not self.is_avoidance(message):
                return
            self.publish_obstacles = False
            self.sensor_cut_time = time.monotonic()
            self.stage = 'stale'
            self.get_logger().info('stopped /confirmed_static_obs after commitment')
            return

        silent_sec = time.monotonic() - self.sensor_cut_time
        if self.stage == 'stale':
            if not message.wpnts:
                self.failure = 'path became empty while perception was silent'
                return
            stopped = all(waypoint.vx_mps == 0.0 for waypoint in message.wpnts)
            if stopped and silent_sec < STALE_TIMEOUT_SEC - 0.1:
                self.failure = f'stopped after only {silent_sec:.2f} s'
            elif not stopped and silent_sec > STALE_TIMEOUT_SEC + 0.3:
                self.failure = f'still driving after {silent_sec:.2f} s without perception'
            elif stopped:
                self.stop_outputs += 1
                if silent_sec > STALE_TIMEOUT_SEC + 1.0:
                    self.speed = 0.0
                    self.publish_obstacles = True
                    self.stage = 'recovered'
            return

        if self.stage == 'recovered' and self.is_avoidance(message):
            self.passed = True

    @staticmethod
    def is_avoidance(message):
        """Return whether the path drives around the obstacle."""
        return bool(message.wpnts) and \
            max(abs(waypoint.d_m) for waypoint in message.wpnts) >= 0.35 and \
            max(waypoint.vx_mps for waypoint in message.wpnts) > 0.0


def main():
    """Run the probe against a fresh local_planner_node."""
    rclpy.init()
    node = StaleObstacleMemoryProbe()
    deadline = time.monotonic() + 12.0
    try:
        while (
                rclpy.ok() and time.monotonic() < deadline and
                not node.passed and not node.failure):
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.passed:
            print(
                f'PASS: published {node.stop_outputs} stop paths while perception was silent '
                'and resumed avoidance after it returned')
            return 0
        print(f'FAIL: {node.failure or f"stuck in stage {node.stage}"}')
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
