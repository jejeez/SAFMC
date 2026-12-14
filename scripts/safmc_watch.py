#!/usr/bin/env python3
"""One line a second for the explorer bench test (safmc.sh watch). Only listens."""
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from quadrotor_msgs.msg import PositionCommand
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String


def main():
    rclpy.init()
    node = rclpy.create_node('safmc_watch')
    seen = {}

    def keep(name):
        return lambda m: seen.__setitem__(name, (node.get_clock().now().nanoseconds * 1e-9, m))

    node.create_subscription(String, '/fsm/explorer_state', keep('state'), 5)
    node.create_subscription(Odometry, '/Odometry_hf', keep('odom'), qos_profile_sensor_data)
    node.create_subscription(PoseStamped, '/move_base_simple/goal', keep('goal'), 5)
    node.create_subscription(PositionCommand, '/position_cmd', keep('cmd'), qos_profile_sensor_data)

    def fresh(name, age):
        item = seen.get(name)
        return item[1] if item and node.get_clock().now().nanoseconds * 1e-9 - item[0] <= age else None

    def show():
        state, odom, goal, cmd = fresh('state', 1.0), fresh('odom', 0.5), fresh('goal', 1e9), fresh('cmd', 0.3)
        parts = [f'{state.data if state else "(not exploring)":<20}']
        if odom:
            p, q = odom.pose.pose.position, odom.pose.pose.orientation
            yaw = math.degrees(math.atan2(2 * (q.x * q.y + q.z * q.w), 1 - 2 * (q.y * q.y + q.z * q.z)))
            parts.append(f'drone {p.x:6.2f} {p.y:6.2f} h {p.z:4.2f} nose {yaw:4.0f}')
        else:
            parts.append('no odometry')
        parts.append(f'goal {goal.pose.position.x:6.2f} {goal.pose.position.y:6.2f}' if goal else 'goal    -')
        if cmd:
            parts.append(f'cmd {cmd.position.x:6.2f} {cmd.position.y:6.2f} h {cmd.position.z:4.2f} '
                         f'nose {math.degrees(cmd.yaw):4.0f}')
        else:
            parts.append('cmd: none')
        print(' | '.join(parts), flush=True)

    node.create_timer(1.0, show)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
