#!/usr/bin/env python3
# ---------------------------------------------------------------------------
# CHANGED FROM ORIGINAL (original/nav2_commander_task.py):
#   The original only did rclpy.init(), a TODO comment, and rclpy.shutdown().
#   This file adds: math/time/pose/Bool imports, the WAYPOINTS list,
#   make_pose(), the WaypointCommander class (with /pause_nav subscriber),
#   and the full send / wait / cancel / report mission loop.
# ---------------------------------------------------------------------------
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from std_msgs.msg import Bool


# CHANGED FROM ORIGINAL: new mission definition (x, y, yaw).
WAYPOINTS = [
    (1.0, 0.0, 0.0),
    (2.0, 1.0, math.pi / 2.0),
    (3.0, 0.0, 0.0),
]


# CHANGED FROM ORIGINAL: new helper to build a map-frame PoseStamped, using a
# quaternion from yaw.
def make_pose(navigator, x, y, yaw):
    pose = PoseStamped()
    pose.header.frame_id = 'map'
    pose.header.stamp = navigator.get_clock().now().to_msg()
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.orientation.z = math.sin(yaw / 2.0)
    pose.pose.orientation.w = math.cos(yaw / 2.0)
    return pose


# CHANGED FROM ORIGINAL: new class. Subscribes to /pause_nav; the callback only
# sets a flag so the main thread (not the executor callback) calls cancelTask().
class WaypointCommander(BasicNavigator):
    def __init__(self):
        super().__init__(node_name='waypoint_commander')
        self.pause_requested = False
        self.cancel_sent = False
        self.create_subscription(Bool, '/pause_nav', self.pause_callback, 10)

    def pause_callback(self, msg):
        if msg.data and not self.pause_requested:
            self.pause_requested = True
            self.get_logger().warn(
                '/pause_nav received: requesting cancellation of the waypoint task.')


# CHANGED FROM ORIGINAL: full implementation replaces the stub body.
def main():
    rclpy.init()
    navigator = WaypointCommander()
    try:
        waypoints = [make_pose(navigator, x, y, yaw) for x, y, yaw in WAYPOINTS]

        navigator.get_logger().info(
            'Sending %d waypoints: %s' % (len(waypoints), WAYPOINTS))
        if not navigator.followWaypoints(waypoints):
            navigator.get_logger().error('The waypoint goal was rejected.')
            return

        # CHANGED FROM ORIGINAL: main loop. cancelTask() runs here on the main
        # thread, which avoids nesting executor spins inside a callback.
        while not navigator.isTaskComplete():
            if navigator.pause_requested and not navigator.cancel_sent:
                navigator.cancel_sent = True
                navigator.cancelTask()
            time.sleep(0.05)

        result = navigator.getResult()
        if result == TaskResult.SUCCEEDED:
            navigator.get_logger().info(
                'Mission succeeded: all %d waypoints reached.' % len(waypoints))
        elif result == TaskResult.CANCELED:
            navigator.get_logger().warn('Mission canceled by /pause_nav.')
        else:
            navigator.get_logger().error(
                'Mission failed with result: %s' % result)
    except KeyboardInterrupt:
        if not navigator.isTaskComplete():
            navigator.cancelTask()
        navigator.get_logger().warn('Interrupted by user; mission canceled.')
    finally:
        navigator.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
