#!/usr/bin/env python3
# ---------------------------------------------------------------------------
# CHANGED FROM ORIGINAL (original/mock_nav2_server.py):
#   1. Removed `import time`; added `import rclpy.task`.
#   2. Added the `_sleep()` helper (see below).
#   3. In execute_callback, replaced blocking `time.sleep(0.1)` with
#      `await self._sleep(0.1)`.
#   4. main() now handles Ctrl-C cleanly instead of printing a traceback.
# ---------------------------------------------------------------------------
import ast
import yaml
import rclpy
import rclpy.task
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from nav2_msgs.action import FollowWaypoints
from geometry_msgs.msg import PolygonStamped, Point32, PoseStamped
from visualization_msgs.msg import Marker, MarkerArray


class MockNav2Server(Node):
    def __init__(self):
        super().__init__('mock_nav2_server')
        self.declare_parameter('params_file', 'nav2_params_snippet.yaml')
        params_path = self.get_parameter('params_file').value

        with open(params_path, 'r') as f:
            self.cfg = yaml.safe_load(f)

        self.planner = self.cfg['planner_server']['ros__parameters']['GridBased'].get('plugin', 'UNKNOWN')
        self.controller = self.cfg['controller_server']['ros__parameters']['FollowPath'].get('plugin', 'UNKNOWN')
        self.footprint_raw = self.cfg['local_costmap']['local_costmap']['ros__parameters'].get('footprint', None)

        self.get_logger().info(f'Active Planner: {self.planner}')
        self.get_logger().info(f'Active Controller: {self.controller}')
        self.get_logger().info(f'Active Footprint: {self.footprint_raw}')

        self.fp_pub = self.create_publisher(PolygonStamped, '/local_costmap/published_footprint', 10)
        self.marker_pub = self.create_publisher(MarkerArray, '/nav2_visual_markers', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/simulated_nav_pose', 10)

        self._action_server = ActionServer(
            self,
            FollowWaypoints,
            'follow_waypoints',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
        )
        self.timer = self.create_timer(0.2, self.publish_footprint)
        self.rx, self.ry = 0.0, 0.0

    def publish_footprint(self):
        poly = PolygonStamped()
        poly.header.frame_id = 'map'
        poly.header.stamp = self.get_clock().now().to_msg()
        if self.footprint_raw:
            pts = ast.literal_eval(str(self.footprint_raw))
            for x, y in pts:
                p = Point32()
                p.x = float(x) + self.rx
                p.y = float(y) + self.ry
                poly.polygon.points.append(p)
        self.fp_pub.publish(poly)

    # CHANGED FROM ORIGINAL: new helper. The original used time.sleep() inside
    # this async callback, which blocked the executor and delayed cancel
    # requests. asyncio.sleep() does not work with rclpy's executor, so await
    # a Future completed by a one-shot timer instead.
    def _sleep(self, seconds):
        future = rclpy.task.Future()
        holder = {}

        def complete():
            holder['timer'].cancel()
            if not future.done():
                future.set_result(None)

        holder['timer'] = self.create_timer(seconds, complete)
        return future

    def goal_callback(self, goal_request):
        self.get_logger().info(f'Accepted {len(goal_request.poses)} waypoints.')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().warn('GOAL CANCELED — RECOVERY TRIGGERED!')
        return CancelResponse.ACCEPT

    async def execute_callback(self, goal_handle):
        poses = goal_handle.request.poses
        markers = MarkerArray()
        for i, ps in enumerate(poses):
            m = Marker()
            m.header.frame_id = 'map'
            m.id = i
            m.type = Marker.SPHERE
            m.scale.x = m.scale.y = m.scale.z = 0.25
            m.color.a = 1.0
            m.color.g = 1.0
            m.pose = ps.pose
            markers.markers.append(m)
        self.marker_pub.publish(markers)

        for idx, target in enumerate(poses):
            tx, ty = target.pose.position.x, target.pose.position.y
            for _ in range(25):
                if goal_handle.is_cancel_requested:
                    goal_handle.canceled()
                    return FollowWaypoints.Result()
                self.rx += (tx - self.rx) * 0.15
                self.ry += (ty - self.ry) * 0.15
                pose_msg = PoseStamped()
                pose_msg.header.frame_id = 'map'
                pose_msg.header.stamp = self.get_clock().now().to_msg()
                pose_msg.pose.position.x = self.rx
                pose_msg.pose.position.y = self.ry
                self.pose_pub.publish(pose_msg)
                # CHANGED FROM ORIGINAL: was time.sleep(0.1); now yields to
                # the executor so /pause_nav cancel is processed promptly.
                await self._sleep(0.1)
            self.get_logger().info(f'Reached waypoint {idx + 1}')

        goal_handle.succeed()
        return FollowWaypoints.Result()


def main():
    rclpy.init()
    node = MockNav2Server()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        # SIGINT can be delivered again while tearing down; do not let that
        # turn a clean Ctrl-C into a traceback.
        try:
            node.destroy_node()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass


if __name__ == '__main__':
    main()