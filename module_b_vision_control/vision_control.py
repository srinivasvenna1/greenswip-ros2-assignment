#!/usr/bin/env python3
# ---------------------------------------------------------------------------
# CHANGED FROM ORIGINAL (original/Vision_control_starter.py):
#   The starter only computed a centroid offset and published an empty Twist.
#   This file implements the full controller. Added:
#     - Imports for path resolution, threading, callback groups, executor.
#     - clamp() helper.
#     - 10 tunable parameters beyond video_path/max_linear_vel/max_angular_vel.
#     - Angular limit derived from the vehicle's 1.2 m min turning radius.
#     - Video path fallback relative to this file.
#     - Override/watchdog state, lock, callback groups, subscribers, timers.
#     - publish_twist/publish_zero, manual_override_cb, watchdog_cb.
#     - Real steering, deadband, smoothing, turn slowdown and clamps in
#       process_frame().
#     - MultiThreadedExecutor with clean shutdown.
#   Unchanged from the starter: HSV green mask [35,60,60]-[85,255,255] and the
#   centroid offset idea, plus the two original velocity parameters.
# ---------------------------------------------------------------------------
import os
import threading

import cv2
import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool


def clamp(value, low, high):
    return max(low, min(high, value))


class VisionControlNode(Node):
    def __init__(self):
        super().__init__('vision_control_node')
        self.declare_parameter('video_path', 'sample_path.mp4')
        self.declare_parameter('max_linear_vel', 0.5)
        self.declare_parameter('max_angular_vel', 0.8)
        # CHANGED FROM ORIGINAL: new parameters added (starter had only the
        # three above). They expose all tuning values instead of hard-coding.
        self.declare_parameter('min_turn_radius', 1.2)
        self.declare_parameter('center_deadband', 0.05)
        self.declare_parameter('steering_gain', 1.5)
        self.declare_parameter('smoothing_alpha', 0.3)
        self.declare_parameter('turn_slowdown_gain', 0.7)
        self.declare_parameter('min_speed_ratio', 0.3)
        self.declare_parameter('target_min_area', 500.0)
        self.declare_parameter('watchdog_timeout', 0.3)
        self.declare_parameter('publish_rate', 30.0)
        self.declare_parameter('watchdog_rate', 20.0)

        self.max_linear_vel = float(self.get_parameter('max_linear_vel').value)
        self.max_angular_vel = float(self.get_parameter('max_angular_vel').value)
        self.min_turn_radius = float(self.get_parameter('min_turn_radius').value)
        self.center_deadband = float(self.get_parameter('center_deadband').value)
        self.steering_gain = float(self.get_parameter('steering_gain').value)
        self.smoothing_alpha = float(self.get_parameter('smoothing_alpha').value)
        self.turn_slowdown_gain = float(self.get_parameter('turn_slowdown_gain').value)
        self.min_speed_ratio = float(self.get_parameter('min_speed_ratio').value)
        self.target_min_area = float(self.get_parameter('target_min_area').value)
        self.watchdog_timeout = float(self.get_parameter('watchdog_timeout').value)
        publish_rate = float(self.get_parameter('publish_rate').value)
        watchdog_rate = float(self.get_parameter('watchdog_rate').value)

        # CHANGED FROM ORIGINAL: cap yaw rate so that at full speed the
        # requested arc (v / w) is no tighter than the 1.2 m minimum turning
        # radius. At lower speeds the base Ackermann controller clips steering
        # to the same radius.
        self.max_angular_effective = min(
            self.max_angular_vel,
            self.max_linear_vel / self.min_turn_radius,
        )

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        video_path = self.get_parameter('video_path').value
        # CHANGED FROM ORIGINAL: the starter opened the raw value directly.
        # Resolve a relative path against the cwd and this script's directory,
        # so the node works when launched from either location.
        if not os.path.isabs(video_path):
            script_dir = os.path.dirname(os.path.abspath(__file__))
            for candidate in (os.path.abspath(video_path),
                              os.path.join(script_dir, video_path)):
                if os.path.exists(candidate):
                    video_path = candidate
                    break
        self.cap = cv2.VideoCapture(video_path)
        # CHANGED FROM ORIGINAL: fail loudly instead of silently looping on a
        # missing video.
        if not self.cap.isOpened():
            raise RuntimeError('Could not open video: %s' % video_path)

        # CHANGED FROM ORIGINAL: shared state, lock, and callback groups for
        # safe concurrent frame/override/watchdog callbacks.
        self.lock = threading.Lock()
        self.manual_override = False
        self.video_ended = False
        # Start the watchdog clock now, so if no frame ever arrives the node
        # still publishes a zero command after watchdog_timeout.
        self.last_frame_time_ns = self.get_clock().now().nanoseconds
        self.last_watchdog_warn_ns = 0
        self.smoothed_linear = 0.0
        self.smoothed_angular = 0.0
        self.frame_count = 0

        # CHANGED FROM ORIGINAL: separate groups let the override and watchdog
        # callbacks run even while a frame callback is executing.
        self.frame_group = MutuallyExclusiveCallbackGroup()
        self.override_group = MutuallyExclusiveCallbackGroup()
        self.watchdog_group = MutuallyExclusiveCallbackGroup()

        # CHANGED FROM ORIGINAL: /manual_override subscriber was absent.
        self.create_subscription(
            Bool, '/manual_override', self.manual_override_cb, 10,
            callback_group=self.override_group)
        # CHANGED FROM ORIGINAL: timer rate is now a parameter (was hard-coded
        # 30 Hz), and a second watchdog timer was added.
        self.frame_timer = self.create_timer(
            1.0 / publish_rate, self.process_frame,
            callback_group=self.frame_group)
        self.watchdog_timer = self.create_timer(
            1.0 / watchdog_rate, self.watchdog_cb,
            callback_group=self.watchdog_group)

        self.get_logger().info(
            'vision_control ready: video=%s max_lin=%.3f max_ang=%.3f '
            'effective_max_ang=%.3f deadband=%.3f alpha=%.2f watchdog=%.2fs'
            % (video_path, self.max_linear_vel, self.max_angular_vel,
               self.max_angular_effective, self.center_deadband,
               self.smoothing_alpha, self.watchdog_timeout))

    # CHANGED FROM ORIGINAL: all three helpers below are new.
    def publish_twist(self, linear, angular):
        cmd = Twist()
        cmd.linear.x = float(linear)
        cmd.angular.z = float(angular)
        self.cmd_pub.publish(cmd)
        return cmd

    def publish_zero(self):
        self.smoothed_linear = 0.0
        self.smoothed_angular = 0.0
        return self.publish_twist(0.0, 0.0)

    def manual_override_cb(self, msg):
        with self.lock:
            self.manual_override = bool(msg.data)
            if self.manual_override:
                # CHANGED FROM ORIGINAL: stop instantly on override.
                self.publish_zero()
                self.get_logger().warn('Manual override ON: publishing zero Twist.')
            else:
                # CHANGED FROM ORIGINAL: reset the stale timestamp so the
                # watchdog does not fire a false warning after resume.
                self.last_frame_time_ns = self.get_clock().now().nanoseconds
                self.get_logger().info('Manual override OFF: autonomy resumed.')

    # CHANGED FROM ORIGINAL: original process_frame only read the frame and
    # published an empty Twist. Everything below except the mask/centroid
    # basics was added or rewritten.
    def process_frame(self):
        # CHANGED FROM ORIGINAL: honour override / finished-video early exit.
        with self.lock:
            if self.manual_override or self.video_ended:
                self.publish_zero()
                return

        ret, frame = self.cap.read()
        if not ret:
            # CHANGED FROM ORIGINAL: on end of video publish zero and stop
            # the frame timer instead of doing nothing.
            with self.lock:
                self.video_ended = True
                self.publish_zero()
            self.get_logger().info(
                'Video ended: publishing zero Twist and stopping frame timer.')
            self.frame_timer.cancel()
            return

        # CHANGED FROM ORIGINAL: record the frame time for the watchdog.
        now_ns = self.get_clock().now().nanoseconds
        with self.lock:
            self.last_frame_time_ns = now_ns
            self.frame_count += 1
            if self.manual_override or self.video_ended:
                self.publish_zero()
                return

        h, w = frame.shape[:2]
        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        # Unchanged from original: green mask thresholds.
        mask = cv2.inRange(hsv, np.array([35, 60, 60]), np.array([85, 255, 255]))
        moments = cv2.moments(mask)

        # CHANGED FROM ORIGINAL: threshold is now a parameter; no target means
        # publish zero instead of an empty command.
        if moments['m00'] < self.target_min_area:
            with self.lock:
                self.publish_zero()
            return

        # CHANGED FROM ORIGINAL: normalized error was discarded in the starter
        # (`_ = cx - (w // 2)`). Normalizing keeps gains independent of width.
        cx = moments['m10'] / moments['m00']
        error = (cx - (w / 2.0)) / (w / 2.0)
        error = clamp(error, -1.0, 1.0)

        with self.lock:
            if self.manual_override or self.video_ended:
                self.publish_zero()
                return

            # CHANGED FROM ORIGINAL: following control logic is all new.
            if abs(error) < self.center_deadband:
                # Deadband: force exact zero yaw when centred.
                self.smoothed_angular = 0.0
                target_linear = self.max_linear_vel
                self.smoothed_linear = (
                    self.smoothing_alpha * target_linear
                    + (1.0 - self.smoothing_alpha) * self.smoothed_linear
                )
                angular = 0.0
            else:
                # Steering: negative sign makes a right target (error > 0)
                # produce negative yaw rate.
                target_angular = clamp(
                    -self.steering_gain * error,
                    -self.max_angular_effective,
                    self.max_angular_effective,
                )
                self.smoothed_angular = (
                    self.smoothing_alpha * target_angular
                    + (1.0 - self.smoothing_alpha) * self.smoothed_angular
                )
                # Slow down while turning, with a minimum speed ratio.
                speed_scale = 1.0 - self.turn_slowdown_gain * min(abs(error), 1.0)
                speed_scale = max(speed_scale, self.min_speed_ratio)
                target_linear = self.max_linear_vel * speed_scale
                self.smoothed_linear = (
                    self.smoothing_alpha * target_linear
                    + (1.0 - self.smoothing_alpha) * self.smoothed_linear
                )
                angular = clamp(
                    self.smoothed_angular,
                    -self.max_angular_effective,
                    self.max_angular_effective,
                )

            # CHANGED FROM ORIGINAL: enforce hard limits on the published
            # command (starter published an unconstrained empty Twist).
            linear = clamp(self.smoothed_linear, 0.0, self.max_linear_vel)
            angular = clamp(
                angular, -self.max_angular_effective, self.max_angular_effective)
            if abs(error) < self.center_deadband:
                angular = 0.0
            self.publish_twist(linear, angular)

    # CHANGED FROM ORIGINAL: watchdog_cb is entirely new. It publishes zero if
    # no frame was processed within watchdog_timeout (requirement is 0.5 s).
    def watchdog_cb(self):
        now_ns = self.get_clock().now().nanoseconds
        with self.lock:
            if self.manual_override or self.video_ended:
                self.publish_zero()
                return
            if self.last_frame_time_ns is None:
                return
            age = (now_ns - self.last_frame_time_ns) / 1e9
            if age > self.watchdog_timeout:
                self.publish_zero()
                if now_ns - self.last_watchdog_warn_ns > 1_000_000_000:
                    self.last_watchdog_warn_ns = now_ns
                    self.get_logger().warn(
                        'Watchdog: no frame for %.2fs; publishing zero Twist.'
                        % age)


def main():
    rclpy.init()
    node = VisionControlNode()
    # CHANGED FROM ORIGINAL: starter used rclpy.spin() on a single thread.
    # A MultiThreadedExecutor lets frames, override, and watchdog run
    # concurrently. The shutdown block also tolerates the SIGINT race.
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
