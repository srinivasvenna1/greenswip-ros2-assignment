#!/usr/bin/env python3
"""Live-plot /cmd_vel and /manual_override while the vision node is running.

Usage (vision node already running in another terminal):

    source /opt/ros/jazzy/setup.bash
    python3 scripts/live_plot_cmd_vel.py --duration 20 \
        --out evidence/B_live_cmd_vel.png

Close the plot window, or pass --duration to stop automatically. The CSV is
always written next to the PNG so it can be replotted offline.
"""
import argparse
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from std_msgs.msg import Bool


class CmdVelRecorder(Node):
    def __init__(self):
        super().__init__('cmd_vel_recorder')
        self.t0 = time.monotonic()
        self.ts = []
        self.lin = []
        self.ang = []
        self.override = []
        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 10)
        self.create_subscription(Bool, '/manual_override', self._ov_cb, 10)

    def _now(self):
        return time.monotonic() - self.t0

    def _cmd_cb(self, msg):
        self.ts.append(self._now())
        self.lin.append(msg.linear.x)
        self.ang.append(msg.angular.z)

    def _ov_cb(self, msg):
        self.override.append((self._now(), bool(msg.data)))

    def save_csv(self, path):
        with open(path, 'w') as f:
            f.write('# time_s linear_x angular_z\n')
            for t, lin, ang in zip(self.ts, self.lin, self.ang):
                f.write('%.4f %.6f %.6f\n' % (t, lin, ang))


def draw(rec, fig, ax1, ax2):
    # Snapshot the lists so the ROS spin thread cannot mutate them mid-draw.
    ts, lin, ang = list(rec.ts), list(rec.lin), list(rec.ang)
    override = list(rec.override)
    ax1.clear()
    ax2.clear()
    if ts:
        ax1.plot(ts, lin, color='tab:blue', lw=1.2, label='linear.x')
        ax2.plot(ts, ang, color='tab:orange', lw=1.2, label='angular.z')
    ax1.axhline(0.5, color='gray', ls='--', lw=0.8)
    ax1.axhline(0.0, color='black', lw=0.6)
    ax2.axhline(0.416667, color='gray', ls='--', lw=0.8)
    ax2.axhline(-0.416667, color='gray', ls='--', lw=0.8)
    ax2.axhline(0.0, color='black', lw=0.6)
    for t, on in override:
        color = 'tab:red' if on else 'tab:green'
        ax1.axvline(t, color=color, ls='--', lw=1.0)
        ax2.axvline(t, color=color, ls='--', lw=1.0)
    ax1.set_ylabel('linear.x [m/s]')
    ax1.set_ylim(-0.05, 0.55)
    ax2.set_ylabel('angular.z [rad/s]')
    ax2.set_ylim(-0.5, 0.5)
    ax2.set_xlabel('time [s]')
    ax1.grid(True, alpha=0.3)
    ax2.grid(True, alpha=0.3)
    ax1.set_title('Module B - live /cmd_vel (red=override ON, green=OFF)')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--out', default='evidence/B_live_cmd_vel.png')
    parser.add_argument('--duration', type=float, default=0.0,
                        help='seconds to record (0 = until window closed)')
    parser.add_argument('--interval', type=int, default=200,
                        help='plot refresh interval in ms')
    parser.add_argument('--no-show', action='store_true',
                        help='record headless, then save one PNG')
    args = parser.parse_args()

    rclpy.init()
    rec = CmdVelRecorder()
    spin_thread = threading.Thread(target=rclpy.spin, args=(rec,), daemon=True)
    spin_thread.start()

    import matplotlib
    if args.no_show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    if args.no_show:
        time.sleep(args.duration or 5.0)
        fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
        draw(rec, fig, ax1, ax2)
        fig.savefig(args.out, dpi=130)
        plt.close(fig)
    else:
        from matplotlib.animation import FuncAnimation

        fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
        start = time.monotonic()

        def update(_frame):
            draw(rec, fig, ax1, ax2)
            if args.duration and time.monotonic() - start >= args.duration:
                ani.event_source.stop()
                plt.close(fig)
            return []

        ani = FuncAnimation(fig, update, interval=args.interval)
        plt.show()
        fig.savefig(args.out, dpi=130)
        plt.close(fig)

    rec.save_csv(args.out.rsplit('.', 1)[0] + '.txt')
    if rclpy.ok():
        rclpy.shutdown()
    spin_thread.join(timeout=2.0)
    rec.destroy_node()
    print('saved %s and CSV' % args.out)


if __name__ == '__main__':
    main()
