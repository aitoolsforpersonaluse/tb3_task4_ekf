#!/usr/bin/env python3
import csv
import math
import os
import signal
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


class EkfComparator(Node):
    def __init__(self):
        super().__init__('ekf_comparator')
        self.declare_parameter('raw_odom_topic', '/odom')
        self.declare_parameter('fused_odom_topic', '/odometry/filtered')
        self.declare_parameter('output_prefix', 'runs/task4_ekf_compare')

        self.raw_topic = self.get_parameter('raw_odom_topic').get_parameter_value().string_value
        self.fused_topic = self.get_parameter('fused_odom_topic').get_parameter_value().string_value
        self.output_prefix = self.get_parameter('output_prefix').get_parameter_value().string_value

        self.raw_rows = []
        self.fused_rows = []
        self.saved = False

        self.create_subscription(Odometry, self.raw_topic, self.cb_raw, 50)
        self.create_subscription(Odometry, self.fused_topic, self.cb_fused, 50)
        self.get_logger().info(
            f'Comparing raw ({self.raw_topic}) vs fused ({self.fused_topic}). '
            'Press Ctrl+C to save CSV & plot.'
        )

    def _extract(self, msg: Odometry):
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        yaw = yaw_from_quat(msg.pose.pose.orientation)
        return t, p.x, p.y, yaw

    def cb_raw(self, msg: Odometry):
        self.raw_rows.append(self._extract(msg))

    def cb_fused(self, msg: Odometry):
        self.fused_rows.append(self._extract(msg))

    def save_and_plot(self):
        if self.saved:
            return
        self.saved = True

        if len(self.raw_rows) < 2 or len(self.fused_rows) < 2:
            if rclpy.ok():
                self.get_logger().warn(
                    f'Not enough samples yet (raw={len(self.raw_rows)}, fused={len(self.fused_rows)}).'
                )
            return

        raw = np.array(self.raw_rows)
        fused = np.array(self.fused_rows)

        t0 = min(raw[0, 0], fused[0, 0])
        rt, rx, ry, ryaw = raw[:, 0] - t0, raw[:, 1], raw[:, 2], raw[:, 3]
        ft, fx, fy, fyaw = fused[:, 0] - t0, fused[:, 1], fused[:, 2], fused[:, 3]

        csv_path = f'{self.output_prefix}.csv'
        png_path = f'{self.output_prefix}.png'
        os.makedirs(os.path.dirname(os.path.abspath(csv_path)), exist_ok=True)

        n = min(len(raw), len(fused))
        with open(csv_path, 'w', newline='') as f:
            writer = csv.writer(f)
            writer.writerow([
                'raw_t', 'raw_x', 'raw_y', 'raw_yaw',
                'fused_t', 'fused_x', 'fused_y', 'fused_yaw',
                'pos_diff_m', 'yaw_diff_deg'
            ])
            for i in range(n):
                pos_diff = math.hypot(rx[i] - fx[i], ry[i] - fy[i])
                yaw_diff_deg = math.degrees(abs(wrap_angle(ryaw[i] - fyaw[i])))
                writer.writerow([
                    rt[i], rx[i], ry[i], ryaw[i],
                    ft[i], fx[i], fy[i], fyaw[i],
                    pos_diff, yaw_diff_deg
                ])

        # Interpolate fused onto raw timestamps for difference metrics
        fx_i = np.interp(rt, ft, fx)
        fy_i = np.interp(rt, ft, fy)
        fyaw_i = np.unwrap(np.interp(rt, ft, np.unwrap(fyaw)))

        pos_err = np.hypot(rx - fx_i, ry - fy_i)
        yaw_err_deg = np.degrees(np.abs(wrap_angle(ryaw - fyaw_i)))

        raw_len = float(np.sum(np.hypot(np.diff(rx), np.diff(ry))))
        fused_len = float(np.sum(np.hypot(np.diff(fx), np.diff(fy))))
        raw_loop = float(math.hypot(rx[-1] - rx[0], ry[-1] - ry[0]))
        fused_loop = float(math.hypot(fx[-1] - fx[0], fy[-1] - fy[0]))

        fig, axes = plt.subplots(1, 2, figsize=(11.5, 4.8))

        axes[0].plot(rx, ry, label='Raw /odom', linewidth=1.8)
        axes[0].plot(fx, fy, '--', label='Fused /odometry/filtered', linewidth=1.8)
        axes[0].scatter([rx[0]], [ry[0]], c='green', s=45, zorder=5, label='Start')
        axes[0].set_xlabel('X (m)')
        axes[0].set_ylabel('Y (m)')
        axes[0].set_title('Raw vs. Fused XY Trajectory')
        axes[0].axis('equal')
        axes[0].grid(True, linestyle='--', alpha=0.6)
        axes[0].legend()

        axes[1].plot(rt, pos_err, label='Position diff (m)', linewidth=1.6)
        axes[1].set_xlabel('Time (s)')
        axes[1].set_ylabel('||Raw - Fused|| (m)')
        axes[1].set_title('Position Divergence Over Time')
        axes[1].grid(True, linestyle='--', alpha=0.6)
        axes[1].legend()

        plt.tight_layout()
        plt.savefig(png_path, dpi=150)
        plt.close(fig)

        print('\n--- Task 4: Raw vs. Fused EKF Summary ---')
        print(f'Raw samples:        {len(raw)} | Path length: {raw_len:.2f} m | Loop err: {raw_loop:.3f} m')
        print(f'Fused samples:      {len(fused)} | Path length: {fused_len:.2f} m | Loop err: {fused_loop:.3f} m')
        print(f'Mean pos diff:      {float(np.mean(pos_err)):.3f} m (max: {float(np.max(pos_err)):.3f} m)')
        print(f'Mean yaw diff:      {float(np.mean(yaw_err_deg)):.2f} deg (final: {float(yaw_err_deg[-1]):.2f} deg)')
        print(f'Saved CSV:          {csv_path}')
        print(f'Saved Plot:         {png_path}')


def main(args=None):
    rclpy.init(args=args)
    node = EkfComparator()

    def handle_sigint(signum, frame):
        node.save_and_plot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, handle_sigint)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        handle_sigint(None, None)


if __name__ == '__main__':
    main()
