#!/usr/bin/env python3
"""Per-message average joint velocity of the left and right arm from /joint_states.

Every message is printed and written to a CSV with its header timestamp in nanoseconds.
"""

import csv
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import JointState

LEFT_PREFIX = 'left_'
RIGHT_PREFIX = 'right_'
USE_ABS = True        # average |velocity| so joints moving in opposite directions don't cancel out
PRINT_EVERY_N = 1     # print every Nth message to the terminal (CSV always gets every message)
QUEUE_DEPTH = 1000    # large queue so bursts aren't dropped


class ArmVelocityAverage(Node):
    def __init__(self):
        super().__init__('arm_velocity_average')

        qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=QUEUE_DEPTH,
        )
        self.joint_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_callback, qos)

        filename = time.strftime('arm_velocity_%Y%m%d_%H%M%S.csv')
        self.csv_file = open(filename, 'w', newline='')
        self.writer = csv.writer(self.csv_file)
        self.writer.writerow(['stamp_ns', 'left_avg_rad_s', 'right_avg_rad_s'])
        self.msg_count = 0
        self.get_logger().info(f'Logging every message to {filename}')

    def joint_callback(self, msg: JointState):
        if len(msg.velocity) != len(msg.name):
            self.get_logger().warning(
                'JointState is missing velocities', throttle_duration_sec=2.0)
            return

        left_sum = right_sum = 0.0
        left_n = right_n = 0
        for name, vel in zip(msg.name, msg.velocity):
            v = abs(vel) if USE_ABS else vel
            if name.startswith(LEFT_PREFIX):
                left_sum += v
                left_n += 1
            elif name.startswith(RIGHT_PREFIX):
                right_sum += v
                right_n += 1

        left = left_sum / left_n if left_n else float('nan')
        right = right_sum / right_n if right_n else float('nan')

        stamp_ns = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp_ns == 0:  # publisher didn't stamp the message; fall back to receive time
            stamp_ns = self.get_clock().now().nanoseconds

        self.writer.writerow([stamp_ns, repr(left), repr(right)])

        self.msg_count += 1
        if self.msg_count % PRINT_EVERY_N == 0:
            print(f'{stamp_ns}  left: {left:.9e}  right: {right:.9e}', flush=True)

    def close(self):
        self.csv_file.close()


def main(args=None):
    rclpy.init(args=args)
    node = ArmVelocityAverage()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()