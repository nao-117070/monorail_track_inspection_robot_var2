import csv
from datetime import datetime
import os
import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Int16, Int16MultiArray


class DriveLoggerNode(Node):
    def __init__(self):
        super().__init__('drive_logger_node')

        self.declare_parameter('log_dir', os.path.expanduser('~/drive_logs'))
        self.log_dir = self.get_parameter('log_dir').value
        os.makedirs(self.log_dir, exist_ok=True)

        self.latest_sensor = None
        self.current_cmd = 0

        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.filepath = os.path.join(self.log_dir, f'run_{timestamp}.csv')
        self.csv_file = open(self.filepath, mode='w', newline='', encoding='utf-8')
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            'time_ms',
            'pot0', 'pot1', 'pot2', 'pot3',
            'rpm0', 'rpm1', 'rpm2', 'rpm3',
            'target_rpm0', 'target_rpm1', 'target_rpm2', 'target_rpm3',
            'cmd_rpm',
        ])

        self.start_time = time.monotonic()

        self.create_subscription(Int16MultiArray, '/sensor_data', self.sensor_callback, 10)
        self.create_subscription(Int16, '/cmd_rpm', self.cmd_callback, 10)

        self.create_timer(0.01, self.timer_callback)
        self.get_logger().info(f'Recording started: {self.filepath}')
        self.get_logger().info('Press Ctrl+C to stop and save the file.')

    def sensor_callback(self, msg: Int16MultiArray):
        if len(msg.data) >= 12:
            self.latest_sensor = list(msg.data[:12])

    def cmd_callback(self, msg: Int16):
        self.current_cmd = msg.data

    def timer_callback(self):
        if self.latest_sensor is None or self.csv_file is None:
            return

        elapsed_ms = int(round((time.monotonic() - self.start_time) * 1000))
        row = [
            elapsed_ms,
            self.latest_sensor[0], self.latest_sensor[1],
            self.latest_sensor[2], self.latest_sensor[3],
            self.latest_sensor[4], self.latest_sensor[5],
            self.latest_sensor[6], self.latest_sensor[7],
            self.latest_sensor[8], self.latest_sensor[9],
            self.latest_sensor[10], self.latest_sensor[11],
            self.current_cmd,
        ]
        self.csv_writer.writerow(row)

    def destroy_node(self):
        if self.csv_file is not None:
            self.csv_file.flush()
            self.csv_file.close()
            self.csv_file = None
            self.get_logger().info(f'Recording saved: {self.filepath}')
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = DriveLoggerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()