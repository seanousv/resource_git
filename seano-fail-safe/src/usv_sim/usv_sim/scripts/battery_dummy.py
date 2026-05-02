#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState


class BatteryDummy(Node):

    def __init__(self):
        super().__init__('battery_dummy')

        self.publisher = self.create_publisher(
            BatteryState,
            '/battery/state',
            10
        )

        self.percentage = 100.0  # 100%

        self.timer = self.create_timer(1.0, self.timer_callback)

        self.get_logger().info('Battery Dummy Node Started')

    def timer_callback(self):
        msg = BatteryState()
        msg.percentage = self.percentage
        msg.voltage = 0.24 * self.percentage
        msg.power_supply_status = BatteryState.POWER_SUPPLY_STATUS_DISCHARGING

        self.publisher.publish(msg)

        self.percentage -= 1.0
        if self.percentage < 0.0:
            self.percentage = 0.0


def main():
    rclpy.init()
    node = BatteryDummy()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
