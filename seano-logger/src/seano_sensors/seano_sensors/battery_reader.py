import rclpy
from rclpy.node import Node
from sensor_msgs.msg import BatteryState


class BatteryMonitor(Node):
    def __init__(self):
        super().__init__('battery_reader')

        self.subscription = self.create_subscription(
            BatteryState,
            '/mavros/battery',
            self.battery_callback,
            10
        )

        self.get_logger().info("Battery monitor started | subscribe=/mavros/battery")

    def battery_callback(self, msg: BatteryState):
        percentage = msg.percentage * 100.0 if msg.percentage == msg.percentage else -1.0
        self.get_logger().info(
            f"Battery | V={msg.voltage:.2f} | I={msg.current:.2f} | SOC={percentage:.1f}%"
        )


def main(args=None):
    rclpy.init(args=args)
    node = BatteryMonitor()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()