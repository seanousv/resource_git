#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion
import math
import time


class WaypointFailSafe(Node):

    def __init__(self):
        super().__init__('waypoint_fuzzy_failsafe')

        # ================= ROS =================
        self.cmd_pub = self.create_publisher(Twist, '/perahu/cmd_vel', 10)
        self.create_subscription(Odometry, '/perahu/odom', self.odom_callback, 10)

        # ================= WAYPOINT =================
        self.waypoints = [
            (10.0, 0.0),
            (0.0, 10.0),
            (-10.0, 0.0),
            (0.0, -10.0)
        ]
        self.current_wp = 0
        self.mission_done = False

        # ================= STATE =================
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0

        # ================= HOME =================
        self.home = None
        self.home_set = False

        # ================= BATTERY (DUMMY) =================
        self.battery = 100.0
        self.battery_drop = 0.5   # % per detik

        # ================= COMMUNICATION =================
        self.last_odom_time = time.time()

        # ================= MODE =================
        self.mode = "MISSION"
        self.failsafe_latched = False
        self.final_stop = False

        # ================= TIMER =================
        self.create_timer(0.1, self.control_loop)
        self.create_timer(1.0, self.monitor_status)
        self.create_timer(1.0, self.battery_update)

        self.get_logger().info("FUZZY WAYPOINT FAIL-SAFE NODE STARTED")

    # =====================================================
    # TRAPEZOID MEMBERSHIP FUNCTION
    def trapmf(self, x, a, b, c, d):
        if x <= a or x >= d:
            return 0.0
        elif a < x < b:
            return (x - a) / (b - a)
        elif b <= x <= c:
            return 1.0
        elif c < x < d:
            return (d - x) / (d - c)
        return 0.0

    # =====================================================
    # FUZZY DECISION (MAMDANI)
    def fuzzy_decision(self):
        comm_delay = time.time() - self.last_odom_time

        # ===== FUZZIFICATION =====
        bat_critical = self.trapmf(self.battery, 0, 2, 4, 8)
        bat_low      = self.trapmf(self.battery, 6, 12, 20, 30)
        bat_medium   = self.trapmf(self.battery, 28, 38, 50, 60)
        bat_high     = self.trapmf(self.battery, 55, 70, 85, 101)

        comm_ok  = self.trapmf(comm_delay, 0, 0.5, 1.5, 2.5)
        comm_bad = self.trapmf(comm_delay, 2.0, 3.0, 5.0, 6.0)

        # ===== INFERENCE =====
        rule_stop    = bat_critical
        rule_rth     = bat_low
        rule_loiter  = min(bat_high, comm_bad)
        rule_mission = max(bat_high, bat_medium) * comm_ok

        rules = {
            "STOP": rule_stop,
            "RTH": rule_rth,
            "LOITER": rule_loiter,
            "MISSION": rule_mission
        }

        return max(rules, key=rules.get)

    # =====================================================
    # BATTERY WARNING
    def battery_warning(self):
        return self.trapmf(self.battery, 28, 38, 50, 60) > 0.5

    def battery_low(self):
        return self.trapmf(self.battery, 6, 12, 20, 30) > 0.5

    # =====================================================
    # ODOM CALLBACK + SET HOME
    def odom_callback(self, msg):
        self.last_odom_time = time.time()
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y

        if not self.home_set:
            self.home = (self.x, self.y)
            self.home_set = True
            self.get_logger().info(
                f"HOME SET at ({self.x:.2f}, {self.y:.2f})"
            )

        q = msg.pose.pose.orientation
        _, _, self.yaw = euler_from_quaternion(
            [q.x, q.y, q.z, q.w]
        )

    # =====================================================
    # BATTERY UPDATE (DUMMY)
    def battery_update(self):
        self.battery = max(self.battery - self.battery_drop, 0.0)

    # =====================================================
    # CONTROL LOOP (LATCED FAIL-SAFE)
    def control_loop(self):
        cmd = Twist()

        # ===== FINAL STOP =====
        if self.final_stop:
            self.cmd_pub.publish(cmd)
            return

        # ===== FUZZY DECISION (ONLY IF NOT LATCHED) =====
        if not self.failsafe_latched:
            self.mode = self.fuzzy_decision()

            if self.mode in ["RTH", "STOP"]:
                self.failsafe_latched = True
                self.get_logger().warn(
                    f"FAIL-SAFE LATCHED: {self.mode}"
                )

        # ---------- STOP ----------
        if self.mode == "STOP":
            self.final_stop = True
            self.cmd_pub.publish(cmd)
            return

        # ---------- RTH ----------
        if self.mode == "RTH" and self.home_set:
            reached = self.go_to_target(self.home, cmd)
            self.cmd_pub.publish(cmd)

            if reached:
                self.get_logger().info("RTH COMPLETE - SYSTEM STOP")
                self.final_stop = True
            return

        # ---------- MISSION ----------
        if self.current_wp < len(self.waypoints):
            target = self.waypoints[self.current_wp]
            reached = self.go_to_target(target, cmd)

            if reached:
                self.current_wp += 1
                self.get_logger().info(
                    f"Waypoint {self.current_wp} reached"
                )

                if self.current_wp >= len(self.waypoints):
                    self.mode = "RTH"
                    self.failsafe_latched = True
                    self.get_logger().info(
                        "MISSION COMPLETE → RETURN HOME"
                    )

            self.cmd_pub.publish(cmd)
            return

        self.cmd_pub.publish(cmd)

    # =====================================================
    # MOVE TO TARGET
    def go_to_target(self, target, cmd):
        dx = target[0] - self.x
        dy = target[1] - self.y
        distance = math.hypot(dx, dy)

        target_yaw = math.atan2(dy, dx)
        yaw_error = math.atan2(
            math.sin(target_yaw - self.yaw),
            math.cos(target_yaw - self.yaw)
        )

        if distance > 0.5:
            cmd.linear.x = 1.0
            cmd.angular.z = 1.5 * yaw_error
            return False
        else:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            return True

    # =====================================================
    # MONITOR TERMINAL
    def monitor_status(self):
        comm_delay = time.time() - self.last_odom_time

        wp_info = "-"
        if self.current_wp < len(self.waypoints):
            wp_info = f"{self.current_wp}/{len(self.waypoints)}"

        warning_msg = "-"
        if self.battery_low():
            warning_msg = "⚠️ BATTERY LOW (DANGER)"
        elif self.battery_warning():
            warning_msg = "⚠️ BATTERY MEDIUM (WARNING)"

        self.get_logger().info(
f"""
================ SYSTEM STATUS =================
Mode            : {self.mode}
Battery (%)     : {self.battery:.1f}
Comm Delay (s)  : {comm_delay:.2f}
Waypoint        : {wp_info}
Warning         : {warning_msg}
Home (x,y)      : {self.home}
Position (x,y)  : ({self.x:.2f}, {self.y:.2f})
===============================================
"""
        )


# =====================================================
def main():
    rclpy.init()
    node = WaypointFailSafe()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
