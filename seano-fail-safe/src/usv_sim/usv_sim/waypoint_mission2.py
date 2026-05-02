#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import time
import json
import math

from mavros_msgs.srv import SetMode
from mavros_msgs.msg import WaypointList, State
from nav_msgs.msg import Odometry
import paho.mqtt.client as mqtt


class FailSafeNode(Node):

    def __init__(self):
        super().__init__('failsafe_node')

        # ================= MAVROS =================
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')

        self.create_subscription(WaypointList, '/mavros/mission/waypoints', self.wp_callback, 10)
        self.create_subscription(State, '/mavros/state', self.state_callback, 10)
        self.create_subscription(Odometry, '/mavros/local_position/odom', self.odom_callback, 10)

        # ================= MQTT =================
        self.battery_percent = None
        self.initial_battery = None
        self.last_mqtt_time = time.time()

        self.battery_topic = "seano/USV-001/battery"
        self.alert_topic = "seano/USV-001/failsafe/alert"

        self.mqtt_client = mqtt.Client()
        self.mqtt_client.username_pw_set("seanomqtt", "Seano2025*")
        self.mqtt_client.tls_set()
        self.mqtt_client.tls_insecure_set(True)

        self.mqtt_client.on_connect = self.on_connect
        self.mqtt_client.on_message = self.on_mqtt_message

        self.mqtt_client.connect("mqtt.seano.cloud", 8883, 60)
        self.mqtt_client.loop_start()

        # ================= STATE =================
        self.last_mode_sent = ""
        self.last_alert_sent = ""

        self.comm_timeout = 5.0
        self.state_timeout = 7.0

        self.mav_connected = False
        self.last_state_time = time.time()
        self.current_mode = "UNKNOWN"

        self.state_status = "OK"
        self.state_delay = 0.0

        # ================= WAYPOINT =================
        self.total_wp = 0
        self.current_wp = 0

        self.last_wp_seq = -1
        self.last_wp_change_time = time.time()
        self.wp_stuck_timeout = 10.0

        self.mission_loaded = False   # 🔥 penting

        # ================= DISTANCE =================
        self.prev_x = None
        self.prev_y = None
        self.travelled_distance = 0.0
        self.total_distance = 0.0

        # ================= TIMER =================
        self.create_timer(0.5, self.control_loop)

        self.get_logger().info("🚀 FAIL-SAFE FINAL READY")

    # ============================================================
    def on_connect(self, client, userdata, flags, rc):
        self.get_logger().info("✅ MQTT Connected")
        client.subscribe(self.battery_topic)

    # ============================================================
    def on_mqtt_message(self, client, userdata, msg):
        try:
            data = json.loads(msg.payload.decode())

            self.battery_percent = data.get("percentage", None)
            self.last_mqtt_time = time.time()

            if self.initial_battery is None and self.battery_percent is not None:
                self.initial_battery = self.battery_percent

        except Exception as e:
            self.get_logger().error(f"MQTT Error: {e}")

    # ============================================================
    def gps_distance(self, lat1, lon1, lat2, lon2):
        R = 6371000
        phi1 = math.radians(lat1)
        phi2 = math.radians(lat2)

        dphi = math.radians(lat2 - lat1)
        dlambda = math.radians(lon2 - lon1)

        a = math.sin(dphi/2)**2 + math.cos(phi1)*math.cos(phi2)*math.sin(dlambda/2)**2
        return 2 * R * math.atan2(math.sqrt(a), math.sqrt(1 - a))

    # ============================================================
    def wp_callback(self, msg):

        if len(msg.waypoints) < 2:
            return

        # 🔥 DETEKSI MISSION BARU
        if not self.mission_loaded:
            self.get_logger().info("📍 Mission Loaded")
            self.travelled_distance = 0.0
            self.mission_loaded = True

        self.total_wp = len(msg.waypoints)
        self.current_wp = msg.current_seq

        # WP change monitor
        if self.current_wp != self.last_wp_seq:
            self.last_wp_seq = self.current_wp
            self.last_wp_change_time = time.time()

        # Hitung total distance (sekali saja)
        if self.total_distance == 0.0:
            for i in range(len(msg.waypoints) - 1):
                wp1 = msg.waypoints[i]
                wp2 = msg.waypoints[i + 1]

                d = self.gps_distance(wp1.x_lat, wp1.y_long, wp2.x_lat, wp2.y_long)

                if d > 100000:
                    self.total_distance = 0.0
                    return

                self.total_distance += d

    # ============================================================
    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        if self.prev_x is not None:
            dx = x - self.prev_x
            dy = y - self.prev_y

            step = math.sqrt(dx*dx + dy*dy)

            if step > 0.01:
                self.travelled_distance += step

        self.prev_x = x
        self.prev_y = y

    # ============================================================
    def state_callback(self, msg):
        self.mav_connected = msg.connected
        self.current_mode = msg.mode
        self.last_state_time = time.time()

    # ============================================================
    def monitor_mavlink_state(self, now):
        self.state_delay = now - self.last_state_time

        if not self.mav_connected:
            self.state_status = "LOST"
            self.send_alert("STATE_LOST")
            return True

        if self.state_delay > self.state_timeout:
            self.state_status = "DELAY"
            self.send_alert("STATE_DELAY")
            return True

        self.state_status = "OK"
        return False

    # ============================================================
    def monitor_waypoint(self, now):
        if self.total_wp == 0:
            return False

        if (now - self.last_wp_change_time) > self.wp_stuck_timeout:
            self.send_alert("WAYPOINT_STUCK")
            return True

        return False

    # ============================================================
    def get_progress(self):
        if self.total_distance < 1:
            return 0.0
        return min((self.travelled_distance / self.total_distance) * 100.0, 100.0)

    # ============================================================
    def energy_check(self):
        if self.initial_battery is None or self.battery_percent is None:
            return False

        progress = self.get_progress()

        if progress < 5:
            return False

        used = self.initial_battery - self.battery_percent
        if used <= 0:
            return False

        rate = used / progress
        needed = (100 - progress) * rate * 1.2

        return self.battery_percent < needed

    # ============================================================
    def send_alert(self, message):
        if self.last_alert_sent == message:
            return

        self.mqtt_client.publish(self.alert_topic, json.dumps({
            "alert": message,
            "battery": self.battery_percent,
            "mode": self.current_mode,
            "timestamp": time.time()
        }))

        self.last_alert_sent = message
        self.get_logger().warn(f"🚨 {message}")

    # ============================================================
    def set_mode(self, mode):

        if self.last_mode_sent == mode:
            return

        if not self.set_mode_client.wait_for_service(timeout_sec=1.0):
            return

        req = SetMode.Request()
        req.custom_mode = mode

        self.set_mode_client.call_async(req)
        self.last_mode_sent = mode

    # ============================================================
    def decide_mode(self):

        now = time.time()

        if self.monitor_mavlink_state(now):
            return True, "HOLD"

        if self.monitor_waypoint(now):
            return True, "HOLD"

        if (now - self.last_mqtt_time) > self.comm_timeout:
            self.send_alert("COMMUNICATION_LOST")
            return True, "HOLD"

        if self.battery_percent is not None and self.battery_percent <= 5:
            self.send_alert("BATTERY_CRITICAL")
            return True, "HOLD"

        if self.energy_check():
            self.send_alert("ENERGY_NOT_ENOUGH")
            return True, "RTL"

        self.last_alert_sent = ""
        return False, None

    # ============================================================
    def control_loop(self):

        is_failsafe, target_mode = self.decide_mode()

        if is_failsafe:
            self.set_mode(target_mode)
            requested = target_mode
        else:
            requested = self.current_mode

        battery = self.battery_percent if self.battery_percent else 0
        progress = self.get_progress()

        self.get_logger().info(f"""
===== SYSTEM STATUS =====
Requested   : {requested}
FCU Mode    : {self.current_mode}
Failsafe    : {is_failsafe}
MAVLink     : {self.state_status} ({self.state_delay:.2f}s)
Battery     : {battery:.2f}
Progress    : {progress:.2f}
WP          : {self.current_wp}/{self.total_wp}
Distance    : {self.travelled_distance:.2f}/{self.total_distance:.2f}
========================
""")


def main():
    rclpy.init()
    node = FailSafeNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()