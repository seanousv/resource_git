#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
import time
import json
import math
import subprocess
import threading

from mavros_msgs.srv import SetMode
from mavros_msgs.msg import WaypointList, State, HomePosition
from nav_msgs.msg import Odometry

from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy

import paho.mqtt.client as mqtt


class FailSafeNode(Node):

    def __init__(self):
        super().__init__('failsafe_node')

        # ================= MAVROS =================
        self.set_mode_client = self.create_client(SetMode, '/mavros/set_mode')

        qos_wp = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            depth=10
        )

        qos_odom = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.create_subscription(WaypointList, '/mavros/mission/waypoints', self.wp_callback, qos_wp)
        self.create_subscription(State, '/mavros/state', self.state_callback, 10)
        self.create_subscription(Odometry, '/mavros/local_position/odom', self.odom_callback, qos_odom)
        self.create_subscription(HomePosition, '/mavros/home_position/home', self.home_callback, 10)

        # ================= MQTT =================
        self.battery_percent = None
        self.initial_battery = None   # Di-set HANYA saat mode masuk AUTO
        self.last_mqtt_time  = time.time()

        self.mqtt_broker = "mqtt.seano.cloud"
        self.mqtt_port   = 8883

        self.mqtt_client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1)
        self.mqtt_client.username_pw_set("seanomqtt", "Seano2025*")
        self.mqtt_client.tls_set()
        self.mqtt_client.tls_insecure_set(True)

        self.mqtt_client.on_connect    = self.on_connect
        self.mqtt_client.on_disconnect = self.on_disconnect
        self.mqtt_client.on_message    = self.on_mqtt_message

        self.mqtt_client.connect_async(self.mqtt_broker, self.mqtt_port, 60)
        self.mqtt_client.loop_start()

        self.battery_topic = "seano/USV-001/battery"
        self.alert_topic   = "seano/USV-001/failsafe/alert"

        # ================= HOME POSITION =================
        self.home_lat = None
        self.home_lon = None

        # ================= COMM MONITORING =================
        self.wifi_rssi      = None
        self.ping_latency   = None
        self.mqtt_connected = False

        self.comm_lost_since = None

        self.comm_timeout_loiter = 5.0
        self.comm_timeout_rtl    = 15.0

        self.comm_failsafe_tier = None

        self._signal_thread = threading.Thread(target=self._signal_monitor_loop, daemon=True)
        self._signal_thread.start()

        # ================= STATE =================
        self.last_mode_sent  = ""

        self.ALERT_INTERVAL  = 60.0
        self.last_alert_time = {}

        self.state_timeout = 7.0

        self.mav_connected   = False
        self.last_state_time = time.time()
        self.current_mode    = "UNKNOWN"

        self.state_status = "OK"
        self.state_delay  = 0.0

        # ================= WAYPOINT =================
        self.total_wp   = 0
        self.current_wp = 0

        self.last_wp_count = 0
        self.last_wp_seq   = -1

        self._last_valid_waypoints = []

        # ================= MOVEMENT =================
        self.prev_x = None
        self.prev_y = None

        # travelled_distance → hanya dihitung saat mode AUTO aktif
        # total_distance     → diupdate kapanpun ada upload WP baru
        self.travelled_distance = 0.0
        self.total_distance     = 0.0

        # Flag: apakah sedang dalam mode AUTO (misi aktif)
        self.mission_active = False

        self.last_distance    = 0.0
        self.last_move_time   = time.time()
        self.min_movement     = 1.0
        self.wp_stuck_timeout = 30.0

        self.is_returning = False

        # ================= TIMER =================
        self.create_timer(0.5, self.control_loop)

        self.get_logger().info("FAIL-SAFE (TIERED COMM + SIGNAL MONITOR) READY")

    # ================================================================
    #  SIGNAL MONITORING THREAD
    # ================================================================

    def _signal_monitor_loop(self):
        while True:
            self._update_wifi_rssi()
            self._update_ping()
            time.sleep(2.0)

    def _update_wifi_rssi(self):
        try:
            result = subprocess.run(
                ["iwconfig"],
                capture_output=True, text=True, timeout=3
            )
            for line in result.stdout.splitlines():
                if "Signal level" in line:
                    part = line.split("Signal level=")[-1].split()[0]
                    self.wifi_rssi = int(part.replace("dBm", "").strip())
                    return
        except Exception:
            pass
        self.wifi_rssi = None

    def _update_ping(self):
        try:
            result = subprocess.run(
                ["ping", "-c", "1", "-W", "2", self.mqtt_broker],
                capture_output=True, text=True, timeout=5
            )
            if result.returncode == 0:
                for line in result.stdout.splitlines():
                    if "time=" in line:
                        ms = float(line.split("time=")[-1].split()[0])
                        self.ping_latency = ms
                        return
            self.ping_latency = None
        except Exception:
            self.ping_latency = None

    # ================================================================
    #  MQTT CALLBACKS
    # ================================================================

    def on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            self.mqtt_connected = True
            self.get_logger().info("MQTT Connected")
            client.subscribe(self.battery_topic)
        else:
            self.mqtt_connected = False
            self.get_logger().warn(f"MQTT Connect failed rc={rc}")

    def on_disconnect(self, client, userdata, rc):
        self.mqtt_connected = False
        self.get_logger().warn(f"MQTT Disconnected rc={rc}")
        if rc != 0:
            self.get_logger().info("MQTT reconnecting...")
            try:
                client.reconnect()
            except Exception as e:
                self.get_logger().warn(f"MQTT reconnect failed: {e}")

    def on_mqtt_message(self, client, userdata, msg):
        """
        Hanya update battery_percent.
        initial_battery TIDAK di-set di sini —
        di-set di state_callback saat mode masuk AUTO.
        """
        try:
            data = json.loads(msg.payload.decode())
            self.battery_percent = data.get("percentage", None)
            self.last_mqtt_time  = time.time()

        except Exception as e:
            self.get_logger().error(f"MQTT parse error: {e}")

    # ================================================================
    #  HELPERS
    # ================================================================

    def gps_distance(self, lat1, lon1, lat2, lon2):
        R = 6371000
        phi1, phi2 = math.radians(lat1), math.radians(lat2)
        dphi    = math.radians(lat2 - lat1)
        dlambda = math.radians(lon2 - lon1)
        a = math.sin(dphi/2)**2 + math.cos(phi1)*math.cos(phi2)*math.sin(dlambda/2)**2
        return 2 * R * math.atan2(math.sqrt(a), math.sqrt(1 - a))

    def recalculate_total_distance(self, valid_waypoints):
        """
        Hitung ulang total distance termasuk jarak balik ke home.
        Dipanggil kapanpun ada upload WP baru atau home berubah.
        """
        total    = 0.0
        wp_count = len(valid_waypoints)

        for i in range(wp_count - 1):
            total += self.gps_distance(
                valid_waypoints[i].x_lat,   valid_waypoints[i].y_long,
                valid_waypoints[i+1].x_lat, valid_waypoints[i+1].y_long
            )

        if self.home_lat is not None and self.home_lon is not None:
            total += self.gps_distance(
                valid_waypoints[-1].x_lat, valid_waypoints[-1].y_long,
                self.home_lat,             self.home_lon
            )
            self.get_logger().info(
                f"[WP] Jarak ke home ditambahkan: home=({self.home_lat:.6f},{self.home_lon:.6f})"
            )
        else:
            self.get_logger().warn(
                "[WP] Home position belum diketahui, jarak ke home tidak dihitung"
            )

        return total

    # ================================================================
    #  SUBSCRIPTIONS
    # ================================================================

    def home_callback(self, msg):
        new_lat = msg.geo.latitude
        new_lon = msg.geo.longitude

        if self.home_lat != new_lat or self.home_lon != new_lon:
            self.home_lat = new_lat
            self.home_lon = new_lon
            self.get_logger().info(
                f"[HOME] Home position updated: ({self.home_lat:.6f}, {self.home_lon:.6f})"
            )

        # Total distance selalu diupdate saat home berubah
        if len(self._last_valid_waypoints) >= 2:
            self.total_distance = self.recalculate_total_distance(self._last_valid_waypoints)
            self.get_logger().info(
                f"[HOME] Total distance recalculated: {self.total_distance:.2f} m"
            )

    def wp_callback(self, msg):
        valid_waypoints = [
            wp for wp in msg.waypoints
            if not (abs(wp.x_lat) < 0.0001 and abs(wp.y_long) < 0.0001)
        ]
        wp_count = len(valid_waypoints)

        if wp_count < 2:
            self.total_wp   = wp_count
            self.current_wp = msg.current_seq
            return

        # ✅ total_distance selalu diupdate saat ada upload WP baru
        # travelled_distance TIDAK direset di sini — direset saat mode AUTO
        if wp_count != self.last_wp_count:
            self.last_wp_count = wp_count
            self.get_logger().info(
                f"[WP] Waypoint count changed → {wp_count}, update total distance"
            )

        self.total_wp   = wp_count
        self.current_wp = msg.current_seq

        self._last_valid_waypoints = valid_waypoints
        self.total_distance = self.recalculate_total_distance(valid_waypoints)
        self.get_logger().info(
            f"[WP] Total distance (termasuk RTH): {self.total_distance:.2f} m"
        )

    def odom_callback(self, msg):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        if self.prev_x is not None:
            step = math.sqrt((x - self.prev_x)**2 + (y - self.prev_y)**2)

            # ✅ Hanya akumulasi jarak saat misi aktif (mode AUTO)
            if step > 0.001 and self.mission_active:
                self.travelled_distance += step
                if abs(self.travelled_distance - self.last_distance) > self.min_movement:
                    self.last_move_time = time.time()
                    self.last_distance  = self.travelled_distance

        self.prev_x = x
        self.prev_y = y

    def state_callback(self, msg):
        prev_mode = self.current_mode
        self.mav_connected   = msg.connected
        self.current_mode    = msg.mode
        self.last_state_time = time.time()

        if prev_mode != self.current_mode:

            if self.current_mode == "AUTO":
                # ✅ Reset travelled & progress saat misi dimulai
                self.travelled_distance = 0.0
                self.last_distance      = 0.0
                self.is_returning       = False
                self.mission_active     = True   # mulai akumulasi jarak

                # ✅ Capture initial_battery tepat saat misi dimulai
                if self.battery_percent is not None:
                    self.initial_battery = self.battery_percent
                    self.get_logger().info(
                        f"[BATTERY] Initial battery captured at mission start: "
                        f"{self.initial_battery:.1f}%"
                    )
                else:
                    self.initial_battery = None
                    self.get_logger().warn(
                        "[BATTERY] Mode AUTO tapi battery_percent belum tersedia. "
                        "initial_battery akan di-set saat data MQTT pertama masuk."
                    )

                self.get_logger().info(
                    "[STATE] Mode → AUTO, mission started — reset travelled distance & progress"
                )

            elif self.current_mode in ("RTL", "SMART_RTL"):
                self.is_returning   = True
                self.mission_active = False   # stop akumulasi saat RTL
                self.get_logger().info(
                    f"[STATE] Mode → {self.current_mode}, mulai hitung jarak RTH"
                )

            else:
                # Mode lain (HOLD, MANUAL, dll) — pause akumulasi
                self.mission_active = False
                self.get_logger().info(
                    f"[STATE] Mode → {self.current_mode}, pause distance accumulation"
                )

    # ================================================================
    #  MONITORS
    # ================================================================

    def monitor_mavlink(self, now):
        self.state_delay = now - self.last_state_time

        if not self.mav_connected or self.state_delay > self.state_timeout:
            self.state_status = "LOST" if not self.mav_connected else "DELAY"
            return True

        self.state_status = "OK"
        return False

    def monitor_comm(self, now):
        comm_alive = (
            self.mqtt_connected and
            (now - self.last_mqtt_time) < self.comm_timeout_loiter
        )

        if comm_alive:
            self.comm_lost_since    = None
            self.comm_failsafe_tier = None
            return False, None

        if self.comm_lost_since is None:
            self.comm_lost_since = now

        lost_duration = now - self.comm_lost_since

        if lost_duration >= self.comm_timeout_rtl:
            self.comm_failsafe_tier = "RTL"
            self.send_alert("COMM_LOST_RTL", f"COMM_LOST_RTL ({lost_duration:.1f}s)")
            return True, "RTL"

        if lost_duration >= self.comm_timeout_loiter:
            self.comm_failsafe_tier = "LOITER"
            self.send_alert("COMM_LOST_LOITER", f"COMM_LOST_LOITER ({lost_duration:.1f}s)")
            return True, "HOLD"

        self.comm_failsafe_tier = None
        self.get_logger().warn(f"Comm gap {lost_duration:.1f}s (threshold 5s)")
        return False, None

    def monitor_waypoint(self, now):
        if self.total_wp < 2 or self.current_wp == 0:
            return False
        if (now - self.last_move_time) < self.wp_stuck_timeout:
            return False
        self.send_alert("WAYPOINT_STUCK", "WAYPOINT_STUCK")
        return True

    # ================================================================
    #  ENERGY
    # ================================================================

    def get_progress(self):
        """Progress (%) berdasarkan travelled vs total distance. Aktif saat misi jalan."""
        if self.total_distance <= 0 or not self.mission_active:
            return 0.0
        return min((self.travelled_distance / self.total_distance) * 100.0, 100.0)

    def get_battery_used(self):
        """Battery terpakai sejak misi mulai (mode AUTO)."""
        if self.initial_battery is None or self.battery_percent is None:
            return None
        return max(self.initial_battery - self.battery_percent, 0.0)

    def get_battery_rate(self):
        """Estimasi pemakaian battery per 1% progress misi."""
        used     = self.get_battery_used()
        progress = self.get_progress()
        if used is None or progress < 1.0:
            return None
        return used / progress

    def energy_check(self):
        if self.initial_battery is None or self.battery_percent is None:
            return False
        progress = self.get_progress()
        if progress < 10:
            return False
        used = self.get_battery_used()
        if used is None or used <= 0:
            return False
        rate   = used / progress
        needed = (100 - progress) * rate * 1.2
        return self.battery_percent < needed

    # ================================================================
    #  ALERT & MODE
    # ================================================================

    def send_alert(self, alert_key, message=None):
        """Rate-limited alert. Hanya kirim ulang setelah ALERT_INTERVAL detik."""
        if message is None:
            message = alert_key

        now       = time.time()
        last_sent = self.last_alert_time.get(alert_key, 0)

        if (now - last_sent) < self.ALERT_INTERVAL:
            return

        self.last_alert_time[alert_key] = now
        self.mqtt_client.publish(self.alert_topic, json.dumps({
            "alert":        message,
            "battery":      self.battery_percent,
            "battery_used": self.get_battery_used(),
            "mode":         self.current_mode,
            "timestamp":    now
        }))
        self.get_logger().warn(f"[ALERT] {message}")

    def reset_alert(self, alert_key):
        if alert_key in self.last_alert_time:
            del self.last_alert_time[alert_key]

    def set_mode(self, mode):
        if mode == self.current_mode or self.last_mode_sent == mode:
            return
        if not self.set_mode_client.wait_for_service(timeout_sec=1.0):
            return
        req = SetMode.Request()
        req.custom_mode = mode
        self.set_mode_client.call_async(req)
        self.last_mode_sent = mode

    # ================================================================
    #  DECISION
    # ================================================================

    def decide_mode(self):
        now = time.time()

        self.monitor_mavlink(now)

        # --- Comm failsafe (tiered) ---
        comm_fail, comm_mode = self.monitor_comm(now)
        if comm_fail:
            return True, comm_mode
        else:
            self.reset_alert("COMM_LOST_RTL")
            self.reset_alert("COMM_LOST_LOITER")

        # --- Waypoint stuck ---
        if self.monitor_waypoint(now):
            return True, "HOLD"
        else:
            self.reset_alert("WAYPOINT_STUCK")

        # --- Battery critical ---
        if self.battery_percent is not None and self.battery_percent <= 5:
            self.send_alert("BATTERY_CRITICAL", "BATTERY_CRITICAL")
            return True, "HOLD"
        else:
            self.reset_alert("BATTERY_CRITICAL")

        # --- Energy not enough to return ---
        if self.energy_check():
            self.send_alert("ENERGY_NOT_ENOUGH", "ENERGY_NOT_ENOUGH")
            return True, "RTL"
        else:
            self.reset_alert("ENERGY_NOT_ENOUGH")

        return False, None

    # ================================================================
    #  CONTROL LOOP
    # ================================================================

    def control_loop(self):
        is_failsafe, target_mode = self.decide_mode()

        if is_failsafe:
            self.set_mode(target_mode)
            requested = target_mode
        else:
            requested = self.current_mode

        # --- Battery metrics ---
        battery      = self.battery_percent if self.battery_percent is not None else 0.0
        battery_used = self.get_battery_used()
        battery_rate = self.get_battery_rate()
        progress     = self.get_progress()

        bat_now_str  = f"{battery:.1f}%"
        bat_init_str = (
            f"{self.initial_battery:.1f}%"
            if self.initial_battery is not None
            else "Waiting AUTO..."
        )
        bat_used_str = (
            f"{battery_used:.1f}%"
            if battery_used is not None
            else "Waiting AUTO..."
        )
        bat_rate_str = (
            f"{battery_rate:.3f}%/prog%"
            if battery_rate is not None
            else "N/A"
        )

        # Progress & distance — tampilkan "Waiting AUTO..." sebelum misi
        if self.mission_active:
            progress_str  = f"{progress:.2f}%"
            distance_str  = f"{self.travelled_distance:.2f}/{self.total_distance:.2f} m"
        else:
            progress_str  = "Waiting AUTO..."
            # total_distance tetap tampil (dari WP upload) tapi travelled belum jalan
            distance_str  = f"0.00/{self.total_distance:.2f} m"

        # --- Comm metrics ---
        now           = time.time()
        comm_lost_sec = (now - self.comm_lost_since) if self.comm_lost_since else 0.0

        if self.wifi_rssi is None:
            rssi_str = "N/A"
        else:
            rssi_str = f"{self.wifi_rssi} dBm"
            if self.wifi_rssi >= -50:
                rssi_str += " (Excellent)"
            elif self.wifi_rssi >= -65:
                rssi_str += " (Good)"
            elif self.wifi_rssi >= -75:
                rssi_str += " (Fair)"
            else:
                rssi_str += " (Weak)"

        ping_str = f"{self.ping_latency:.1f} ms" if self.ping_latency is not None else "Unreachable"

        mqtt_age = now - self.last_mqtt_time
        mqtt_str = f"{'OK' if self.mqtt_connected else 'DISC'} | last {mqtt_age:.1f}s ago"

        tier_str = self.comm_failsafe_tier if self.comm_failsafe_tier else "OK"
        if self.comm_lost_since:
            tier_str += f" ({comm_lost_sec:.1f}s lost)"

        rth_str    = "YES (RTH)" if self.is_returning else "NO"
        active_str = "YES" if self.mission_active else "NO"

        self.get_logger().info(f"""
╔══════════════════════════════════════╗
║          SYSTEM STATUS               ║
╠══════════════════════════════════════╣
║ Requested    : {requested:<22}║
║ FCU Mode     : {self.current_mode:<22}║
║ Failsafe     : {str(is_failsafe):<22}║
║ Mission Act  : {active_str:<22}║
║ Returning    : {rth_str:<22}║
╠══════════════════════════════════════╣
║  SIGNAL MONITORING                   ║
║ WiFi RSSI    : {rssi_str:<22}║
║ Ping MQTT    : {ping_str:<22}║
║ MQTT Status  : {mqtt_str:<22}║
║ Comm Tier    : {tier_str:<22}║
╠══════════════════════════════════════╣
║  BATTERY                             ║
║ Now          : {bat_now_str:<22}║
║ Initial      : {bat_init_str:<22}║
║ Used         : {bat_used_str:<22}║
║ Rate         : {bat_rate_str:<22}║
╠══════════════════════════════════════╣
║  FLIGHT DATA                         ║
║ MAVLink      : {self.state_status:<6} ({self.state_delay:.2f}s)          ║
║ Progress     : {progress_str:<22}║
║ WP           : {f'{self.current_wp}/{self.total_wp}':<22}║
║ Distance     : {distance_str:<22}║
╚══════════════════════════════════════╝
""")


def main():
    rclpy.init()
    node = FailSafeNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()