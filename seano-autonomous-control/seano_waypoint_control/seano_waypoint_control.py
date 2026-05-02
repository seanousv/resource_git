#!/usr/bin/env python3
import json, ssl, time, math, threading
import rclpy
from rclpy.node import Node
from std_msgs.msg import String, Bool
from sensor_msgs.msg import NavSatFix
from geometry_msgs.msg import Twist
import paho.mqtt.client as mqtt
from pymavlink import mavutil

VEHICLE_CODE  = "USV-001"
MQTT_BROKER   = "mqtt.seano.cloud"
MQTT_PORT     = 8883
MQTT_USER     = "seanomqtt"
MQTT_PASS     = "Seano2025*"
FC_CONNECTION = 'udpin:127.0.0.1:14552'
FC_BAUD       = 57600
RC_NEUTRAL    = 1350
RC_MAX        = 1900
RC_MIN        = 1100
LOOKAHEAD     = 20.0
BASE_THRUST   = 300
KP_STEER      = 0.8
KI_STEER      = 0.002
KD_STEER      = 0.1
STEER_AUTH    = 0.5
ARRIVE_DIST   = 3.0
DEADBAND      = math.radians(10)


class WaypointNode(Node):
    def __init__(self):
        super().__init__('seano_waypoint_control')
        self.get_logger().info(f'Starting — {VEHICLE_CODE}')

        self.state = {
            "armed": False, "mode": "MANUAL",
            "lat": 0.0, "lon": 0.0, "alt": 0.0,
            "heading": 0.0, "speed": 0.0,
            "waypoints": [], "wp_index": 0,
            "mission_active": False,
            "prev_lat": 0.0, "prev_lon": 0.0,
        }

        self.pub_status  = self.create_publisher(String,    'usv/status',  10)
        self.pub_gps     = self.create_publisher(NavSatFix, 'usv/gps',     10)
        self.pub_mode    = self.create_publisher(String,    'usv/mode',    10)
        self.pub_armed   = self.create_publisher(Bool,      'usv/armed',   10)
        self.pub_cmdvel  = self.create_publisher(Twist,     'usv/cmd_vel', 10)
        self.create_subscription(String, 'usv/command',  self._ros_cmd_cb, 10)
        self.create_subscription(String, 'usv/waypoint', self._ros_wp_cb,  10)

        try:
            self.mav = mavutil.mavlink_connection(FC_CONNECTION, baud=FC_BAUD)
            self.mav.wait_heartbeat()
            self.get_logger().info('✓ FC connected')
        except Exception as e:
            self.get_logger().error(f'FC error: {e}')
            self.mav = None

        self.mqtt_client = mqtt.Client(client_id=f"waypoint-{VEHICLE_CODE}")
        self.mqtt_client.username_pw_set(MQTT_USER, MQTT_PASS)
        self.mqtt_client.tls_set(tls_version=ssl.PROTOCOL_TLS)
        self.mqtt_client.on_connect = self._mqtt_connect
        self.mqtt_client.on_message = self._mqtt_message
        try:
            self.mqtt_client.connect(MQTT_BROKER, MQTT_PORT)
            self.mqtt_client.loop_start()
        except Exception as e:
            self.get_logger().error(f'MQTT error: {e}')

        threading.Thread(target=self._telemetry_loop, daemon=True).start()
        threading.Thread(target=self._mission_loop,   daemon=True).start()

    def _rc_thrust(self, left, right):
        if not self.mav:
            return
        def to_rc(v):
            return int(RC_NEUTRAL + (v / 300.0) * (RC_MAX - RC_NEUTRAL))
        l = max(RC_MIN, min(RC_MAX, to_rc(left)))
        r = max(RC_MIN, min(RC_MAX, to_rc(right)))
        self.mav.mav.rc_channels_override_send(
            self.mav.target_system, self.mav.target_component,
            l, RC_NEUTRAL, r, RC_NEUTRAL, 0, 0, 0, 0)
        tw = Twist()
        tw.linear.x  = float((left + right) / 2)
        tw.angular.z = float((right - left) / (2 * 300))
        self.pub_cmdvel.publish(tw)

    def _rc_stop(self):
        if self.mav:
            self.mav.mav.rc_channels_override_send(
                self.mav.target_system, self.mav.target_component,
                RC_NEUTRAL, RC_NEUTRAL, RC_NEUTRAL, RC_NEUTRAL,
                0, 0, 0, 0)

    def _get_pose(self):
        if not self.mav:
            return None
        try:
            gps = self.mav.recv_match(type='GLOBAL_POSITION_INT', blocking=True, timeout=2)
            att = self.mav.recv_match(type='ATTITUDE',            blocking=True, timeout=2)
            if gps and att:
                return {
                    "lat":   gps.lat / 1e7,
                    "lon":   gps.lon / 1e7,
                    "alt":   gps.relative_alt / 1000.0,
                    "yaw":   att.yaw,
                    "speed": math.sqrt(gps.vx**2 + gps.vy**2) / 100.0,
                }
        except Exception as e:
            self.get_logger().warn(f'Pose error: {e}')
        return None

    def _handle_command(self, cmd: str):
        cmd = cmd.strip().upper()
        self.get_logger().info(f'→ CMD: {cmd}')
        if cmd in ("ARM", "FORCE_ARM"):
            self.state["armed"] = True
            self.state["mode"]  = "MANUAL"
            self._pub_status("ARM successful", True)
        elif cmd in ("DISARM", "FORCE_DISARM"):
            self.state["armed"] = False
            self.state["mission_active"] = False
            self._rc_stop()
            self._pub_status("DISARM successful", True)
        elif cmd == "AUTO":
            if self.state["waypoints"]:
                self.state.update({"mode": "AUTO", "mission_active": True,
                                   "wp_index": 0,
                                   "prev_lat": self.state["lat"],
                                   "prev_lon": self.state["lon"]})
                self._pub_status("Mode AUTO - mission started", True)
            else:
                self._pub_status("No waypoints loaded", False)
        elif cmd in ("MANUAL", "HOLD"):
            self.state["mode"] = cmd
            self.state["mission_active"] = False
            self._rc_stop()
            self._pub_status(f"Mode {cmd}", True)
        elif cmd == "RTL":
            self.state.update({"mode": "RTL", "mission_active": True,
                               "waypoints": [{"lat": self.state["lat"],
                                              "lon": self.state["lon"]}],
                               "wp_index": 0})
            self._pub_status("RTL initiated", True)
        else:
            self._pub_status(f"Unknown: {cmd}", False)
        m = String(); m.data = self.state["mode"];  self.pub_mode.publish(m)
        b = Bool();   b.data = self.state["armed"]; self.pub_armed.publish(b)
    

def _mav_arm(self, arm: bool) -> bool:
    if not self.mav:
        self.get_logger().warn('MAV not connected')
        return False
    try:
        self.mav.mav.command_long_send(
            self.mav.target_system,
            self.mav.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1 if arm else 0,
            21196 if not arm else 0,
            0, 0, 0, 0, 0
        )
        deadline = time.time() + 4.0
        while time.time() < deadline:
            ack = self.mav.recv_match(type='COMMAND_ACK', blocking=True, timeout=1)
            if ack is None:
                continue
            if ack.command == mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM:
                if ack.result == 0:
                    self.get_logger().info(f'✓ FC {"ARM" if arm else "DISARM"} confirmed')
                    return True
                else:
                    self.get_logger().warn(f'✗ FC rejected (result={ack.result})')
                    return False
        self.get_logger().warn('✗ ARM timeout — no ACK from FC')
        return False
    except Exception as e:
        self.get_logger().error(f'ARM error: {e}')
        return False

def _handle_command(self, cmd: str):
    cmd = cmd.strip().upper()
    self.get_logger().info(f'→ CMD: {cmd}')
    if cmd in ("ARM", "FORCE_ARM"):
        ok = self._mav_arm(True)
        if ok:
            self.state["armed"] = True
            self.state["mode"]  = "MANUAL"
            self._pub_status("ARM successful", True)
        else:
            self._pub_status("ARM rejected by FC", False)
    elif cmd in ("DISARM", "FORCE_DISARM"):
        ok = self._mav_arm(False)
        if ok:
            self.state["armed"] = False
            self.state["mission_active"] = False
            self._rc_stop()
            self._pub_status("DISARM successful", True)
        else:
            self._pub_status("DISARM rejected by FC", False)
    elif cmd == "AUTO":
        if self.state["waypoints"]:
            self.state.update({"mode": "AUTO", "mission_active": True,
                               "wp_index": 0,
                               "prev_lat": self.state["lat"],
                               "prev_lon": self.state["lon"]})
            self._pub_status("Mode AUTO - mission started", True)
        else:
            self._pub_status("No waypoints loaded", False)
    elif cmd in ("MANUAL", "HOLD"):
        self.state["mode"] = cmd
        self.state["mission_active"] = False
        self._rc_stop()
        self._pub_status(f"Mode {cmd}", True)
    elif cmd == "RTL":
        self.state.update({"mode": "RTL", "mission_active": True,
                           "waypoints": [{"lat": self.state["lat"],
                                          "lon": self.state["lon"]}],
                           "wp_index": 0})
        self._pub_status("RTL initiated", True)
    else:
        self._pub_status(f"Unknown: {cmd}", False)
    m = String(); m.data = self.state["mode"];  self.pub_mode.publish(m)
    b = Bool();   b.data = self.state["armed"]; self.pub_armed.publish(b)

    def _handle_waypoint(self, raw):
        wps = []
        for wp in raw:
            lat = wp.get("latitude",  wp.get("lat"))
            lon = wp.get("longitude", wp.get("lon", wp.get("lng")))
            if lat and lon:
                wps.append({"lat": float(lat), "lon": float(lon)})
        if wps:
            self.state["waypoints"] = wps
            self.state["wp_index"]  = 0
            self._pub_status(f"Uploaded {len(wps)} waypoints", True)
        else:
            self._pub_status("No valid waypoints", False)

    def _ros_cmd_cb(self, msg):
        try:
            self._handle_command(json.loads(msg.data).get("command", msg.data))
        except Exception:
            self._handle_command(msg.data)

    def _ros_wp_cb(self, msg):
        try:
            p = json.loads(msg.data)
            self._handle_waypoint(p.get("waypoints", p if isinstance(p, list) else []))
        except Exception as e:
            self.get_logger().error(f'WP parse error: {e}')

    def _mqtt_connect(self, c, u, f, rc):
        if rc == 0:
            self.get_logger().info('✓ MQTT connected')
            c.subscribe(f"seano/{VEHICLE_CODE}/command",  qos=1)
            c.subscribe(f"seano/{VEHICLE_CODE}/waypoint", qos=1)

    def _mqtt_message(self, c, u, msg):
        try:
            p = json.loads(msg.payload.decode())
            if "/command"  in msg.topic: self._handle_command(p.get("command", ""))
            elif "/waypoint" in msg.topic: self._handle_waypoint(p.get("waypoints", []))
        except Exception as e:
            self.get_logger().error(f'MQTT msg error: {e}')

    def _pub_status(self, message, success):
        payload = json.dumps({"status": "success" if success else "error",
                              "message": message, "vehicle_id": VEHICLE_CODE})
        try:
            self.mqtt_client.publish(f"seano/{VEHICLE_CODE}/status", payload, qos=1)
        except Exception:
            pass
        msg = String(); msg.data = payload
        self.pub_status.publish(msg)
        self.get_logger().info(f'{"✓" if success else "✗"} {message}')

    def _telemetry_loop(self):
        while rclpy.ok():
            pose = self._get_pose()
            if pose:
                self.state.update({
                    "lat": pose["lat"], "lon": pose["lon"],
                    "alt": pose["alt"], "speed": pose["speed"],
                    "heading": (90.0 - math.degrees(pose["yaw"])) % 360,
                })
            telem = {
                "vehicle_code": VEHICLE_CODE,
                "latitude":     round(self.state["lat"],     7),
                "longitude":    round(self.state["lon"],     7),
                "altitude":     round(self.state["alt"],     2),
                "heading":      round(self.state["heading"], 2),
                "speed":        round(self.state["speed"],   2),
                "mode":         self.state["mode"],
                "armed":        self.state["armed"],
                "battery_voltage":    46.8,
                "battery_percentage": 100.0,
                "system_status": "ACTIVE" if self.state["armed"] else "STANDBY",
            }
            try:
                self.mqtt_client.publish(
                    f"seano/{VEHICLE_CODE}/telemetry", json.dumps(telem), qos=1)
            except Exception:
                pass
            gps = NavSatFix()
            gps.latitude  = self.state["lat"]
            gps.longitude = self.state["lon"]
            gps.altitude  = self.state["alt"]
            self.pub_gps.publish(gps)
            time.sleep(0.2)

    def _mission_loop(self):
        prev_err = integral_err = 0.0
        dt = alpha = 0.5
        while rclpy.ok():
            time.sleep(dt)
            if not self.state["mission_active"] or not self.state["waypoints"]:
                continue
            if self.state["wp_index"] >= len(self.state["waypoints"]):
                self.state["mission_active"] = False
                self.state["mode"] = "HOLD"
                self._rc_stop()
                self._pub_status("Mission complete!", True)
                continue
            wp   = self.state["waypoints"][self.state["wp_index"]]
            pose = self._get_pose()
            if not pose:
                continue
            o_lat = self.state["prev_lat"] or pose["lat"]
            o_lon = self.state["prev_lon"] or pose["lon"]

            def to_local(lat, lon):
                y = (lat - o_lat) * 111320.0
                x = (lon - o_lon) * 111320.0 * math.cos(math.radians(o_lat))
                return x, y

            ux, uy = to_local(pose["lat"], pose["lon"])
            wx, wy = to_local(wp["lat"],   wp["lon"])
            dist   = math.hypot(wx - ux, wy - uy)

            if dist < ARRIVE_DIST:
                self.get_logger().info(f'✓ WP{self.state["wp_index"]+1} reached!')
                self._pub_status(f'Waypoint {self.state["wp_index"]+1} reached', True)
                self._rc_stop()
                time.sleep(2.0)
                self.state["prev_lat"] = wp["lat"]
                self.state["prev_lon"] = wp["lon"]
                self.state["wp_index"] += 1
                prev_err = integral_err = 0.0
                continue

            psi_path    = math.atan2(wy, wx)
            cross_track = -math.sin(psi_path) * ux + math.cos(psi_path) * uy
            target_yaw  = psi_path + math.atan2(-cross_track, LOOKAHEAD)
            err         = target_yaw - pose["yaw"]
            while err >  math.pi: err -= 2 * math.pi
            while err < -math.pi: err += 2 * math.pi

            f_err        = alpha * prev_err + (1 - alpha) * err
            d_err        = (f_err - prev_err) / dt
            integral_err = max(-20.0, min(20.0, integral_err + f_err * dt))
            steer        = 0.0 if abs(f_err) < DEADBAND else max(-1.0, min(1.0,
                KP_STEER * f_err + KI_STEER * integral_err + KD_STEER * d_err))
            prev_err = f_err

            fwd = BASE_THRUST * max(0.3, 1.0 - abs(f_err) / math.radians(90))
            if abs(f_err) > math.radians(90):
                t = BASE_THRUST * 0.85
                l, r = (-t, t) if f_err > 0 else (t, -t)
            else:
                l = fwd - steer * BASE_THRUST * STEER_AUTH
                r = fwd + steer * BASE_THRUST * STEER_AUTH

            l = max(-300, min(300, l))
            r = max(-300, min(300, r))
            self._rc_thrust(l, r)
            self.get_logger().info(
                f'WP{self.state["wp_index"]+1} dist={dist:.1f}m '
                f'cte={cross_track:.1f}m err={math.degrees(f_err):.1f}° '
                f'L={l:.0f} R={r:.0f}')


def main(args=None):
    rclpy.init(args=args)
    node = WaypointNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
