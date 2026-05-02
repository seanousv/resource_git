#!/usr/bin/env python3
# note: menggunakan web buatan sendiri, tidak terhubung dengan web SeaPortal
# GPS diambil dari MAVROS topic /mavros/global_position/raw/fix
# Kontrol FC (ARM/DISARM/RTL) tetap via pymavlink UDP dari MAVROS gcs_url

import math
import threading
import time
import json
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import NavSatFix  # <-- GPS dari MAVROS
from mavros_msgs.msg import State      # <-- Mode dari MAVROS
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from pymavlink import mavutil
import paho.mqtt.client as mqtt


class AntiTheftNode(Node):
    def __init__(self):
        super().__init__('anti_theft_node')

        # --- PARAMETERS ---
        # connection_string: terima MAVLink dari MAVROS via gcs_url laptop
        self.declare_parameter('connection_string', 'udpin:0.0.0.0:14555')
        self.declare_parameter('baud_rate', 115200)
        self.declare_parameter('source_system', 191)
        self.declare_parameter('stream_rate_hz', 5)

        self.declare_parameter('home_geofence_limit', 10.0)
        self.declare_parameter('manual_geofence_limit', 50.0)
        self.declare_parameter('xte_limit', 5.0)
        self.declare_parameter('turn_radius_tolerance', 3.0)
        self.declare_parameter('alarm_delay', 4)

        self.declare_parameter('tilt_limit_deg', 10.0)
        self.declare_parameter('tilt_time_limit_sec', 5.0)

        self.declare_parameter('pickup_threshold_mg', 100.0)
        self.pickup_threshold_mg = float(self.get_parameter('pickup_threshold_mg').value)

        self.connection_string = self.get_parameter('connection_string').value
        self.baud_rate = int(self.get_parameter('baud_rate').value)
        self.source_system = int(self.get_parameter('source_system').value)
        self.stream_rate_hz = int(self.get_parameter('stream_rate_hz').value)

        self.home_geofence_limit = float(self.get_parameter('home_geofence_limit').value)
        self.manual_geofence_limit = float(self.get_parameter('manual_geofence_limit').value)
        self.xte_limit = float(self.get_parameter('xte_limit').value)
        self.turn_radius_tolerance = float(self.get_parameter('turn_radius_tolerance').value)
        self.alarm_delay = int(self.get_parameter('alarm_delay').value)

        self.tilt_limit_rad = math.radians(self.get_parameter('tilt_limit_deg').value)
        self.tilt_time_limit_sec = float(self.get_parameter('tilt_time_limit_sec').value)

        # --- STATE VARIABLES ---
        self.lock = threading.Lock()

        self.lat = None
        self.lon = None
        self.gps_fix = False  # <-- flag GPS fix dari MAVROS
        self.mode_name = 'UNKNOWN'
        self.home_loc = None
        self.current_wp_seq = 0
        self.waypoints = {}
        self.xte_violation_count = 0

        self.is_armed = False
        self.is_manual_input = False

        self._stream_last_requested = time.time()
        self._geofence_alarm_active = False
        self._geofence_alarm_start = 0.0

        # State Kemiringan (Tilt)
        self.roll = 0.0
        self.pitch = 0.0
        self.yaw = 0.0
        self.tilt_start_time = None

        # State Z Acceleration (Lift)
        self.current_zacc = None
        self.baseline_zacc = None
        self._lift_cooldown_active = False
        self._lift_cooldown_start = 0.0

        # State Telemetri Tambahan
        self.altitude = 0.0
        self.speed = 0.0
        self.heading = 0.0
        self.rssi = 0

        # --- MQTT CONFIGURATION ---
        self.mqtt_broker = "mqtt.seano.cloud"
        self.mqtt_port = 8883
        self.mqtt_keepalive = 60
        self.vehicle_code = "USV-001"  # Ganti sesuai kode kendaraan Anda

        self._setup_mqtt()

        # --- GPS SUBSCRIBER DARI MAVROS ---
        # Menggantikan GLOBAL_POSITION_INT dari pymavlink
        # QoS BEST_EFFORT untuk cocok dengan MAVROS sensor publisher
        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            depth=10
        )
        # QoS RELIABLE untuk /mavros/state
        qos_state = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            depth=10
        )

        self.gps_sub = self.create_subscription(
            NavSatFix,
            '/mavros/global_position/raw/fix',
            self._gps_callback,
            qos_sensor
        )
        self.get_logger().info('Subscriber GPS ke /mavros/global_position/raw/fix aktif.')

        self.state_sub = self.create_subscription(
            State,
            '/mavros/state',
            self._state_callback,
            qos_state
        )
        self.get_logger().info('Subscriber State ke /mavros/state aktif.')

        # --- MAVLINK CONNECTION (untuk kontrol: ARM/DISARM/RTL/Mode) ---
        # Tidak dipakai untuk GPS lagi — hanya untuk perintah kontrol
        self.get_logger().info(f'Menghubungkan MAVLink (kontrol) via {self.connection_string}')
        self.master = mavutil.mavlink_connection(
            self.connection_string,
            baud=self.baud_rate,
            source_system=self.source_system,
            source_component=191,
            autoreconnect=True,
        )

        self.get_logger().info('Menunggu heartbeat dari flight controller...')
        hb = self.master.wait_heartbeat(timeout=30)
        if hb:
            self.get_logger().info(
                f'Heartbeat diterima! (sys={self.master.target_system}, comp={self.master.target_component})'
            )
        else:
            self.get_logger().warn('Heartbeat timeout — melanjutkan dengan target_system default.')

        # Reader thread untuk data non-GPS (HEARTBEAT, ATTITUDE, RAW_IMU, MISSION_CURRENT)
        self.reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self.reader_thread.start()

        self._request_data_streams()
        self._download_mission()

        self.timer = self.create_timer(1.0, self._main_loop)
        self.get_logger().info('ANTI-THEFT READY — GPS dari MAVROS, Kontrol via pymavlink UDP')

    # -------------------------------------------------------------------------
    # GPS CALLBACK — dari MAVROS topic
    # -------------------------------------------------------------------------
    def _gps_callback(self, msg: NavSatFix):
        """
        Callback subscriber /mavros/global_position/raw/fix.
        status.status: -1 = no fix, 0 = fix, 1 = SBAS, 2 = GBAS
        """
        with self.lock:
            if msg.status.status >= 0:
                self.lat = msg.latitude
                self.lon = msg.longitude
                self.gps_fix = True
            else:
                self.gps_fix = False
                self.get_logger().warn('GPS belum fix dari MAVROS (status < 0)...')

    def _state_callback(self, msg: State):
        """Callback subscriber /mavros/state — update mode, armed, dll."""
        with self.lock:
            self.mode_name = msg.mode
            self.is_armed = msg.armed
            self.is_manual_input = msg.manual_input

    # -------------------------------------------------------------------------
    # MQTT
    # -------------------------------------------------------------------------
    def _setup_mqtt(self):
        # Gunakan CallbackAPIVersion.VERSION1 agar kompatibel dengan paho-mqtt v2.x
        self.mqtt_client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION1)
        self.mqtt_client.username_pw_set("seanomqtt", "Seano2025*")
        self.mqtt_client.tls_set()
        self.mqtt_client.tls_insecure_set(True)
        self.mqtt_client.on_connect = self.on_connect
        self.mqtt_client.on_disconnect = self.on_disconnect
        self.mqtt_client.on_message = self.on_mqtt_message
        try:
            # LWT: broker otomatis publish 'offline' jika koneksi terputus mendadak
            status_topic = f"seano/{self.vehicle_code}/status"
            import datetime
            lwt_payload = json.dumps({
                "vehicle_code": self.vehicle_code,
                "status": "offline",
                "timestamp": datetime.datetime.utcnow().strftime("%Y-%m-%dT%H:%M:%SZ")
            })
            self.mqtt_client.will_set(status_topic, lwt_payload, qos=1, retain=True)
            # connect_async agar tidak blocking saat startup
            self.mqtt_client.connect_async(self.mqtt_broker, self.mqtt_port, self.mqtt_keepalive)
            self.mqtt_client.loop_start()
            self.get_logger().info(f'Menghubungkan ke MQTT Broker {self.mqtt_broker}:{self.mqtt_port}...')
        except Exception as e:
            self.get_logger().error(f'Gagal menghubungkan ke MQTT Broker: {e}')

    def on_connect(self, client, userdata, flags, rc):
        if rc == 0:
            self.get_logger().info('Berhasil terhubung ke MQTT Broker (SeaPortal)!')
            # Subscribe ke topic command dari server setelah connect (termasuk reconnect)
            command_topic = f"seano/{self.vehicle_code}/command"
            client.subscribe(command_topic, qos=1)
            self.get_logger().info(f'Subscribe ke topic: {command_topic}')
            # Publish status online
            self._publish_status("online")
        else:
            self.get_logger().error(f'Gagal connect MQTT, kode: {rc}')

    def on_disconnect(self, client, userdata, rc):
        self.get_logger().warn(f'MQTT terputus (kode: {rc}). Mencoba reconnect...')

    def on_mqtt_message(self, client, userdata, msg):
        topic = msg.topic
        try:
            payload = json.loads(msg.payload.decode())
        except Exception:
            self.get_logger().warn(f'Payload MQTT tidak valid dari [{topic}]: {msg.payload.decode()}')
            return

        self.get_logger().info(f'MQTT pesan masuk [{topic}]: {payload}')

        command_topic = f"seano/{self.vehicle_code}/command"
        if topic == command_topic:
            command = payload.get("command", "").upper()
            self.get_logger().warn(f'Perintah diterima dari SeaPortal: {command}')

            if command == "RTL":
                self.get_logger().warn('Menjalankan RTL dari perintah SeaPortal...')
                self._set_rtl_mode()

            elif command == "ARM":
                self.get_logger().warn('Menjalankan ARM dari perintah SeaPortal...')
                self._arm_vehicle()

            elif command == "DISARM":
                self.get_logger().warn('Menjalankan DISARM dari perintah SeaPortal...')
                self._disarm_vehicle()

            elif command == "FORCE_ARM":
                self.get_logger().warn('Menjalankan FORCE_ARM dari perintah SeaPortal...')
                self._arm_vehicle()

            elif command == "FORCE_DISARM":
                self.get_logger().warn('Menjalankan FORCE_DISARM dari perintah SeaPortal...')
                self._disarm_vehicle()

            elif command in ("AUTO", "MANUAL", "HOLD", "LOITER"):
                self.get_logger().warn(f'Mengubah mode ke {command} dari perintah SeaPortal...')
                try:
                    mode_mapping = self.master.mode_mapping()
                    if mode_mapping and command in mode_mapping:
                        self.master.set_mode(mode_mapping[command])
                        self.get_logger().info(f'Mode berhasil diubah ke {command}.')
                    else:
                        self.get_logger().error(f'Mode {command} tidak tersedia di flight controller.')
                except Exception as e:
                    self.get_logger().error(f'Gagal mengubah mode ke {command}: {e}')

            else:
                self.get_logger().warn(f'Perintah tidak dikenali: {command}')

    def _publish_mqtt(self, sub_topic, payload_dict, qos=1):
        topic = f"seano/{self.vehicle_code}/{sub_topic}"
        try:
            payload_str = json.dumps(payload_dict)
            self.mqtt_client.publish(topic, payload_str, qos=qos)
        except Exception as e:
            self.get_logger().warn(f'Gagal publish MQTT [{topic}]: {e}')

    def _build_alert_payload(self, message, lat, lon, severity="warning"):
        """Membuat payload alert sesuai format SeaPortal."""
        return {
            "vehicle_code": self.vehicle_code,
            "message": message,
            "severity": severity,
            "source": "USV",
            "latitude": lat if lat is not None else 0.0,
            "longitude": lon if lon is not None else 0.0,
        }

    def _publish_status(self, status: str):
        """Publish status online/offline ke seano/{vehicle_code}/status."""
        import datetime
        payload = {
            "vehicle_code": self.vehicle_code,
            "status": status,
            "timestamp": datetime.datetime.utcnow().strftime("%Y-%m-%dT%H:%M:%SZ")
        }
        self._publish_mqtt("status", payload)

    # -------------------------------------------------------------------------
    # DATA STREAMS & MISSION DOWNLOAD
    # -------------------------------------------------------------------------
    def _request_data_streams(self):
        try:
            target_sys = self.master.target_system if self.master.target_system != 0 else 1
            target_comp = self.master.target_component if self.master.target_component != 0 else 1

            # EXTRA1: Roll, Pitch, Yaw (ATTITUDE)
            self.master.mav.request_data_stream_send(
                target_sys, target_comp,
                mavutil.mavlink.MAV_DATA_STREAM_EXTRA1,
                self.stream_rate_hz, 1
            )
            # RAW_SENSORS: IMU / Z-Acceleration
            self.master.mav.request_data_stream_send(
                target_sys, target_comp,
                mavutil.mavlink.MAV_DATA_STREAM_RAW_SENSORS,
                self.stream_rate_hz, 1
            )
            # POSITION: GPS (tetap diminta untuk MISSION_CURRENT dll, GPS dibaca dari MAVROS)
            self.master.mav.request_data_stream_send(
                target_sys, target_comp,
                mavutil.mavlink.MAV_DATA_STREAM_POSITION,
                self.stream_rate_hz, 1
            )
            # EXTRA2: VFR_HUD (speed, altitude, heading)
            self.master.mav.request_data_stream_send(
                target_sys, target_comp,
                mavutil.mavlink.MAV_DATA_STREAM_EXTRA2,
                self.stream_rate_hz, 1
            )
            self.get_logger().info('Berhasil meminta data stream (IMU & Posisi) ke Flight Controller.')
        except Exception as exc:
            self.get_logger().warn(f'Gagal meminta data streams: {exc}')

    def _download_mission(self):
        self.get_logger().info('Mengunduh data misi (waypoints)...')
        try:
            self.master.mav.mission_request_list_send(
                self.master.target_system, self.master.target_component
            )
            msg = self.master.recv_match(type='MISSION_COUNT', blocking=True, timeout=5.0)

            if msg:
                count = msg.count
                for i in range(count):
                    self.master.mav.mission_request_int_send(
                        self.master.target_system, self.master.target_component, i
                    )
                    m = self.master.recv_match(type='MISSION_ITEM_INT', blocking=True, timeout=2.0)
                    if m and m.x != 0 and m.y != 0:
                        self.waypoints[m.seq] = (m.x / 1e7, m.y / 1e7)
                self.get_logger().info(f'Berhasil mengunduh {len(self.waypoints)} waypoints.')
            else:
                self.get_logger().warn('Tidak ada misi/waypoint di Flight Controller.')
        except Exception as e:
            self.get_logger().error(f'Gagal mengunduh misi: {e}')

    # -------------------------------------------------------------------------
    # READER LOOP — hanya non-GPS (HEARTBEAT, ATTITUDE, RAW_IMU, MISSION_CURRENT)
    # -------------------------------------------------------------------------
    def _reader_loop(self):
        while rclpy.ok():
            try:
                msg = self.master.recv_match(blocking=True, timeout=1.0)
                if msg is None:
                    continue

                mtype = msg.get_type()

                with self.lock:
                    # GPS tidak diambil dari sini lagi — pakai MAVROS subscriber
                    # Mode, armed, manual_input kini diambil dari /mavros/state callback
                    if mtype == 'MISSION_CURRENT':
                        self.current_wp_seq = msg.seq

                    elif mtype == 'ATTITUDE':
                        self.roll = msg.roll
                        self.pitch = msg.pitch
                        self.yaw = msg.yaw

                    elif mtype == 'VFR_HUD':
                        self.altitude = round(msg.alt, 2)
                        self.speed = round(msg.groundspeed, 2)
                        self.heading = round(msg.heading, 2)

                    elif mtype == 'RADIO_STATUS':
                        self.rssi = int(msg.rssi)

                    elif mtype == 'RAW_IMU':
                        self.current_zacc = msg.zacc

            except Exception as exc:
                self.get_logger().warn(f'MAVLink read error: {exc}')
                time.sleep(1.0)

    # -------------------------------------------------------------------------
    # MATH UTILITIES
    # -------------------------------------------------------------------------
    @staticmethod
    def _distance_meters(loc1, loc2):
        if loc1 is None or loc2 is None:
            return 0.0
        lat1, lon1 = loc1
        lat2, lon2 = loc2
        R = 6371000.0
        dlat = math.radians(lat2 - lat1)
        dlon = math.radians(lon2 - lon1)
        a = (
            math.sin(dlat / 2.0) ** 2
            + math.cos(math.radians(lat1))
            * math.cos(math.radians(lat2))
            * math.sin(dlon / 2.0) ** 2
        )
        c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))
        return R * c

    @staticmethod
    def _get_bearing(loc1, loc2):
        lat1, lon1 = loc1
        lat2, lon2 = loc2
        dlon = math.radians(lon2 - lon1)
        lat1 = math.radians(lat1)
        lat2 = math.radians(lat2)
        y = math.sin(dlon) * math.cos(lat2)
        x = (
            math.cos(lat1) * math.sin(lat2)
            - math.sin(lat1) * math.cos(lat2) * math.cos(dlon)
        )
        bearing = math.atan2(y, x)
        return (math.degrees(bearing) + 360) % 360

    @classmethod
    def _get_xte(cls, loc_prev, loc_next, loc_current):
        R = 6371000.0
        dist_AP = cls._distance_meters(loc_prev, loc_current)
        if dist_AP == 0:
            return 0.0
        bearing_AB = math.radians(cls._get_bearing(loc_prev, loc_next))
        bearing_AP = math.radians(cls._get_bearing(loc_prev, loc_current))
        xte = math.asin(math.sin(dist_AP / R) * math.sin(bearing_AP - bearing_AB)) * R
        return abs(xte)

    # -------------------------------------------------------------------------
    # VEHICLE COMMANDS
    # -------------------------------------------------------------------------
    def _arm_vehicle(self):
        try:
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0, 1, 0, 0, 0, 0, 0, 0
            )
            self.get_logger().info('ACTION: Perintah ARM dikirim!')
            time.sleep(1.0)
        except Exception as exc:
            self.get_logger().error(f'Gagal melakukan ARM: {exc}')

    def _disarm_vehicle(self):
        try:
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0, 0, 0, 0, 0, 0, 0, 0
            )
            self.get_logger().warn('ACTION: Perintah DISARM dikirim!')
            time.sleep(1.0)
        except Exception as exc:
            self.get_logger().error(f'Gagal melakukan DISARM: {exc}')

    def _set_rtl_mode(self):
        try:
            if not self.is_armed:
                self.get_logger().warn('ACTION: Kapal tidak ARM, mencoba ARM sebelum RTL...')
                self._arm_vehicle()
                time.sleep(1.0)
                if not self.is_armed:
                    self.get_logger().error('Gagal ARM sebelum RTL — RTL dibatalkan.')
                    return False

            mode_mapping = self.master.mode_mapping()
            if not mode_mapping or 'RTL' not in mode_mapping:
                self.get_logger().error('Mode RTL tidak tersedia di mode mapping')
                return False

            rtl_mode_id = mode_mapping['RTL']
            self.master.set_mode(rtl_mode_id)
            self.get_logger().warn('ACTION: Perintah RTL dikirim ke Flight Controller!')
            return True
        except Exception as exc:
            self.get_logger().error(f'Gagal mengubah ke mode RTL: {exc}')
            return False

    # -------------------------------------------------------------------------
    # MAIN LOOP
    # -------------------------------------------------------------------------
    def _main_loop(self):
        with self.lock:
            lat = self.lat
            lon = self.lon
            gps_fix = self.gps_fix
            mode = self.mode_name
            current_wp_seq = self.current_wp_seq
            roll = self.roll
            pitch = self.pitch
            yaw = self.yaw
            current_zacc = self.current_zacc
            is_armed = self.is_armed
            is_manual_input = self.is_manual_input
            altitude = self.altitude
            speed = self.speed
            heading = self.heading
            rssi = self.rssi

        # --- PROTEKSI ERROR SENSOR ---
        if not gps_fix or lat is None or lon is None:
            self.get_logger().info(f'Mode: {mode} | Menunggu GPS Fix dari MAVROS...')
            return

        current_loc = (lat, lon)

        # Inisiasi Home Location
        if self.home_loc is None:
            self.home_loc = current_loc
            self.get_logger().info(f'Home location terkunci di {lat:.7f}, {lon:.7f}')

        # --- 1. HITUNG JARAK ---
        jarak_ke_home = self._distance_meters(self.home_loc, current_loc)

        current_xte = 0.0
        if mode == 'AUTO':
            total_wp = len(self.waypoints)
            if 0 < current_wp_seq < total_wp:
                loc_next = self.waypoints.get(current_wp_seq)
                loc_prev = (
                    self.home_loc
                    if current_wp_seq == 1
                    else self.waypoints.get(current_wp_seq - 1)
                )
                if loc_next and loc_prev:
                    current_xte = self._get_xte(loc_prev, loc_next, current_loc)

        # --- 2. PUBLISH TELEMETRI ---
        roll_deg = round(math.degrees(roll), 2) if roll is not None else 0.0
        pitch_deg = round(math.degrees(pitch), 2) if pitch is not None else 0.0
        yaw_deg = round(math.degrees(yaw), 2) if yaw is not None else 0.0

        telemetry_data = {
            "vehicle_code": self.vehicle_code,
            "latitude": lat,
            "longitude": lon,
            "altitude": altitude,
            "heading": heading,
            "speed": speed,
            "mode": mode,
            "armed": is_armed,
            "gps_ok": gps_fix,
            "rssi": rssi,
            "roll": roll_deg,
            "pitch": pitch_deg,
            "yaw": yaw_deg,
            "system_status": "OK"
        }
        self._publish_mqtt("telemetry", telemetry_data)
        self.get_logger().info(
            f'Send Web -> Dist: {jarak_ke_home:.1f}m | XTE: {current_xte:.1f}m'
        )

        # --- SKIP ANTI-THEFT JIKA MODE MANUAL ---
        # Mode MANUAL = operator sedang kontrol, bukan pencurian
        SAFE_MODES = ['MANUAL', 'GUIDED', 'LOITER', 'HOLD', 'RTL', 'SMART_RTL']
        if mode in SAFE_MODES:
            self.get_logger().info(f'Mode: {mode} | Anti-theft standby (operator in control)')
            # Reset semua alarm supaya tidak langsung trigger saat balik ke AUTO
            self.tilt_start_time = None
            self._geofence_alarm_active = False
            self.xte_violation_count = 0
            return

        # === ANTI-THEFT AKTIF (hanya saat mode AUTO) ===

        # --- 3. LOGIKA KEMIRINGAN (TILT) ---
        current_tilt_rad = max(abs(roll), abs(pitch))
        current_tilt_deg = math.degrees(current_tilt_rad)

        if current_tilt_rad > self.tilt_limit_rad:
            if self.tilt_start_time is None:
                self.tilt_start_time = time.time()
                self.get_logger().warn(f'WARNING: Kapal miring {current_tilt_deg:.1f}°! Memulai timer...')
            else:
                tilt_duration = time.time() - self.tilt_start_time
                if tilt_duration >= self.tilt_time_limit_sec:
                    self.get_logger().error(f'!!! ALARM: PELANGGARAN KEMIRINGAN ({current_tilt_deg:.1f}°) !!!')
                    self._publish_mqtt("antitheft/alert", self._build_alert_payload(
                        message=f"Kapal miring melebihi batas aman! ({current_tilt_deg:.1f}°)",
                        lat=lat, lon=lon, severity="warning"
                    ))
        else:
            if self.tilt_start_time is not None:
                self.tilt_start_time = None

        # --- 4. LOGIKA GEOFENCE ---
        # Hanya aktif di AUTO mode (mode lain sudah di-skip di atas)
        AUTONOMOUS_MODES = ['AUTO', 'RTL', 'SMART_RTL']

        if jarak_ke_home > self.home_geofence_limit:
            now = time.time()
            cooldown_expired = (now - self._geofence_alarm_start) > 15.0
            if not self._geofence_alarm_active or cooldown_expired:
                self._geofence_alarm_active = True
                self._geofence_alarm_start = now
                self.get_logger().warn(f'GEOFENCE BREACH: Kapal melewati batas {batas_geofence}m!')
                self._publish_mqtt("antitheft/alert", self._build_alert_payload(
                    message=f"Unauthorized movement detected (Jarak: {jarak_ke_home:.1f}m dari home)",
                    lat=lat, lon=lon, severity="warning"
                ))
                self._set_rtl_mode()
        else:
            self._geofence_alarm_active = False

        # --- 5. LOGIKA NAVIGASI MODE AUTO ---
        if mode == 'AUTO':
            max_seq = max(self.waypoints.keys(), default=0)
            if 0 < current_wp_seq <= max_seq:
                loc_next = self.waypoints.get(current_wp_seq)
                loc_prev = (
                    self.home_loc
                    if current_wp_seq == 1
                    else self.waypoints.get(current_wp_seq - 1)
                )
                if loc_next and loc_prev:
                    dist_to_prev = self._distance_meters(loc_prev, current_loc)
                    if dist_to_prev < self.turn_radius_tolerance:
                        self.get_logger().info(
                            f'Mode: AUTO | Menuju WP {current_wp_seq} | Manuver belok...'
                        )
                        self.xte_violation_count = 0
                    else:
                        if current_xte > self.xte_limit:
                            self.xte_violation_count += 1
                            if self.xte_violation_count >= self.alarm_delay:
                                self.get_logger().error(
                                    f'!!! ALARM: KAPAL KELUAR JALUR (XTE {current_xte:.1f}m) !!!'
                                )
                                self._publish_mqtt("antitheft/alert", self._build_alert_payload(
                                    message=f"Unauthorized movement detected - Kapal melenceng dari jalur misi (XTE: {current_xte:.1f}m)",
                                    lat=lat, lon=lon, severity="warning"
                                ))
                                self._set_rtl_mode()
                        else:
                            self.xte_violation_count = 0
            else:
                self.get_logger().info('Mode: AUTO | Misi Selesai.')

        elif mode in ['RTL', 'SMART_RTL']:
            self.get_logger().info(
                f'Mode: {mode} | Pulang ke Home | Jarak sisa: {jarak_ke_home:.1f}m'
            )
        else:
            self.get_logger().info(
                f'Mode: {mode} | Standby | Jarak ke Home: {jarak_ke_home:.1f}m'
            )

        # --- 6. LOGIKA KAPAL DIANGKAT (LIFT) ---
        if current_zacc is not None:
            if self.baseline_zacc is None:
                self.baseline_zacc = current_zacc
            else:
                z_delta = abs(current_zacc - self.baseline_zacc)
                if z_delta > self.pickup_threshold_mg:
                    self.get_logger().error(
                        f'!!! ALARM: KAPAL TERDETEKSI DIANGKAT (Spike: {z_delta} mG) !!!'
                    )
                    self._publish_mqtt("antitheft/alert", self._build_alert_payload(
                        message=f"Unauthorized movement detected - Kapal diangkat secara vertikal (Spike: {int(z_delta)} mG)",
                        lat=lat, lon=lon, severity="warning"
                    ))
                    self._lift_cooldown_active = True
                    self._lift_cooldown_start = time.time()

        if self._lift_cooldown_active:
            if time.time() - self._lift_cooldown_start > 5.0:
                self.baseline_zacc = current_zacc
                self._lift_cooldown_active = False

    # -------------------------------------------------------------------------
    # CLEANUP
    # -------------------------------------------------------------------------
    def destroy_node(self):
        try:
            self._publish_status("offline")
            time.sleep(0.5)  # beri waktu pesan terkirim sebelum disconnect
            self.mqtt_client.loop_stop()
            self.mqtt_client.disconnect()
            self.get_logger().info('Koneksi MQTT diputus.')
        except Exception:
            pass
        try:
            if self.master is not None:
                self.master.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = AntiTheftNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()