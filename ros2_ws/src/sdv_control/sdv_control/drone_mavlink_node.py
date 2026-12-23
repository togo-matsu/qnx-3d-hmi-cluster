import os
os.environ["MAVLINK20"] = "1"

import glob
import json
import shutil
import math
import struct
import threading
import time
from pymavlink import mavutil

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from sensor_msgs.msg import BatteryState, Imu, Range
from std_msgs.msg import Bool, Float32, String

ARDUPILOT_MODES = {
    "STABILIZE": 0,
    "ALT_HOLD": 2,
    "AUTO": 3,
    "GUIDED": 4,
    "LOITER": 5,
    "RTL": 6,
    "LAND": 9,
}
MODE_NAMES = {v: k for k, v in ARDUPILOT_MODES.items()}


def euler_to_quat(roll: float, pitch: float, yaw: float):
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)
    w = cr * cp * cy + sr * sp * sy
    x = sr * cp * cy - cr * sp * sy
    y = cr * sp * cy + sr * cp * sy
    z = cr * cp * sy - sr * sp * cy
    return x, y, z, w


class DroneMavlinkNode(Node):
    def __init__(self):
        super().__init__("drone_mavlink_node")
        self.declare_parameter("udp_port", 14550)
        self.port = int(self.get_parameter("udp_port").value)

        self.pub_imu = self.create_publisher(Imu, "/drone/imu", 10)
        self.pub_range = self.create_publisher(Range, "/drone/rangefinder", 10)
        self.pub_flow = self.create_publisher(TwistStamped, "/drone/optical_flow", 10)
        self.pub_bat = self.create_publisher(BatteryState, "/drone/battery", 10)
        self.pub_state = self.create_publisher(String, "/drone/state", 10)
        self.pub_status = self.create_publisher(String, "/drone/status_text", 10)

        self.create_subscription(Bool, "/drone/cmd_arm", self.on_arm, 10)
        self.create_subscription(String, "/drone/cmd_mode", self.on_mode, 10)
        self.create_subscription(Float32, "/drone/cmd_takeoff", self.on_takeoff, 10)
        self.create_subscription(Twist, "/drone/cmd_vel", self.on_vel, 10)
        self.create_subscription(Bool, "/drone/estop", self.on_estop, 10)
        self.create_subscription(Bool, "/drone/force_disarm", self.on_force_disarm, 10)
        self.create_subscription(Bool, "/drone/cmd_throw", self.on_throw, 10)
        self.create_subscription(Bool, "/drone/cmd_catch", self.on_catch, 10)

        self.mav_lock = threading.Lock()
        self.mav = mavutil.mavlink_connection(
            f"udpin:0.0.0.0:{self.port}", source_system=255, source_component=190
        )
        self._tlog_fp = None
        _orig_recv = self.mav.recv_match
        def _logged_recv_match(*args, **kwargs):
            m_obj = _orig_recv(*args, **kwargs)
            if m_obj is not None and m_obj.get_type() != "BAD_DATA" and self._tlog_fp is not None:
                try:
                    self._tlog_fp.write(struct.pack(">Q", int(time.time() * 1e6)) + m_obj.get_msgbuf())
                except Exception:
                    pass
                try:
                    self._update_diag_state(m_obj)
                except Exception:
                    pass
            return m_obj
        self.mav.recv_match = _logged_recv_match
        self.connected = False
        self.origin_sent = False
        self.ekf_pos_ok = False
        self._takeoff_abort = False
        self._guided_hold_active = False
        self._soft_land_busy = False
        self._soft_land_abort = False
        self.ekf_seen = False
        self.target_sys = 1
        self.target_comp = 1

        self.state = {
            "connected": False,
            "armed": False,
            "mode": "UNKNOWN",
            "voltage_v": 0.0,
            "battery_pct": -1,
            "range_m": -1.0,
            "alt": 0.0,
            "flow_vx": 0.0,
            "flow_vy": 0.0,
            "flow_quality": 0,
            "roll_deg": 0.0,
            "pitch_deg": 0.0,
            "yaw_deg": 0.0,
        }

        self.running = True
        self.rx_thread = threading.Thread(target=self.rx_loop, daemon=True)
        self.rx_thread.start()

        log_dir = os.path.expanduser(f"~/flight_logs/flight_{time.strftime('%Y%m%d_%H%M%S')}")
        os.makedirs(log_dir, exist_ok=True)
        # 直近5フライト分のみ保持し、古いフライトログフォルダを自動削除
        old_dirs = sorted(
            d for d in glob.glob(os.path.expanduser("~/flight_logs/flight_*"))
            if os.path.isdir(d)
        )[:-5]
        for old_d in old_dirs:
            shutil.rmtree(old_d, ignore_errors=True)
        self.flight_log_dir = log_dir
        self._tlog_fp = open(os.path.join(log_dir, "flight.tlog"), "wb", buffering=0)
        self._csv_fp = open(os.path.join(log_dir, "telemetry.csv"), "w", buffering=1)
        self._csv_fp.write("ts,mode,armed,bat_v,alt_m,range_m,roll_deg,pitch_deg,yaw_deg,flow_vx,flow_vy,flow_q,ekf_ok\n")
        self.create_timer(0.05, self._write_telemetry_csv)
        self.create_timer(0.25, self.on_timer_4hz)
        self.get_logger().info(f"Drone MAVLink ROS 2 Node listening on UDP :{self.port} (MAVLink2)")

    def _emit_status(self, text: str):
        self.get_logger().info(f"[STATUS] {text}")
        st = String()
        st.data = text
        self.pub_status.publish(st)

    def send_ekf_origin(self):
        # 非GPS(OpticalFlow+ToF)環境でGUIDEDモードを有効化するための仮原点(緯度35.0, 経度138.0, 高度0m)
        with self.mav_lock:
            if not getattr(self.mav, "clients", None):
                return
            self.mav.mav.set_gps_global_origin_send(
                self.target_sys,
                350000000,
                1380000000,
                10000,
            )
        self.get_logger().info("Sent SET_GPS_GLOBAL_ORIGIN for non-GPS EKF3")

    def request_streams(self):
        # 115200bps帯域に収まるレートで必要メッセージのみ1回要求
        intervals = [
            (32, 500000),   # LOCAL_POSITION_NED 5Hz
            (74, 500000),   # VFR_HUD 5Hz
            (85, 500000),   # POSITION_TARGET_LOCAL_NED 5Hz
            (36, 500000),   # SERVO_OUTPUT_RAW 5Hz
            (193, 100000),  # EKF_STATUS_REPORT 2Hz
            (1, 500000),    # SYS_STATUS: 2Hz
            (30, 100000),   # ATTITUDE: 10Hz
            (100, 100000),  # OPTICAL_FLOW: 10Hz
            (132, 100000),  # DISTANCE_SENSOR: 10Hz
            (173, 100000),  # RANGEFINDER: 10Hz
        ]
        with self.mav_lock:
            for msg_id, us in intervals:
                self.mav.mav.command_long_send(
                    self.target_sys,
                    self.target_comp,
                    mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                    0,
                    float(msg_id),
                    float(us),
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                    0.0,
                )

    def _update_diag_state(self, msg):
        mt = msg.get_type()
        if mt == 'LOCAL_POSITION_NED':
            self.state['ekf_alt_m'] = -float(msg.z)
            self.state['ekf_vz'] = -float(msg.vz)
        elif mt == 'VFR_HUD':
            self.state['thr_pct'] = int(msg.throttle)
            self.state['hud_alt_m'] = float(msg.alt)
            self.state['climb_mps'] = float(msg.climb)
        elif mt == 'POSITION_TARGET_LOCAL_NED':
            self.state['tgt_alt_m'] = -float(msg.z)
            self.state['tgt_vz'] = -float(msg.vz)
        elif mt == 'SERVO_OUTPUT_RAW':
            self.state['m1'] = int(msg.servo1_raw)
            self.state['m2'] = int(msg.servo2_raw)
            self.state['m3'] = int(msg.servo3_raw)
            self.state['m4'] = int(msg.servo4_raw)

    def _write_diag_csv(self):
        try:
            if not hasattr(self, '_diag_fp') and hasattr(self, 'flight_log_dir'):
                self._diag_fp = open(os.path.join(self.flight_log_dir, 'diag.csv'), 'w', buffering=1)
                self._diag_fp.write('ts,mode,armed,bat_v,range_m,ekf_alt_m,ekf_vz,hud_alt_m,tgt_alt_m,tgt_vz,thr_pct,m1,m2,m3,m4,roll_deg,pitch_deg,flow_vx,flow_vy,flow_q,ekf_ok\n')
            if hasattr(self, '_diag_fp'):
                s = self.state
                self._diag_fp.write(
                    f"{time.time():.3f},{s.get('mode','')},{int(bool(s.get('armed',False)))},"
                    f"{s.get('voltage_v',0.0):.2f},{s.get('range_m',-1.0):.3f},"
                    f"{s.get('ekf_alt_m',0.0):.3f},{s.get('ekf_vz',0.0):.3f},"
                    f"{s.get('hud_alt_m',0.0):.3f},{s.get('tgt_alt_m',0.0):.3f},"
                    f"{s.get('tgt_vz',0.0):.3f},{s.get('thr_pct',0)},"
                    f"{s.get('m1',0)},{s.get('m2',0)},{s.get('m3',0)},{s.get('m4',0)},"
                    f"{s.get('roll_deg',0.0):.2f},{s.get('pitch_deg',0.0):.2f},"
                    f"{s.get('flow_vx',0.0):.3f},{s.get('flow_vy',0.0):.3f},"
                    f"{s.get('flow_quality',0)},{int(bool(self.ekf_pos_ok))}\n"
                )
        except Exception:
            pass

    def _write_telemetry_csv(self):
        self._write_diag_csv()
        try:
            s = self.state
            if s.get("armed") and getattr(self, "mav", None):
                r_deg = abs(float(s.get("roll_deg", 0.0)))
                p_deg = abs(float(s.get("pitch_deg", 0.0)))
                rng_m = float(s.get("range_m", 0.0))
                ekf_m = float(s.get("ekf_alt", 0.0))
                ekf_rel = ekf_m - float(getattr(self, "_ekf_alt_zero", 0.0))
                # 転倒(>35度)のみ緊急モーター停止
                tilt_kill_deg = 65.0 if time.time() < getattr(self, "_throw_grace_until", 0.0) else 35.0
                if (r_deg > tilt_kill_deg or p_deg > tilt_kill_deg) and (time.time() - getattr(self, "_last_kill_t", 0.0) > 0.15):
                    self._last_kill_t = time.time()
                    self._takeoff_abort = True
                    self._guided_hold_active = False
                    self._send_rc_override(0, 0, 0, 0)
                    self._send_arm(False, force=True)
                    self._emit_status(f"EMERGENCY DISARM (TILT): R={r_deg:.1f} P={p_deg:.1f}")
                # 高度超過(>1.80m)は空中カットせず安全な LAND へ移行
                elif (rng_m > 1.80 or ekf_rel > 1.80) and s.get("mode") != "LAND" and (time.time() - getattr(self, "_last_ceil_t", 0.0) > 1.0):
                    self._last_ceil_t = time.time()
                    self._takeoff_abort = True
                    self._guided_hold_active = False
                    self._send_mode("LAND", raw=True)
                    self._emit_status(f"CEILING GUARD (1.80m) -> LAND (rng={rng_m:.2f}m ekf={ekf_m:.2f}m)")
            elif not s.get("armed"):
                self._last_kill_t = 0.0
                self._ekf_alt_zero = float(s.get("ekf_alt", 0.0))
            self._csv_fp.write(
                f"{time.time():.3f},{s.get('mode','')},{int(bool(s.get('armed',False)))},"
                f"{s.get('voltage_v',0.0):.2f},{s.get('alt',0.0):.3f},{s.get('range_m',-1.0):.3f},"
                f"{s.get('roll_deg',0.0):.2f},{s.get('pitch_deg',0.0):.2f},{s.get('yaw_deg',0.0):.2f},"
                f"{s.get('flow_vx',0.0):.3f},{s.get('flow_vy',0.0):.3f},{s.get('flow_quality',0)},"
                f"{int(bool(self.ekf_pos_ok))}\n"
            )
        except Exception:
            pass

    def on_timer_4hz(self):
        with self.mav_lock:
            if getattr(self.mav, "clients", None):
                self.mav.mav.heartbeat_send(
                    mavutil.mavlink.MAV_TYPE_GCS,
                    mavutil.mavlink.MAV_AUTOPILOT_INVALID,
                    0,
                    0,
                    mavutil.mavlink.MAV_STATE_ACTIVE,
                )
        if getattr(self, "_guided_hold_active", False) and self.state.get("armed") and self.state.get("mode") == "GUIDED":
            with self.mav_lock:
                if getattr(self.mav, "clients", None):
                    self.mav.mav.set_position_target_local_ned_send(
                        0, self.target_sys, self.target_comp,
                        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
                        0b0000111111000111,
                        0.0, 0.0, 0.0,
                        0.0, 0.0, 0.0,
                        0.0, 0.0, 0.0, 0.0, 0.0,
                    )
        msg = String()
        msg.data = json.dumps(self.state)
        self.pub_state.publish(msg)

    def _soft_land_sequence(self):
        if getattr(self, '_soft_land_busy', False):
            return
        self._soft_land_busy = True
        self._soft_land_abort = False
        self._guided_hold_active = False
        try:
            # Stage 1: GUIDEDで水平ブレーキ (0.4s)
            self._emit_status('Soft Land 1/3: GUIDED brake')
            for _ in range(4):
                if self._soft_land_abort or not self.state.get('armed') or self.state.get('mode') != 'GUIDED':
                    return
                with self.mav_lock:
                    self.mav.mav.set_position_target_local_ned_send(
                        0, self.target_sys, self.target_comp,
                        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
                        0b0000111111000111,
                        0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                        0.0, 0.0, 0.0, 0.0, 0.0,
                    )
                time.sleep(0.1)
            # Stage 2: 0.22m まで GUIDED 位置ロックで垂直降下（低空フローぼやけ回避）
            self._emit_status('Soft Land 2/3: GUIDED descent to 0.22m')
            t_end = time.time() + 8.0
            while time.time() < t_end:
                if self._soft_land_abort or not self.state.get('armed') or self.state.get('mode') != 'GUIDED':
                    return
                rng = float(self.state.get('range_m', 0.0))
                has_ts = hasattr(self, '_last_valid_rng_ts')
                rng_fresh = (time.time() - getattr(self, '_last_valid_rng_ts', 0.0) < 0.35) if has_ts else True
                if rng_fresh and (0.008 <= rng <= 0.22):
                    break
                vz_cmd = 0.15 if (rng_fresh and rng <= 0.32) else 0.20
                with self.mav_lock:
                    self.mav.mav.set_position_target_local_ned_send(
                        0, self.target_sys, self.target_comp,
                        mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
                        0b0000111111000111,
                        0.0, 0.0, 0.0, 0.0, 0.0, vz_cmd,
                        0.0, 0.0, 0.0, 0.0, 0.0,
                    )
                time.sleep(0.05)
            # Stage 3: 残り数cmを ALT_HOLD(水平維持のみ) で接地し 0.04s 判定で即 DISARM
            self._emit_status('Soft Land 3/3: level ALT_HOLD touchdown -> instant DISARM')
            rc_trim = int(getattr(self, '_cached_rc_trim', 1500))
            self._send_mode('ALT_HOLD', raw=True)
            touch_hits = 0
            t_td = time.time() + 2.5
            while time.time() < t_td:
                if self._soft_land_abort or not self.state.get('armed'):
                    self._send_rc_override(0, 0, 0, 0)
                    return
                rng = float(self.state.get('range_m', 0.0))
                r_now = abs(float(self.state.get('roll_deg', 0.0)))
                p_now = abs(float(self.state.get('pitch_deg', 0.0)))
                has_ts = hasattr(self, '_last_valid_rng_ts')
                rng_fresh = (time.time() - getattr(self, '_last_valid_rng_ts', 0.0) < 0.35) if has_ts else True
                # 接地 (<=0.060m) または 接地直前(<=0.13m)での 8度超傾きを検知したら即モーター停止
                if rng_fresh and ((0.008 <= rng <= 0.060) or (rng <= 0.13 and (r_now > 8.0 or p_now > 8.0))):
                    touch_hits += 1
                    if touch_hits >= 2:
                        self._send_rc_override(0, 0, 0, 0)
                        for _ in range(4):
                            self._send_arm(False, force=True)
                            time.sleep(0.05)
                        self._emit_status(f'Soft Land COMPLETE: DISARM at rng={rng:.2f}m P={p_now:.1f}deg')
                        return
                else:
                    touch_hits = 0
                self._send_rc_override(1500, 1500, max(1100, rc_trim - 200), 1500)
                time.sleep(0.04)
            self._send_rc_override(0, 0, 0, 0)
            if not self._soft_land_abort and self.state.get('armed'):
                self._send_mode('LAND', raw=True)
        finally:
            self._soft_land_busy = False

    def _send_mode(self, mode_str: str, raw: bool = False):
        if mode_str == 'LAND' and hasattr(self, '_set_lua_flags'):
            self._set_lua_flags(0, 0)
        if mode_str == 'LAND' and not raw:
            if getattr(self, '_soft_land_busy', False):
                self._soft_land_abort = True
            elif (self.state.get('armed') and self.state.get('mode') == 'GUIDED'
                  and not getattr(self, '_takeoff_busy', False)
                  and float(self.state.get('range_m', 0.0)) > 0.22):
                threading.Thread(target=self._soft_land_sequence, daemon=True).start()
                return
        if mode_str != 'GUIDED':
            self._guided_hold_active = False
        if mode_str == 'LAND':
            self._takeoff_abort = True
        mode_id = ARDUPILOT_MODES[mode_str]
        with self.mav_lock:
            self.mav.mav.set_mode_send(
                self.target_sys,
                mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
                mode_id,
            )

    def _abort_takeoff_hook(self):
        self._takeoff_abort = True

    def _send_arm(self, arm: bool, force: bool = False):
        if not arm or force:
            self._takeoff_abort = True
            self._guided_hold_active = False
            self._soft_land_abort = True
        arm_val = 1.0 if arm else 0.0
        magic = 21196.0 if force else 0.0
        with self.mav_lock:
            self.mav.mav.command_long_send(
                self.target_sys,
                self.target_comp,
                mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
                0,
                arm_val,
                magic,
                0,
                0,
                0,
                0,
                0,
            )

    def on_arm(self, msg: Bool):
        self._send_arm(bool(msg.data), force=False)
        self.get_logger().info(f"Sent ARM command: {msg.data}")

    def on_mode(self, msg: String):
        mode_str = msg.data.strip().upper()
        if mode_str not in ARDUPILOT_MODES:
            self.get_logger().warn(f"Unknown mode: {mode_str}")
            return
        self._send_mode(mode_str)
        self.get_logger().info(f"Sent MODE command: {mode_str}")

    def on_takeoff(self, msg: Float32):
        target_alt = max(0.35, min(1.20, float(msg.data) if msg.data > 0.0 else 0.85))
        threading.Thread(target=self._takeoff_sequence, args=(target_alt,), daemon=True).start()

    def _send_rc_override(self, ch1: int, ch2: int, ch3: int, ch4: int):
        with self.mav_lock:
            self.mav.mav.rc_channels_override_send(
                self.target_sys, self.target_comp,
                int(ch1), int(ch2), int(ch3), int(ch4), 0, 0, 0, 0,
            )

    def _sync_rc_params(self):
        vals = {"RC3_MIN": 1000, "RC3_TRIM": 1500, "RC3_MAX": 2000}
        with self.mav_lock:
            gcs_id = float(getattr(self.mav, "source_system", 255))
            self.mav.mav.param_set_send(
                self.target_sys, self.target_comp, b"SYSID_MYGCS", gcs_id,
                mavutil.mavlink.MAV_PARAM_TYPE_INT16,
            )
            for k in vals:
                self.mav.mav.param_request_read_send(self.target_sys, self.target_comp, k.encode(), -1)
        time.sleep(0.25)
        return vals

    def _takeoff_sequence(self, target_alt: float):
        if getattr(self, "_takeoff_busy", False):
            return
        self._takeoff_busy = True
        target_alt = min(float(target_alt), 1.20)
        self._takeoff_abort = False
        if not self.state.get('armed'):
            for _ in range(5):
                if self.state.get('armed'):
                    break
                self._send_arm(True)
                time.sleep(0.2)
        rc = self._sync_rc_params()
        rc_min, rc_trim, rc_max = rc["RC3_MIN"], rc["RC3_TRIM"], rc["RC3_MAX"]
        self._cached_rc_trim = int(rc_trim)
        try:
            self._emit_status(f"Takeoff Stage1: climb -> GUIDED hover ({target_alt:.2f}m)")
            for _ in range(15):
                if self._takeoff_abort:
                    return
                if self.state.get('mode') == 'ALT_HOLD':
                    break
                self._send_mode('ALT_HOLD', raw=True)
                time.sleep(0.15)
            if self.state.get('mode') != 'ALT_HOLD':
                self._send_arm(False, force=True)
                self._emit_status(f"Takeoff aborted: ALT_HOLD timeout (mode={self.state.get('mode')})")
                return
            base_alt = max(0.0, float(self.state.get('range_m', 0.0)))
            climb_start = time.time()
            reached_alt = False
            liftoff_t = None
            while time.time() - climb_start < 8.0:
                if self._takeoff_abort or not self.state["armed"]:
                    self._send_rc_override(0, 0, 0, 0)
                    return

                cur_alt = max(0.0, float(self.state.get("range_m", 0.0)))
                if cur_alt > 1.30:
                    self._send_rc_override(0, 0, 0, 0)
                    self._send_mode("LAND")
                    self._emit_status(f"Safety LAND: ceiling reached ({cur_alt:.2f}m)")
                    return

                if cur_alt >= min(0.22, target_alt - 0.18):
                    reached_alt = True
                    break

                elapsed = time.time() - climb_start
                # 最初の1.2秒でホバー基準へ滑らかに上げ、その後 +220 (~25cm/s) でゆっくり上昇
                # 異常傾斜(25度超)を検知したら反転前に即座にモーター停止
                if cur_alt > (base_alt + 0.04) and liftoff_t is None:
                    liftoff_t = time.time()
                if liftoff_t is not None and cur_alt < (base_alt + 0.18) and (time.time() - liftoff_t) > 2.8:
                    self._send_rc_override(0, 0, 0, 0)
                    self._send_arm(False, force=True)
                    self._emit_status(f"Safety DISARM: ground-effect stall (rng={cur_alt:.2f}m)")
                    return
                tilt_lim = 15.0 if cur_alt < 0.25 else 25.0
                if abs(float(self.state.get("roll_deg", 0.0))) > tilt_lim or abs(float(self.state.get("pitch_deg", 0.0))) > tilt_lim:
                    self._send_rc_override(0, 0, 0, 0)
                    self._send_arm(False, force=True)
                    self._emit_status(f"Safety DISARM: excessive tilt (>{tilt_lim:.0f}deg) at {cur_alt:.2f}m")
                    return

                if cur_alt < (base_alt + 0.18):
                    ch3 = int(min(rc_max - 60, rc_trim + 320 + elapsed * 90))
                else:
                    ch3 = int(min(rc_max - 140, rc_trim + 165))

                self._send_rc_override(1500, 1500, ch3, 1500)
                time.sleep(0.05)

            # 4. 目標高度付近でホバー維持(rc_trim)しながら POS_H_REL=OK を最大1.5秒待機 -> GUIDED 切替
            brake_start = time.time()
            hover_wait_end = brake_start + 5.5
            switched_guided = False
            last_mode_try = 0.0
            while time.time() < hover_wait_end:
                if self._takeoff_abort or not self.state["armed"]:
                    self._send_rc_override(0, 0, 0, 0)
                    return

                cur_alt = max(0.0, float(self.state.get("range_m", 0.0)))
                if cur_alt > 1.30:
                    break

                if abs(float(self.state.get("roll_deg", 0.0))) > 25.0 or abs(float(self.state.get("pitch_deg", 0.0))) > 25.0:
                    self._send_rc_override(0, 0, 0, 0)
                    self._send_arm(False, force=True)
                    self._emit_status("Safety DISARM: excessive tilt during Stage2")
                    return

                if self.state.get("mode") == "GUIDED":
                    self._send_rc_override(0, 0, 0, 0)
                    switched_guided = True
                    self._emit_status(f"Takeoff Stage2: POS_H_REL OK -> GUIDED hover at {cur_alt:.2f}m!")
                    break

                self._send_rc_override(1500, 1500, rc_trim, 1500)
                now_t = time.time()
                if (self.ekf_pos_ok or (now_t - brake_start) > 2.2) and (now_t - last_mode_try) > 0.35:
                    last_mode_try = now_t
                    self._send_mode("GUIDED", raw=True)
                time.sleep(0.05)

            if not switched_guided:
                self._send_rc_override(0, 0, 0, 0)
                self._send_mode("LAND")
                reason = "POS_H_REL not locked (Q<50?)" if reached_alt else "climb timeout"
                self._emit_status(f"Safety LAND: {reason}")
            else:
                self._emit_status(f"Takeoff Stage3: GUIDED vertical climb -> {target_alt:.2f}m")
                for _ in range(10):
                    if self._takeoff_abort or not self.state.get("armed") or self.state.get("mode") != "GUIDED":
                        break
                    with self.mav_lock:
                        self.mav.mav.set_position_target_local_ned_send(
                            0, self.target_sys, self.target_comp,
                            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
                            0b0000111111000111,
                            0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                            0.0, 0.0, 0.0, 0.0, 0.0,
                        )
                    time.sleep(0.10)
                t_climb = time.time() + 7.5
                while time.time() < t_climb:
                    if self._takeoff_abort or not self.state.get("armed") or self.state.get("mode") != "GUIDED":
                        break
                    cur_alt = float(self.state.get("range_m", 0.0))
                    if cur_alt >= (target_alt - 0.05) or cur_alt > 1.25:
                        break
                    with self.mav_lock:
                        self.mav.mav.set_position_target_local_ned_send(
                            0, self.target_sys, self.target_comp,
                            mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
                            0b0000111111000111,
                            0.0, 0.0, 0.0, 0.0, 0.0, -0.32,
                            0.0, 0.0, 0.0, 0.0, 0.0,
                        )
                    time.sleep(0.08)
                if not self._takeoff_abort and self.state.get("armed") and self.state.get("mode") == "GUIDED":
                    for _ in range(3):
                        with self.mav_lock:
                            self.mav.mav.set_position_target_local_ned_send(
                                0, self.target_sys, self.target_comp,
                                mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
                                0b0000111111000111,
                                0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
                                0.0, 0.0, 0.0, 0.0, 0.0,
                            )
                        time.sleep(0.05)
                    self._guided_hold_active = True
                    self._emit_status(f"Takeoff Stage3 COMPLETE: hover at {float(self.state.get('range_m', 0.0)):.2f}m")
        finally:
            self._takeoff_abort = False
            self._takeoff_busy = False

    def on_estop(self, msg: Bool):
        if msg.data:
            self._send_mode("LAND")
            self._emit_status("E-STOP triggered -> LAND")

    def _set_lua_flags(self, u1: int, u2: int):
        with self.mav_lock:
            self.mav.mav.param_set_send(
                self.target_sys, self.target_comp, b"SCR_USER1", float(u1),
                mavutil.mavlink.MAV_PARAM_TYPE_INT8,
            )
            self.mav.mav.param_set_send(
                self.target_sys, self.target_comp, b"SCR_USER2", float(u2),
                mavutil.mavlink.MAV_PARAM_TYPE_INT8,
            )

    def on_throw(self, msg: Bool):
        if not msg.data:
            self._set_lua_flags(0, 0)
            return
        if self.state.get("armed"):
            self._emit_status("THROW rejected: disarm first")
            return
        if not self.origin_sent:
            self.send_ekf_origin()
            self.origin_sent = True
        self._throw_grace_until = time.time() + 14.0
        self._set_lua_flags(1, 0)
        self._emit_status("THROW ARMED -> toss gently within 12s (press x to cancel)")

    def on_catch(self, msg: Bool):
        if not msg.data:
            self._set_lua_flags(0, 0)
            return
        if not self.state.get("armed"):
            self._emit_status("CATCH rejected: not flying")
            return
        self._set_lua_flags(0, 1)
        self._emit_status("CATCH ARMED -> place palm under drone within 15s")

    def on_force_disarm(self, msg: Bool):
        if msg.data:
            for _ in range(3):
                self._send_arm(False, force=True)
                time.sleep(0.05)
            self._throw_grace_until = 0.0
            self._set_lua_flags(0, 0)
            self._emit_status("FORCE DISARM triggered -> Motors cut off")

    def on_vel(self, msg: Twist):
        is_moving = (
            abs(msg.linear.x) > 0.01
            or abs(msg.linear.y) > 0.01
            or abs(msg.linear.z) > 0.01
            or abs(msg.angular.z) > 0.01
        )
        self._guided_hold_active = not is_moving
        if not self.state.get("armed") or self.state.get("mode") != "GUIDED":
            return
        vx = float(msg.linear.x)
        vy = -float(msg.linear.y)
        vz = -float(msg.linear.z)
        yaw_rate = -float(msg.angular.z)
        type_mask = 0b0000011111000111
        with self.mav_lock:
            if getattr(self.mav, "clients", None):
                self.mav.mav.set_position_target_local_ned_send(
                    0,
                    self.target_sys,
                    self.target_comp,
                    mavutil.mavlink.MAV_FRAME_BODY_OFFSET_NED,
                    type_mask,
                    0.0, 0.0, 0.0,
                    vx, vy, vz,
                    0.0, 0.0, 0.0,
                    0.0, yaw_rate,
                )

    def rx_loop(self):
        while self.running and rclpy.ok():
            with self.mav_lock:
                msg = self.mav.recv_match(blocking=False)
            if msg is None:
                time.sleep(0.005)
                continue

            mtype = msg.get_type()
            if mtype == "BAD_DATA":
                continue

            stamp = self.get_clock().now().to_msg()

            if mtype == "HEARTBEAT" and msg.autopilot != mavutil.mavlink.MAV_AUTOPILOT_INVALID:
                self.target_sys = msg.get_srcSystem()
                self.target_comp = msg.get_srcComponent()
                armed = bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)
                mode_name = MODE_NAMES.get(msg.custom_mode, f"MODE_{msg.custom_mode}")
                self.state["connected"] = True
                self.state["armed"] = armed
                self.state["mode"] = mode_name
                if not self.connected:
                    self.connected = True
                    self.get_logger().info(
                        f"Connected to ArduPilot sys={self.target_sys} comp={self.target_comp} mode={mode_name} clients={self.mav.clients}"
                    )
                    self.request_streams()
                if not self.origin_sent and getattr(self.mav, "clients", None):
                    self.send_ekf_origin()
                    self.origin_sent = True

            elif mtype == "EKF_STATUS_REPORT":
                self.ekf_seen = True
                pos_ok = bool(msg.flags & 8)
                if pos_ok != self.ekf_pos_ok:
                    self.ekf_pos_ok = pos_ok
                    label = "OK (ARM可)" if pos_ok else "LOST (待機中)"
                    self._emit_status("EKF POS_H_REL -> " + label)

            elif mtype == "STATUSTEXT":
                text = str(msg.text).strip("\x00").strip()
                if text:
                    self.get_logger().info(f"[FC] {text}")
                    if "THROW COMPLETE" in text:
                        self._guided_hold_active = True
                        self._throw_grace_until = time.time() + 2.5
                    elif "THROW ABORT" in text or "THROW TIMEOUT" in text or "THROW CEILING" in text:
                        self._throw_grace_until = 0.0
                    st = String()
                    st.data = text
                    self.pub_status.publish(st)

            elif mtype == "COMMAND_ACK":
                if msg.result != 0:
                    ack_txt = f"CMD_ACK cmd={msg.command} result={msg.result}"
                    self.get_logger().warn(ack_txt)
                    st = String()
                    st.data = ack_txt
                    self.pub_status.publish(st)

            elif mtype == "ATTITUDE":
                self.state["roll_deg"] = round(math.degrees(msg.roll), 2)
                self.state["pitch_deg"] = round(math.degrees(msg.pitch), 2)
                self.state["yaw_deg"] = round(math.degrees(msg.yaw), 2)
                qx, qy, qz, qw = euler_to_quat(msg.roll, -msg.pitch, -msg.yaw)
                imu = Imu()
                imu.header.stamp = stamp
                imu.header.frame_id = "drone_base_link"
                imu.orientation.x = qx
                imu.orientation.y = qy
                imu.orientation.z = qz
                imu.orientation.w = qw
                imu.angular_velocity.x = float(msg.rollspeed)
                imu.angular_velocity.y = -float(msg.pitchspeed)
                imu.angular_velocity.z = -float(msg.yawspeed)
                self.pub_imu.publish(imu)

            elif mtype in ("DISTANCE_SENSOR", "RANGEFINDER"):
                if mtype == "DISTANCE_SENSOR":
                    dist_m = float(msg.current_distance) / 100.0
                    min_m = float(msg.min_distance) / 100.0
                    max_m = float(msg.max_distance) / 100.0
                else:
                    dist_m = float(msg.distance)
                    min_m, max_m = 0.02, 2.00
                self.state["alt"] = self.state["range_m"] = round(dist_m, 3)
                rng = Range()
                rng.header.stamp = stamp
                rng.header.frame_id = "drone_rangefinder_link"
                rng.radiation_type = Range.INFRARED
                rng.field_of_view = 0.43
                rng.min_range = min_m
                rng.max_range = max_m
                rng.range = dist_m
                self.pub_range.publish(rng)

            elif mtype in ("OPTICAL_FLOW", "OPTICAL_FLOW_RAD"):
                if mtype == "OPTICAL_FLOW":
                    vx = float(msg.flow_comp_m_x)
                    vy = float(msg.flow_comp_m_y)
                    qual = int(msg.quality)
                else:
                    dt = max(float(msg.integration_time_us) * 1e-6, 1e-3)
                    vx = float(msg.integrated_x) / dt
                    vy = float(msg.integrated_y) / dt
                    qual = int(msg.quality)
                self.state["flow_vx"] = round(vx, 3)
                self.state["flow_vy"] = round(vy, 3)
                self.state["flow_quality"] = qual
                fl = TwistStamped()
                fl.header.stamp = stamp
                fl.header.frame_id = "drone_flow_link"
                fl.twist.linear.x = vx
                fl.twist.linear.y = vy
                fl.twist.angular.z = float(qual)
                self.pub_flow.publish(fl)

            elif mtype == "SYS_STATUS":
                volt = float(msg.voltage_battery) / 1000.0
                curr = float(msg.current_battery) / 100.0 if msg.current_battery >= 0 else 0.0
                pct = int(msg.battery_remaining)
                self.state["voltage_v"] = round(volt, 3)
                self.state["battery_pct"] = pct
                bat = BatteryState()
                bat.header.stamp = stamp
                bat.voltage = volt
                bat.current = curr
                bat.percentage = (pct / 100.0) if pct >= 0 else float("nan")
                self.pub_bat.publish(bat)


def main(args=None):
    import fcntl, sys
    _lock_fp = open('/tmp/drone_mavlink_node.lock', 'w')
    try:
        fcntl.flock(_lock_fp.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        print('[ERROR] drone_mavlink_node is already running. Exiting duplicate instance.', flush=True)
        sys.exit(0)
    rclpy.init(args=args)
    node = DroneMavlinkNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.running = False
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
