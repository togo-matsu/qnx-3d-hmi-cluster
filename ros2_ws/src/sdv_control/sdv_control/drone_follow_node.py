import json
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Int32, String

# 160°広角レンズ・旋回/前後分離型 0.50〜0.70m 追従パラメータ
AREA_HOLD_MIN = 0.130
AREA_HOLD_MAX = 0.240
AREA_LENS_LIMIT = 0.500
MIN_VALID_AREA = 0.015

MAX_FWD_MPS = 0.32
MIN_FWD_MPS = 0.10
MAX_BACK_MPS = 0.32
MIN_BACK_MPS = 0.12

DEADBAND_X = 0.07
TURN_ONLY_ERR_X = 0.28
YAW_SLOPE = 1.85
MAX_YAW_RAD = 1.25
RETREAT_MAX_YAW = 0.30

PERSON_HOLD_S = 0.45
EDGE_ERR_THRESH = 0.40
EDGE_SEARCH_S = 1.20
EDGE_SEARCH_YAW = 1.00

BLIND_RETREAT_S = 0.70
BLIND_RETREAT_MPS = 0.25
VISION_TIMEOUT_S = 0.60

# VL53L8CX 8x8 ToF 障害物回避しきい値 [m]
TOF_TIMEOUT_S = 0.50
TOF_STOP_DIST_M = 0.52      # これ未満で前進ブロック
TOF_SLOW_DIST_M = 0.95      # これ未満で前進速度を比例減速
TOF_EMERGENCY_BACK_M = 0.38 # これ未満で自動後退
TOF_SIDE_DODGE_M = 0.55     # 片側障害物への横回避しきい値
TOF_DODGE_VY_MPS = 0.18     # 横回避スライド速度 [m/s]


def clamp_with_min(val: float, min_mag: float, max_mag: float) -> float:
    if abs(val) < 1e-4:
        return 0.0
    sign = 1.0 if val > 0.0 else -1.0
    mag = max(min_mag, min(max_mag, abs(val)))
    return sign * mag


class DroneFollowNode(Node):
    def __init__(self):
        super().__init__("drone_follow_node")
        self.declare_parameter("yaw_sign", -1.0)
        self.yaw_sign = float(self.get_parameter("yaw_sign").value)

        self.pub_vel = self.create_publisher(Twist, "/drone/cmd_vel", 10)
        self.pub_status = self.create_publisher(String, "/drone/status_text", 10)

        self.create_subscription(String, "/drone/vision/status", self.on_vision_status, 10)
        self.create_subscription(Int32, "/drone/vision/risk_level", self.on_risk, 10)
        self.create_subscription(String, "/drone/tof/status", self.on_tof_status, 10)
        self.create_subscription(Bool, "/drone/follow_enable", self.on_enable, 10)
        self.create_subscription(String, "/drone/state", self.on_state, 10)

        self.enabled = False
        self.armed = False
        self.mode = "UNKNOWN"
        self.risk = 0

        self.person_detected = False
        self.area = 0.0
        self.err_x = 0.0
        self.last_edge_dir = 0.0
        self.last_edge_ts = 0.0
        self.last_vision_ts = 0.0
        self.last_person_ts = 0.0
        self.last_close_ts = 0.0
        self.last_log_ts = 0.0

        # ToF 状態
        self.last_tof_ts = 0.0
        self.tof_valid_zones = 0
        self.tof_min_m = 4.0
        self.tof_left_m = 4.0
        self.tof_center_m = 4.0
        self.tof_right_m = 4.0

        self.create_timer(0.10, self.on_timer_10hz)
        self.get_logger().info(
            f"Drone Follow Node ready (+VL53L8CX 8x8 ToF Avoidance: stop<{TOF_STOP_DIST_M}m, back<{TOF_EMERGENCY_BACK_M}m)"
        )

    def _emit(self, text: str):
        self.get_logger().info(text)
        m = String()
        m.data = text
        self.pub_status.publish(m)

    def _send_stop(self):
        self.pub_vel.publish(Twist())

    def on_state(self, msg: String):
        try:
            d = json.loads(msg.data)
            self.armed = bool(d.get("armed", False))
            self.mode = str(d.get("mode", "UNKNOWN"))
            if self.enabled and (not self.armed or self.mode != "GUIDED"):
                self.enabled = False
                self._emit(f"[FOLLOW] Auto-OFF (armed={self.armed}, mode={self.mode})")
        except Exception:
            pass

    def on_enable(self, msg: Bool):
        req = bool(msg.data)
        if req == self.enabled:
            return
        if req:
            self.enabled = True
            self._emit("[FOLLOW] ENABLED (Vision + 8x8 ToF Obstacle Avoidance ON)")
        else:
            self.enabled = False
            self._send_stop()
            self._emit("[FOLLOW] DISABLED -> Hover brake")

    def on_risk(self, msg: Int32):
        self.risk = int(msg.data)

    def on_tof_status(self, msg: String):
        try:
            d = json.loads(msg.data)
            self.last_tof_ts = time.time()
            self.tof_valid_zones = int(d.get("valid_zones", 0))
            self.tof_min_m = float(d.get("min_m", 4.0))
            self.tof_left_m = float(d.get("left_m", 4.0))
            self.tof_center_m = float(d.get("center_m", 4.0))
            self.tof_right_m = float(d.get("right_m", 4.0))
        except Exception:
            pass

    def on_vision_status(self, msg: String):
        try:
            d = json.loads(msg.data)
            now = time.time()
            self.last_vision_ts = now
            has_p = bool(d.get("person", False))
            area = float(d.get("area", 0.0))
            err_x = float(d.get("err_x", 0.0))
            if has_p and area >= MIN_VALID_AREA:
                self.person_detected = True
                self.area = area
                self.err_x = err_x
                self.last_person_ts = now
                if area >= AREA_HOLD_MAX and abs(err_x) <= 0.35:
                    self.last_close_ts = now
                if abs(err_x) >= EDGE_ERR_THRESH:
                    self.last_edge_dir = 1.0 if err_x > 0.0 else -1.0
                    self.last_edge_ts = now
            else:
                self.person_detected = False
        except Exception:
            pass

    def _apply_tof_safety(self, vx: float, vy: float, az: float, tag: str):
        now = time.time()
        if (now - self.last_tof_ts) > TOF_TIMEOUT_S or self.tof_valid_zones < 3:
            return vx, vy, az, tag

        c_m = self.tof_center_m
        l_m = self.tof_left_m
        r_m = self.tof_right_m
        m_m = self.tof_min_m

        # 1. 至近距離 (<0.38m) 緊急後退
        if m_m < TOF_EMERGENCY_BACK_M:
            vx = min(vx, -0.16)
            tag = f"TOF_BACK({m_m:.2f}m)"
        # 2. 前方障害物ブロック (<0.52m): 視覚追従の前進指令を停止
        elif c_m < TOF_STOP_DIST_M or m_m < (TOF_STOP_DIST_M - 0.05):
            if vx > 0.0:
                vx = 0.0
                tag = f"TOF_STOP({c_m:.2f}m)"
        # 3. 接近減速 (0.52m〜0.95m)
        elif vx > 0.0 and c_m < TOF_SLOW_DIST_M:
            scale = max(0.25, (c_m - TOF_STOP_DIST_M) / (TOF_SLOW_DIST_M - TOF_STOP_DIST_M))
            vx = vx * scale
            tag = f"{tag}+TOF_SLOW({c_m:.2f}m)"

        # 4. 左右非対称な近接障害物 (<0.55m) がある場合、空いている方向へ横回避 (+vy=左, -vy=右)
        if min(l_m, r_m) < TOF_SIDE_DODGE_M and abs(l_m - r_m) > 0.16:
            if r_m < l_m and l_m > 0.65:
                vy = TOF_DODGE_VY_MPS   # 右に障害物 -> 左へ回避
                tag = f"{tag}+DODGE_L"
            elif l_m < r_m and r_m > 0.65:
                vy = -TOF_DODGE_VY_MPS  # 左に障害物 -> 右へ回避
                tag = f"{tag}+DODGE_R"

        return vx, vy, az, tag

    def _compute_safe_cmd(self):
        now = time.time()
        if (now - self.last_vision_ts) > VISION_TIMEOUT_S:
            return self._apply_tof_safety(0.0, 0.0, 0.0, "TIMEOUT")

        if (now - self.last_person_ts) > PERSON_HOLD_S or self.area < MIN_VALID_AREA:
            if (now - self.last_close_ts) <= BLIND_RETREAT_S:
                return self._apply_tof_safety(-BLIND_RETREAT_MPS, 0.0, 0.0, "BLIND_RETREAT")
            if self.last_edge_dir != 0.0 and (now - self.last_edge_ts) <= EDGE_SEARCH_S:
                return self._apply_tof_safety(0.0, 0.0, self.yaw_sign * self.last_edge_dir * EDGE_SEARCH_YAW, "EDGE_SEARCH")
            return self._apply_tof_safety(0.0, 0.0, 0.0, "SEARCH_HOVER")

        az = 0.0
        abs_ex = abs(self.err_x)
        if abs_ex > DEADBAND_X:
            mag = min(MAX_YAW_RAD, (abs_ex - DEADBAND_X) * YAW_SLOPE)
            sign_ex = 1.0 if self.err_x > 0.0 else -1.0
            az = self.yaw_sign * sign_ex * mag

        if self.area >= AREA_LENS_LIMIT:
            return self._apply_tof_safety(-MAX_BACK_MPS, 0.0, 0.0, "TOO_CLOSE_BACK")

        if abs_ex > TURN_ONLY_ERR_X:
            return self._apply_tof_safety(0.0, 0.0, az, "TURN_IN_PLACE")

        vx = 0.0
        tag = "HOLD_DIST"
        if self.area > AREA_HOLD_MAX:
            raw_vx = -(self.area - AREA_HOLD_MAX) * 2.5
            vx = -clamp_with_min(abs(raw_vx), MIN_BACK_MPS, MAX_BACK_MPS)
            az = max(-RETREAT_MAX_YAW, min(RETREAT_MAX_YAW, az))
            tag = "RETREAT"
        elif self.area < AREA_HOLD_MIN:
            raw_vx = (AREA_HOLD_MIN - self.area) * 3.0
            vx = clamp_with_min(raw_vx, MIN_FWD_MPS, MAX_FWD_MPS)
            tag = "APPROACH"

        return self._apply_tof_safety(vx, 0.0, az, tag)

    def on_timer_10hz(self):
        vx, vy, az, tag = self._compute_safe_cmd()
        now = time.time()

        if now - self.last_log_ts >= 1.0 and ((now - self.last_vision_ts) <= 1.5 or (now - self.last_tof_ts) <= 1.5):
            self.last_log_ts = now
            state_str = "ACTIVE" if (self.enabled and self.armed and self.mode == "GUIDED") else "STANDBY"
            tof_str = f"tof(L={self.tof_left_m:.2f},C={self.tof_center_m:.2f},R={self.tof_right_m:.2f})" if (now - self.last_tof_ts) <= TOF_TIMEOUT_S else "tof=OFF"
            self.get_logger().info(
                f"[{state_str}:{tag}] area={self.area:.2f} err_x={self.err_x:+.2f} {tof_str} "
                f"-> cmd(vx={vx:+.2f}, vy={vy:+.2f}, yaw={az:+.2f})"
            )

        if not self.enabled or not self.armed or self.mode != "GUIDED":
            return

        cmd = Twist()
        cmd.linear.x = float(vx)
        cmd.linear.y = float(vy)
        cmd.angular.z = float(az)
        self.pub_vel.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = DroneFollowNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._send_stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
