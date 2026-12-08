import json
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Int32, String

# 160°広角レンズ・20Hz 高速旋回 + ロスト振り向き + 0.70〜0.95m 追従パラメータ
AREA_HOLD_MIN = 0.085     # 約0.95m: これ未満で前進接近
AREA_HOLD_MAX = 0.145     # 約0.70m: これ超過で後退離脱 (前verより約0.2m遠ざけ)
AREA_LENS_LIMIT = 0.350   # 至近距離: 旋回せず真っ直ぐ最大後退
MIN_VALID_AREA = 0.015    # 最小有効面積

MAX_FWD_MPS = 0.45        # 最大前進速度 [m/s]
MIN_FWD_MPS = 0.18        # 最小前進速度 [m/s]
MAX_BACK_MPS = 0.42       # 最大後退速度 [m/s]
MIN_BACK_MPS = 0.18       # 最小後退速度 [m/s]

DEADBAND_X = 0.04         # 水平中心の不感帯 (±4%で即反応)
YAW_GAIN = 2.80           # 旋回比例ゲイン (高レスポンス)
MIN_YAW_RAD = 0.40        # 最小旋回速度 [rad/s]
MAX_YAW_RAD = 2.00        # 最大旋回速度 [rad/s] (約115 deg/s)

RETREAT_TURN_ONLY_X = 0.42 # これ以上横にズレている時は後退せず旋回優先(コーヒーカップ防止)
RETREAT_MAX_YAW = 0.65     # 後退中の最大旋回速度 [rad/s]

VX_LOSS_BRAKE_S = 0.15    # 人物が消えたら 0.15s で即座に vx=0 ブレーキ
TURN_MEM_ERR_X = 0.12     # これ以上の横ズレがあれば左右方向を記憶
TURN_MEM_DX = 0.06        # 1フレームでこれ以上横へ動いたら進行方向を記憶
TURN_SEARCH_S = 2.20      # ロスト時に「その場振り向き」を継続する最大時間 [s] (約230度)
TURN_SEARCH_YAW = 1.85    # 振り向き旋回速度 [rad/s] (約106 deg/s)
VISION_TIMEOUT_S = 0.60   # 映像トピック途絶時の自動停止時間 [s]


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
        self.create_subscription(Bool, "/drone/follow_enable", self.on_enable, 10)
        self.create_subscription(String, "/drone/state", self.on_state, 10)

        self.enabled = False
        self.armed = False
        self.mode = "UNKNOWN"
        self.risk = 0

        self.person_detected = False
        self.area = 0.0
        self.err_x = 0.0
        self.prev_err_x = 0.0
        self.last_seen_dir = 0.0
        self.last_vision_ts = 0.0
        self.last_person_ts = 0.0
        self.last_log_ts = 0.0

        # 20Hz (0.05s周期) で高速応答
        self.create_timer(0.05, self.on_timer_20hz)
        self.get_logger().info(
            f"Drone Follow Node ready (20Hz fast-yaw+turn-search: hold={AREA_HOLD_MIN:.3f}..{AREA_HOLD_MAX:.3f}, "
            f"fwd<={MAX_FWD_MPS}m/s, back<={MAX_BACK_MPS}m/s, yaw={MIN_YAW_RAD}..{MAX_YAW_RAD}rad/s, "
            f"search={TURN_SEARCH_YAW}rad/s/{TURN_SEARCH_S}s, yaw_sign={self.yaw_sign:+.1f})"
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
            self.last_seen_dir = 0.0
            self._emit("[FOLLOW] ENABLED (20Hz Fast Yaw + Turn-Around Search ON)")
        else:
            self.enabled = False
            self._send_stop()
            self._emit("[FOLLOW] DISABLED -> Hover brake")

    def on_risk(self, msg: Int32):
        self.risk = int(msg.data)

    def on_vision_status(self, msg: String):
        try:
            d = json.loads(msg.data)
            now = time.time()
            self.last_vision_ts = now
            has_p = bool(d.get("person", False))
            area = float(d.get("area", 0.0))
            err_x = float(d.get("err_x", 0.0))
            if has_p and area >= MIN_VALID_AREA:
                dx = err_x - self.prev_err_x if (now - self.last_person_ts) < 0.4 else 0.0
                self.prev_err_x = err_x
                self.person_detected = True
                self.area = area
                self.err_x = err_x
                self.last_person_ts = now
                # 画面中央付近でも直前の左右位置・横移動方向を消さずに記憶
                if abs(err_x) >= TURN_MEM_ERR_X:
                    self.last_seen_dir = 1.0 if err_x > 0.0 else -1.0
                elif abs(dx) >= TURN_MEM_DX:
                    self.last_seen_dir = 1.0 if dx > 0.0 else -1.0
            else:
                self.person_detected = False
        except Exception:
            pass

    def _compute_safe_cmd(self):
        now = time.time()
        if (now - self.last_vision_ts) > VISION_TIMEOUT_S:
            return 0.0, 0.0, "TIMEOUT"

        # 人物ロスト時: 0.15s で即 vx=0 ブレーキし、最後に見えた方向へその場振り向き
        lost_dt = now - self.last_person_ts
        if lost_dt > VX_LOSS_BRAKE_S or self.area < MIN_VALID_AREA:
            if self.last_seen_dir != 0.0 and lost_dt <= TURN_SEARCH_S:
                return 0.0, self.yaw_sign * self.last_seen_dir * TURN_SEARCH_YAW, "TURN_SEARCH"
            return 0.0, 0.0, "LOSS_BRAKE"

        # 1. 高速旋回 (0.40〜2.00 rad/s)
        az = 0.0
        abs_ex = abs(self.err_x)
        if abs_ex > DEADBAND_X:
            raw_az = self.yaw_sign * self.err_x * YAW_GAIN
            az = clamp_with_min(raw_az, MIN_YAW_RAD, MAX_YAW_RAD)

        # 2. 前後距離制御 (0.085..0.145 ≒ 0.70〜0.95m 維持)
        vx = 0.0
        tag = "HOLD_DIST"
        if self.area >= AREA_LENS_LIMIT:
            return -MAX_BACK_MPS, 0.0, "TOO_CLOSE_BACK"
        elif self.area > AREA_HOLD_MAX:
            if abs_ex > RETREAT_TURN_ONLY_X:
                return 0.0, az, "CLOSE_TURN"
            raw_vx = -(self.area - AREA_HOLD_MAX) * 3.8
            vx = -clamp_with_min(abs(raw_vx), MIN_BACK_MPS, MAX_BACK_MPS)
            az = max(-RETREAT_MAX_YAW, min(RETREAT_MAX_YAW, az))
            tag = "RETREAT"
        elif self.area < AREA_HOLD_MIN:
            raw_vx = (AREA_HOLD_MIN - self.area) * 5.5
            vx = clamp_with_min(raw_vx, MIN_FWD_MPS, MAX_FWD_MPS)
            if abs_ex > 0.45:
                vx *= 0.20
                tag = "TURN_APPROACH"
            else:
                tag = "APPROACH"

        return vx, az, tag

    def on_timer_20hz(self):
        vx, az, tag = self._compute_safe_cmd()
        now = time.time()

        if now - self.last_log_ts >= 0.8 and (now - self.last_vision_ts) <= 1.5:
            self.last_log_ts = now
            state_str = "ACTIVE" if (self.enabled and self.armed and self.mode == "GUIDED") else "STANDBY"
            self.get_logger().info(
                f"[{state_str}:{tag}] area={self.area:.2f} err_x={self.err_x:+.2f} "
                f"-> cmd(vx={vx:+.2f}m/s, yaw={az:+.2f}rad/s)"
            )

        if not self.enabled or not self.armed or self.mode != "GUIDED":
            return

        cmd = Twist()
        cmd.linear.x = float(vx)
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
