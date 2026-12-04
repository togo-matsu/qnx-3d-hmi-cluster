import json
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Int32, String

# 室内 2.5インチ機向けの安全速度上限
MAX_VX_MPS = 0.22      # 最大前後速度 [m/s]
MAX_YAW_RAD = 0.35     # 最大旋回速度 [rad/s]
VISION_TIMEOUT_S = 0.6 # 推論途絶時の自動停止時間 [s]


class DroneFollowNode(Node):
    def __init__(self):
        super().__init__("drone_follow_node")
        self.pub_vel = self.create_publisher(Twist, "/drone/cmd_vel", 10)
        self.pub_status = self.create_publisher(String, "/drone/status_text", 10)

        self.create_subscription(Twist, "/drone/vision/target_vel", self.on_target_vel, 10)
        self.create_subscription(Int32, "/drone/vision/risk_level", self.on_risk, 10)
        self.create_subscription(Bool, "/drone/follow_enable", self.on_enable, 10)
        self.create_subscription(String, "/drone/state", self.on_state, 10)

        self.enabled = False
        self.armed = False
        self.mode = "UNKNOWN"
        self.risk = 0
        self.raw_lx = 0.0
        self.raw_az = 0.0
        self.last_vision_ts = 0.0
        self.last_log_ts = 0.0

        # 10Hz で安全クランプ済み速度指令を出力
        self.create_timer(0.10, self.on_timer_10hz)
        self.get_logger().info(
            f"Drone Follow Node ready (MAX_VX={MAX_VX_MPS}m/s, MAX_YAW={MAX_YAW_RAD}rad/s, default=OFF)"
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
            self._emit("[FOLLOW] ENABLED (YOLOv8n person tracking ON)")
        else:
            self.enabled = False
            self._send_stop()
            self._emit("[FOLLOW] DISABLED -> Hover brake")

    def on_risk(self, msg: Int32):
        self.risk = int(msg.data)

    def on_target_vel(self, msg: Twist):
        self.raw_lx = float(msg.linear.x)
        self.raw_az = float(msg.angular.z)
        self.last_vision_ts = time.time()

    def _compute_safe_cmd(self):
        now = time.time()
        if (now - self.last_vision_ts) > VISION_TIMEOUT_S:
            return 0.0, 0.0, "TIMEOUT"

        if self.risk >= 2:
            return 0.0, 0.0, "DANGER_STOP"

        # Tello用出力 (最大0.75 / 0.85) を室内安全速度へ比例縮小＆クランプ
        vx = max(-MAX_VX_MPS, min(MAX_VX_MPS, (self.raw_lx / 0.75) * MAX_VX_MPS))
        az = max(-MAX_YAW_RAD, min(MAX_YAW_RAD, (self.raw_az / 0.85) * MAX_YAW_RAD))

        if self.risk == 1 and vx > 0.0:
            vx = 0.0
            return vx, az, "WARN_NO_FWD"

        return vx, az, "TRACK"

    def on_timer_10hz(self):
        vx, az, tag = self._compute_safe_cmd()
        now = time.time()

        # 地上確認用ログ（1秒おきに計算結果を出力）
        if now - self.last_log_ts >= 1.0 and (now - self.last_vision_ts) <= 1.5:
            self.last_log_ts = now
            state_str = "ACTIVE" if (self.enabled and self.armed and self.mode == "GUIDED") else "STANDBY"
            self.get_logger().info(
                f"[{state_str}:{tag}] risk={self.risk} -> safe_cmd(vx={vx:+.2f}m/s, yaw={az:+.2f}rad/s)"
            )

        if not self.enabled:
            return

        if not self.armed or self.mode != "GUIDED":
            return

        if tag == "DANGER_STOP":
            self._send_stop()
            self.enabled = False
            self._emit("[FOLLOW] DANGER (risk=2) -> Auto-OFF & Hover brake!")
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
