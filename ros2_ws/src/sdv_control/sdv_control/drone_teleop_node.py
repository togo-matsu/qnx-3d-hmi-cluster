import json
import select
import sys
import termios
import time
import tty

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Float32, String

KEY_HELP = """
=== ArduPilot Quadrotor Safe Teleop (ROS 2) ===
  [t] 離陸 (Takeoff 0.85m)   [l] 着陸 (LAND)
  [p] YOLOv8n 人物追従 ON/OFF [Space] 即時ホバリング
  [x] / [Ctrl+C] 緊急停止 (Force Disarm)
  [w/s] 前進 / 後退 (0.35m/s) [a/d] 左移動 / 右移動 (0.35m/s)
  [r/f] 上昇 / 下降 (0.20m/s) [q/e] 左旋回 / 右旋回 (0.40rad/s)
  ※移動キーを離すと 0.55 秒後に自動停止します
================================================
"""

MOVE_BINDINGS = {
    "w": (0.35, 0.0, 0.0, 0.0),
    "s": (-0.35, 0.0, 0.0, 0.0),
    "a": (0.0, 0.35, 0.0, 0.0),
    "d": (0.0, -0.35, 0.0, 0.0),
    "r": (0.0, 0.0, 0.20, 0.0),
    "f": (0.0, 0.0, -0.20, 0.0),
    "q": (0.0, 0.0, 0.0, 0.40),
    "e": (0.0, 0.0, 0.0, -0.40),
}


class DroneTeleopNode(Node):
    def __init__(self):
        super().__init__("drone_teleop_node")
        self.pub_takeoff = self.create_publisher(Float32, "/drone/cmd_takeoff", 10)
        self.pub_mode = self.create_publisher(String, "/drone/cmd_mode", 10)
        self.pub_vel = self.create_publisher(Twist, "/drone/cmd_vel", 10)
        self.pub_disarm = self.create_publisher(Bool, "/drone/force_disarm", 10)
        self.pub_throw = self.create_publisher(Bool, "/drone/cmd_throw", 10)
        self.pub_catch = self.create_publisher(Bool, "/drone/cmd_catch", 10)
        self.pub_follow = self.create_publisher(Bool, "/drone/follow_enable", 10)
        self.follow_on = False

        self.volt = 0.0
        self.alt_m = 0.0
        self.mode = "UNKNOWN"
        self.armed = False

        self.create_subscription(String, "/drone/state", self._on_state, 10)
        self.create_subscription(String, "/drone/status_text", self._on_status, 10)

    def _on_state(self, msg: String):
        try:
            d = json.loads(msg.data)
            self.volt = float(d.get("voltage_v", 0.0))
            self.alt_m = float(d.get("range_m", 0.0))
            self.mode = str(d.get("mode", "UNKNOWN"))
            self.armed = bool(d.get("armed", False))
        except Exception:
            pass

    def _on_status(self, msg: String):
        if msg.data.startswith("EKF3 IMU") and ("optical flow" in msg.data or "aiding" in msg.data):
            return
        print(f"\r\n[FC MSG] {msg.data}\r\n", end="", flush=True)

    def status_line(self, tag: str):
        arm_str = "ARMED" if self.armed else "DISARM"
        print(
            f"\r{tag:<24} | BAT:{self.volt:5.2f}V | ALT:{self.alt_m:5.2f}m | {self.mode:<9} ({arm_str})   ",
            end="",
            flush=True,
        )

    def send_takeoff(self, alt_m: float = 0.5):
        m = Float32()
        m.data = float(alt_m)
        self.pub_takeoff.publish(m)
        print(f"\r\n[CMD] TAKEOFF ({alt_m:.2f}m) | BAT:{self.volt:5.2f}V | ALT:{self.alt_m:5.2f}m\r\n", end="", flush=True)

    def send_mode(self, mode_str: str):
        m = String()
        m.data = mode_str
        self.pub_mode.publish(m)
        print(f"\r\n[CMD] MODE -> {mode_str} | BAT:{self.volt:5.2f}V | ALT:{self.alt_m:5.2f}m\r\n", end="", flush=True)

    def send_vel(self, lx=0.0, ly=0.0, lz=0.0, az=0.0):
        t = Twist()
        t.linear.x = float(lx)
        t.linear.y = float(ly)
        t.linear.z = float(lz)
        t.angular.z = float(az)
        self.pub_vel.publish(t)

    def set_follow(self, enable: bool):
        self.follow_on = bool(enable)
        m = Bool()
        m.data = self.follow_on
        self.pub_follow.publish(m)
        tag = "ON" if self.follow_on else "OFF"
        print(f"\r\n[CMD] PERSON FOLLOW -> {tag}\r\n", end="", flush=True)

    def send_emergency(self):
        b = Bool()
        b.data = True
        self.pub_disarm.publish(b)
        print("\r\n[EMERGENCY] FORCE DISARM SENT!\r\n", end="", flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = DroneTeleopNode()
    fd = sys.stdin.fileno()
    old_settings = termios.tcgetattr(fd)
    print(KEY_HELP, flush=True)

    last_move_ts = 0.0
    last_stat_ts = 0.0
    moving = False

    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.02)
            rlist, _, _ = select.select([sys.stdin], [], [], 0.03)
            now = time.time()

            if rlist:
                ch = sys.stdin.read(1).lower()
                if ch == "p":
                    node.set_follow(not node.follow_on)
                elif ch == "\x03" or ch == "x":
                    if node.follow_on:
                        node.set_follow(False)
                    node.send_emergency()
                    if ch == "\x03":
                        break
                elif ch == "g":
                    b = Bool(); b.data = True; node.pub_throw.publish(b)
                    print("\r\n[CMD] THROW READY (12s)\r\n", end="", flush=True)
                elif ch == "c":
                    b = Bool(); b.data = True; node.pub_catch.publish(b)
                    print("\r\n[CMD] CATCH READY (15s)\r\n", end="", flush=True)
                elif ch == "t":
                    node.send_takeoff(1.10)
                elif ch == "l":
                    if node.follow_on:
                        node.set_follow(False)
                    moving = False
                    node.send_mode("LAND")
                elif ch == " ":
                    node.send_vel(0.0, 0.0, 0.0, 0.0)
                    node.send_mode("LOITER")
                    moving = False
                elif ch in MOVE_BINDINGS:
                    if node.follow_on:
                        node.set_follow(False)
                    lx, ly, lz, az = MOVE_BINDINGS[ch]
                    node.send_vel(lx, ly, lz, az)
                    last_move_ts = now
                    moving = True
                    node.status_line(f"[VEL] {ch} ({lx:+.2f},{ly:+.2f})")
            elif moving and (now - last_move_ts > 0.55):
                node.send_vel(0.0, 0.0, 0.0, 0.0)
                moving = False
                node.status_line("[AUTO-HOVER] stop")
            elif now - last_stat_ts > 0.5:
                node.status_line("[READY]")
                last_stat_ts = now
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_settings)
        print("\nDrone Teleop exited safely.")
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
