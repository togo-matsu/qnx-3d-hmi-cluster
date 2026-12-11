import json
import math
import socket
import struct
import threading
import time
import cv2
import numpy as np

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image, Range
from std_msgs.msg import Int32, String

MAGIC = b"\xbb\x66"
MAX_RANGE_M = 4.0

# VL53L8CX 垂直FOV 45度 -> 8行それぞれの中心仰角 [deg] (r=0:上端 +19.7°, r=7:下端 -19.7°)
ROW_ELEV_DEG = np.array([19.6875 - r * 5.625 for r in range(8)], dtype=np.float32)

# 底面レンジファインダから VL53L8CX までの高さオフセットと床面除外しきい値
Z_SENSOR_OFFSET_M = 0.06
FLOOR_Z_THRESH_M = 0.12
FLOOR_DIST_LIMIT_M = 1.00


def robust_sector_min(arr: np.ndarray) -> float:
    valid = arr[arr < (MAX_RANGE_M - 0.05)]
    if valid.size == 0:
        return MAX_RANGE_M
    s = np.sort(valid.ravel())
    idx = 1 if s.size >= 2 else 0
    return float(s[idx])


class DroneTofNode(Node):
    def __init__(self):
        super().__init__("drone_tof_node")
        self.declare_parameter("udp_port", 5601)
        self.declare_parameter("rotate_deg", 90)
        self.port = int(self.get_parameter("udp_port").value)
        self.rotate_deg = int(self.get_parameter("rotate_deg").value)

        self.pub_status = self.create_publisher(String, "/drone/tof/status", 10)
        self.pub_risk = self.create_publisher(Int32, "/drone/tof/risk_level", 10)
        self.pub_range = self.create_publisher(Range, "/drone/tof/min_range", 10)
        self.pub_img = self.create_publisher(Image, "/drone/tof/debug_image", 10)

        self.create_subscription(String, "/drone/state", self.on_drone_state, 10)
        self.alt_m = 0.06
        self.pitch_deg = 0.0
        self.last_state_ts = 0.0

        self.running = True
        self.rx_thread = threading.Thread(target=self.udp_loop, daemon=True)
        self.rx_thread.start()
        self.get_logger().info(
            f"Drone ToF 8x8 Node listening on UDP :{self.port} (full 8x8 3D floor-z filter, rotate_deg={self.rotate_deg})"
        )

    def on_drone_state(self, msg: String):
        try:
            d = json.loads(msg.data)
            rng = float(d.get("range_m", -1.0))
            if rng >= 0.0:
                self.alt_m = rng
            self.pitch_deg = float(d.get("pitch_deg", 0.0))
            self.last_state_ts = time.time()
        except Exception:
            pass

    def _rotate_grid(self, grid: np.ndarray) -> np.ndarray:
        if self.rotate_deg == 90:
            return np.rot90(grid, -1)
        if self.rotate_deg == 180:
            return np.rot90(grid, 2)
        if self.rotate_deg == 270:
            return np.rot90(grid, 1)
        return grid

    def _build_active_mask(self, grid: np.ndarray) -> tuple[np.ndarray, int, bool]:
        """距離1.0m未満かつ床面高さ(<=0.12m)のセルだけを除外し、上空では全64ゾーンをフル開放"""
        mask = np.ones((8, 8), dtype=bool)
        has_state = (time.time() - self.last_state_ts) <= 2.0
        if not has_state:
            return mask, 64, False

        z_sensor = max(0.04, float(self.alt_m)) + Z_SENSOR_OFFSET_M
        pitch = float(self.pitch_deg)

        for r in range(8):
            theta_deg = float(ROW_ELEV_DEG[r]) + pitch
            sin_th = math.sin(math.radians(theta_deg))
            if sin_th < -0.02:
                z_hit = z_sensor + grid[r, :] * sin_th
                is_floor = (grid[r, :] < FLOOR_DIST_LIMIT_M) & (z_hit <= FLOOR_Z_THRESH_M)
                mask[r, is_floor] = False

        active_cells = int(np.count_nonzero(mask))
        return mask, active_cells, True

    def _render_heatmap(
        self,
        grid: np.ndarray,
        mask: np.ndarray,
        left_m: float,
        center_m: float,
        right_m: float,
        risk: int,
        active_cells: int,
        has_state: bool,
    ) -> np.ndarray:
        cell = 48
        hdr_h = 44
        w = cell * 8
        h = hdr_h + cell * 8
        canvas = np.full((h, w, 3), 25, dtype=np.uint8)

        hdr_color = (60, 60, 255) if risk == 2 else ((40, 220, 255) if risk == 1 else (120, 240, 120))
        h_str = f"H:{self.alt_m:.2f}" if has_state else "H:--"
        hdr_text = f"L:{left_m:.1f} C:{center_m:.1f} R:{right_m:.1f} {h_str} [{active_cells}]"
        cv2.putText(canvas, hdr_text, (6, 29), cv2.FONT_HERSHEY_SIMPLEX, 0.48, hdr_color, 2, cv2.LINE_AA)

        for r in range(8):
            for c in range(8):
                d = float(grid[r, c])
                is_active = bool(mask[r, c])
                x0 = c * cell
                y0 = hdr_h + r * cell
                x1 = x0 + cell
                y1 = y0 + cell

                if d >= (MAX_RANGE_M - 0.05):
                    bg = (45, 45, 45)
                    fg = (140, 140, 140)
                    label = "--"
                elif not is_active:
                    bg = (38, 38, 52)
                    fg = (130, 130, 160)
                    label = f"{int(round(d * 100))}"
                elif d < 0.38:
                    bg = (30, 30, 230)
                    fg = (255, 255, 255)
                    label = f"{int(round(d * 100))}"
                elif d < 0.52:
                    bg = (15, 115, 245)
                    fg = (255, 255, 255)
                    label = f"{int(round(d * 100))}"
                elif d < 0.95:
                    bg = (25, 205, 235)
                    fg = (15, 15, 15)
                    label = f"{int(round(d * 100))}"
                else:
                    ratio = min(1.0, (d - 0.95) / 2.5)
                    bg = (int(40 + 130 * ratio), int(165 - 65 * ratio), int(55 - 25 * ratio))
                    fg = (245, 245, 245)
                    label = f"{int(round(d * 100))}"

                cv2.rectangle(canvas, (x0 + 1, y0 + 1), (x1 - 1, y1 - 1), bg, -1)
                (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
                tx = x0 + (cell - tw) // 2
                ty = y0 + (cell + th) // 2
                cv2.putText(canvas, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.45, fg, 1, cv2.LINE_AA)

        for split_c in (3, 5):
            sx = split_c * cell
            cv2.line(canvas, (sx, hdr_h), (sx, h), (220, 220, 220), 2)

        return canvas

    def udp_loop(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", self.port))
        sock.settimeout(0.5)

        pkt_cnt = 0
        last_log = time.time()

        while self.running and rclpy.ok():
            try:
                pkt, _ = sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                break

            if len(pkt) < 134 or pkt[:2] != MAGIC:
                continue

            seq, valid_cnt, flags = struct.unpack(">HBB", pkt[2:6])
            dists_mm = struct.unpack(">64H", pkt[6:134])

            grid = np.array(dists_mm, dtype=np.float32).reshape((8, 8)) / 1000.0
            grid[(grid <= 0.005) | (grid > MAX_RANGE_M)] = MAX_RANGE_M
            grid = self._rotate_grid(grid)

            mask, active_cells, has_state = self._build_active_mask(grid)
            filtered = np.where(mask, grid, MAX_RANGE_M)

            left_m = robust_sector_min(filtered[:, 0:3])
            center_m = robust_sector_min(filtered[:, 2:6])
            right_m = robust_sector_min(filtered[:, 5:8])
            cols_m = [round(robust_sector_min(filtered[:, c:c + 1]), 3) for c in range(8)]
            min_m = min(left_m, center_m, right_m)

            if min_m < 0.52:
                risk = 2
            elif min_m < 0.95:
                risk = 1
            else:
                risk = 0

            stamp = self.get_clock().now().to_msg()

            r_msg = Range()
            r_msg.header.stamp = stamp
            r_msg.header.frame_id = "drone_tof_link"
            r_msg.radiation_type = Range.INFRARED
            r_msg.field_of_view = 0.785
            r_msg.min_range = 0.02
            r_msg.max_range = MAX_RANGE_M
            r_msg.range = float(min_m)
            self.pub_range.publish(r_msg)

            rk_msg = Int32()
            rk_msg.data = int(risk)
            self.pub_risk.publish(rk_msg)

            st_msg = String()
            st_msg.data = json.dumps({
                "connected": True,
                "seq": int(seq),
                "valid_zones": int(valid_cnt),
                "active_cells": int(active_cells),
                "risk": int(risk),
                "min_m": round(min_m, 3),
                "left_m": round(left_m, 3),
                "center_m": round(center_m, 3),
                "right_m": round(right_m, 3),
                "cols_m": cols_m,
            })
            self.pub_status.publish(st_msg)

            vis = self._render_heatmap(grid, mask, left_m, center_m, right_m, risk, active_cells, has_state)
            ih, iw = vis.shape[:2]
            img_msg = Image()
            img_msg.header.stamp = stamp
            img_msg.header.frame_id = "drone_tof_link"
            img_msg.height = ih
            img_msg.width = iw
            img_msg.encoding = "bgr8"
            img_msg.is_bigendian = 0
            img_msg.step = iw * 3
            img_msg.data = vis.tobytes()
            self.pub_img.publish(img_msg)

            pkt_cnt += 1
            now = time.time()
            if now - last_log >= 5.0:
                hz = pkt_cnt / (now - last_log)
                self.get_logger().info(
                    f"ToF 8x8 @ {hz:.1f}Hz | active={active_cells}/64 (H={self.alt_m:.2f}m, state={has_state}) | "
                    f"L={left_m:.2f}m C={center_m:.2f}m R={right_m:.2f}m (risk={risk})"
                )
                pkt_cnt = 0
                last_log = now

        sock.close()


def main(args=None):
    rclpy.init(args=args)
    node = DroneTofNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.running = False
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
