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

MAGIC = b"\xcc\x77"
MAX_RANGE_M = 6.0

# TMF8829 16x16 (対角80° -> 垂直約60°): 16行の中心仰角 [deg] (r=0:上端 +28.1°, r=15:下端 -28.1°)
ROW_ELEV_DEG = np.array([28.125 - r * 3.75 for r in range(16)], dtype=np.float32)

Z_SENSOR_OFFSET_M = 0.06
FLOOR_Z_THRESH_M = 0.12
FLOOR_DIST_LIMIT_M = 1.20


def robust_sector_min(arr: np.ndarray) -> float:
    valid = arr[arr < (MAX_RANGE_M - 0.05)]
    if valid.size == 0:
        return MAX_RANGE_M
    s = np.sort(valid.ravel())
    idx = 2 if s.size >= 4 else (1 if s.size >= 2 else 0)
    return float(s[idx])


class DroneTmfNode(Node):
    def __init__(self):
        super().__init__("drone_tmf_node")
        self.declare_parameter("udp_port", 5602)
        self.declare_parameter("rotate_deg", 90)
        self.declare_parameter("flip_h", True)
        self.declare_parameter("flip_v", False)
        self.declare_parameter("floor_filter", True)
        self.declare_parameter("debug_hz", 0.0)

        self.port = int(self.get_parameter("udp_port").value)
        self.rotate_deg = int(self.get_parameter("rotate_deg").value)
        self.flip_h = bool(self.get_parameter("flip_h").value)
        self.flip_v = bool(self.get_parameter("flip_v").value)
        self.floor_filter = bool(self.get_parameter("floor_filter").value)
        dbg_hz = float(self.get_parameter("debug_hz").value)
        self.debug_interval = (1.0 / dbg_hz) if dbg_hz > 0.0 else 0.0

        self.pub_status = self.create_publisher(String, "/drone/tof_front/status", 1)
        self.pub_risk = self.create_publisher(Int32, "/drone/tof_front/risk_level", 1)
        self.pub_range = self.create_publisher(Range, "/drone/tof_front/min_range", 1)
        self.pub_img = self.create_publisher(Image, "/drone/tof_front/debug_image", 1)

        self.create_subscription(String, "/drone/state", self.on_drone_state, 10)
        self.alt_m = 0.06
        self.pitch_deg = 0.0
        self.last_state_ts = 0.0
        self.last_img_ts = 0.0

        self.running = True
        self.rx_thread = threading.Thread(target=self.udp_loop, daemon=True)
        self.rx_thread.start()
        self.get_logger().info(
            f"Drone TMF8829 16x16 Node listening on UDP :{self.port} "
            f"(rotate_deg={self.rotate_deg}, flip_h={self.flip_h}, flip_v={self.flip_v}, "
            f"debug_hz={'full' if self.debug_interval == 0.0 else f'{1.0 / self.debug_interval:.0f}'})"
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

    def _orient_grid(self, grid: np.ndarray) -> np.ndarray:
        if self.rotate_deg == 90:
            grid = np.rot90(grid, -1)
        elif self.rotate_deg == 180:
            grid = np.rot90(grid, 2)
        elif self.rotate_deg == 270:
            grid = np.rot90(grid, 1)
        if self.flip_h:
            grid = np.fliplr(grid)
        if self.flip_v:
            grid = np.flipud(grid)
        return grid

    def _build_active_mask(self, grid: np.ndarray) -> tuple[np.ndarray, int, bool]:
        mask = np.ones((16, 16), dtype=bool)
        has_state = self.floor_filter and ((time.time() - self.last_state_ts) <= 2.0)
        if not has_state:
            return mask, 256, False

        z_sensor = max(0.04, float(self.alt_m)) + Z_SENSOR_OFFSET_M
        pitch = float(self.pitch_deg)
        for r in range(16):
            theta_deg = float(ROW_ELEV_DEG[r]) + pitch
            sin_th = math.sin(math.radians(theta_deg))
            if sin_th < -0.02:
                z_hit = z_sensor + grid[r, :] * sin_th
                is_floor = (grid[r, :] < FLOOR_DIST_LIMIT_M) & (z_hit <= FLOOR_Z_THRESH_M)
                mask[r, is_floor] = False

        return mask, int(np.count_nonzero(mask)), True

    def _render_heatmap(
        self,
        grid: np.ndarray,
        mask: np.ndarray,
        left_m: float,
        center_m: float,
        right_m: float,
        risk: int,
        valid_cnt: int,
        active_cells: int,
        has_state: bool,
    ) -> np.ndarray:
        cell = 30
        hdr_h = 40
        w = cell * 16
        h = hdr_h + cell * 16
        canvas = np.full((h, w, 3), 25, dtype=np.uint8)

        hdr_color = (60, 60, 255) if risk == 2 else ((40, 220, 255) if risk == 1 else (120, 240, 120))
        h_str = f"H:{self.alt_m:.2f}" if has_state else "H:--"
        hdr_text = (
            f"FRONT 16x16 L:{left_m:.2f} C:{center_m:.2f} R:{right_m:.2f} "
            f"{h_str} v:{valid_cnt} [{active_cells}]"
        )
        cv2.putText(canvas, hdr_text, (6, 26), cv2.FONT_HERSHEY_SIMPLEX, 0.44, hdr_color, 2, cv2.LINE_AA)

        ratio = np.clip((grid - 0.95) / 4.0, 0.0, 1.0)
        bg = np.empty((16, 16, 3), dtype=np.uint8)
        bg[:, :, 0] = (40 + 130 * ratio).astype(np.uint8)
        bg[:, :, 1] = (165 - 65 * ratio).astype(np.uint8)
        bg[:, :, 2] = (55 - 25 * ratio).astype(np.uint8)

        bg[grid < 0.95] = (25, 205, 235)
        bg[grid < 0.52] = (15, 115, 245)
        bg[grid < 0.38] = (30, 30, 230)
        bg[~mask] = (38, 38, 52)
        invalid = grid >= (MAX_RANGE_M - 0.05)
        bg[invalid] = (45, 45, 45)

        grid_img = cv2.resize(bg, (w, cell * 16), interpolation=cv2.INTER_NEAREST)
        grid_img[::cell, :] = 25
        grid_img[:, ::cell] = 25
        canvas[hdr_h:, :] = grid_img

        cm_grid = np.rint(grid * 100.0).astype(np.int32)
        for r in range(16):
            ty = hdr_h + r * cell + 20
            for c in range(16):
                if invalid[r, c]:
                    continue
                d = float(grid[r, c])
                label = str(int(cm_grid[r, c]))
                fg = (15, 15, 15) if (mask[r, c] and 0.52 <= d < 0.95) else (
                    (130, 130, 160) if not mask[r, c] else (245, 245, 245)
                )
                tx = c * cell + max(2, (cell - len(label) * 7) // 2)
                cv2.putText(canvas, label, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, 0.32, fg, 1, cv2.LINE_AA)

        for split_c in (5, 11):
            sx = split_c * cell
            cv2.line(canvas, (sx, hdr_h), (sx, h), (220, 220, 220), 2)

        return canvas

    def udp_loop(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", self.port))
        sock.settimeout(0.5)

        pkt_cnt = 0
        drop_cnt = 0
        last_log = time.time()

        while self.running and rclpy.ok():
            try:
                data, _ = sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break

            latest = data if (len(data) == 520 and data[:2] == MAGIC) else None
            sock.setblocking(False)
            try:
                while True:
                    more, _ = sock.recvfrom(2048)
                    if len(more) == 520 and more[:2] == MAGIC:
                        if latest is not None:
                            drop_cnt += 1
                        latest = more
            except BlockingIOError:
                pass
            except OSError:
                break
            finally:
                sock.settimeout(0.5)

            if latest is None:
                continue
            data = latest

            seq, valid_cnt, fstat, mode = struct.unpack(">HHBB", data[2:8])
            raw_mm = np.frombuffer(data, dtype=">u2", offset=8, count=256).reshape((16, 16))
            grid = np.where(raw_mm > 0, raw_mm.astype(np.float32) / 1000.0, MAX_RANGE_M)
            grid = np.clip(grid, 0.0, MAX_RANGE_M)
            grid = self._orient_grid(grid)

            mask, active_cells, has_state = self._build_active_mask(grid)
            eff = np.where(mask, grid, MAX_RANGE_M)

            left_m = robust_sector_min(eff[:, 0:5])
            center_m = robust_sector_min(eff[:, 5:11])
            right_m = robust_sector_min(eff[:, 11:16])
            min_m = min(left_m, center_m, right_m)
            cols16_m = [round(robust_sector_min(eff[:, c:c + 1]), 3) for c in range(16)]
            cols8_m = [round(robust_sector_min(eff[:, c * 2:(c + 1) * 2]), 3) for c in range(8)]

            risk = 2 if min_m < 0.52 else (1 if min_m < 0.95 else 0)
            now_stamp = self.get_clock().now().to_msg()

            st_msg = String()
            st_msg.data = json.dumps({
                "seq": int(seq),
                "mode": int(mode),
                "frame_status": int(fstat),
                "valid_cnt": int(valid_cnt),
                "active_cells": int(active_cells),
                "left_m": round(left_m, 3),
                "center_m": round(center_m, 3),
                "right_m": round(right_m, 3),
                "min_m": round(min_m, 3),
                "cols_m": cols8_m,
                "cols16_m": cols16_m,
                "risk": int(risk),
            })
            self.pub_status.publish(st_msg)

            rk_msg = Int32()
            rk_msg.data = int(risk)
            self.pub_risk.publish(rk_msg)

            rng_msg = Range()
            rng_msg.header.stamp = now_stamp
            rng_msg.header.frame_id = "tof_front"
            rng_msg.radiation_type = Range.INFRARED
            rng_msg.field_of_view = math.radians(60.0)
            rng_msg.min_range = 0.01
            rng_msg.max_range = MAX_RANGE_M
            rng_msg.range = float(min(MAX_RANGE_M, max(0.01, min_m)))
            self.pub_range.publish(rng_msg)

            now = time.time()
            if self.pub_img.get_subscription_count() > 0 and (self.debug_interval == 0.0 or (now - self.last_img_ts) >= self.debug_interval):
                self.last_img_ts = now
                canvas = self._render_heatmap(
                    grid, mask, left_m, center_m, right_m, risk, valid_cnt, active_cells, has_state
                )
                img_msg = Image()
                img_msg.header.stamp = now_stamp
                img_msg.header.frame_id = "tof_front"
                img_msg.height, img_msg.width = canvas.shape[:2]
                img_msg.encoding = "bgr8"
                img_msg.is_bigendian = 0
                img_msg.step = img_msg.width * 3
                img_msg.data = canvas.tobytes()
                self.pub_img.publish(img_msg)

            pkt_cnt += 1
            if now - last_log >= 2.0:
                hz = pkt_cnt / (now - last_log)
                self.get_logger().info(
                    f"TMF16x16 {hz:.1f}Hz drop={drop_cnt} | L={left_m:.2f} C={center_m:.2f} R={right_m:.2f}m "
                    f"v={valid_cnt} st=0x{fstat:02X}"
                )
                pkt_cnt = 0
                drop_cnt = 0
                last_log = now

        sock.close()


def main(args=None):
    rclpy.init(args=args)
    node = DroneTmfNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.running = False
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
