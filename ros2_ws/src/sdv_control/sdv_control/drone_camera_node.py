import socket
import struct
import threading
import time
import numpy as np
import cv2

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import Image, CameraInfo

MAGIC = b"\xaa\x55"
FRAME_ID = "drone_camera_optical_frame"


class DroneCameraNode(Node):
    def __init__(self):
        super().__init__("drone_camera_node")
        self.declare_parameter("udp_port", 5600)
        self.declare_parameter("flip_mode", "rotate180")
        self.port = int(self.get_parameter("udp_port").value)
        self.flip_mode = str(self.get_parameter("flip_mode").value)

        self.pub_img = self.create_publisher(Image, "/drone/camera/image_raw", 10)
        self.pub_info = self.create_publisher(CameraInfo, "/drone/camera/camera_info", 10)

        self.running = True
        self.rx_thread = threading.Thread(target=self.udp_loop, daemon=True)
        self.rx_thread.start()
        self.get_logger().info(f"Drone Camera ROS 2 Node listening on UDP :{self.port}")

    def make_camera_info(self, stamp, width: int, height: int) -> CameraInfo:
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = FRAME_ID
        info.width = width
        info.height = height
        info.distortion_model = "plumb_bob"
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        fx = 265.0 * (width / 320.0)
        fy = 265.0 * (height / 240.0)
        cx = width / 2.0
        cy = height / 2.0
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info

    def udp_loop(self):
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind(("0.0.0.0", self.port))
        sock.settimeout(0.5)

        frames = {}
        pub_count = 0
        last_log = time.time()

        while self.running and rclpy.ok():
            try:
                pkt, _ = sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break

            try:
                if len(pkt) < 8 or pkt[:2] != MAGIC:
                    continue

                fid, idx, total = struct.unpack(">HHH", pkt[2:8])
                if total == 0 or total > 64 or idx >= total:
                    continue

                now = time.time()
                entry = frames.get(fid)
                if entry is None or entry["total"] != total or (now - entry["ts"]) > 0.15:
                    entry = {"total": total, "chunks": {}, "ts": now}
                    frames[fid] = entry
                entry["chunks"][idx] = pkt[8:]

                if len(entry["chunks"]) == total and all(i in entry["chunks"] for i in range(total)):
                    jpg = b"".join(entry["chunks"][i] for i in range(total))
                    frames.pop(fid, None)
                    img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_COLOR)
                    if img is not None:
                        if self.flip_mode == "vflip":
                            img = cv2.flip(img, 0)
                        elif self.flip_mode == "rotate180":
                            img = cv2.rotate(img, cv2.ROTATE_180)

                        h, w = img.shape[:2]
                        stamp = self.get_clock().now().to_msg()

                        msg = Image()
                        msg.header.stamp = stamp
                        msg.header.frame_id = FRAME_ID
                        msg.height = h
                        msg.width = w
                        msg.encoding = "bgr8"
                        msg.is_bigendian = 0
                        msg.step = w * 3
                        msg.data = img.tobytes()

                        self.pub_img.publish(msg)
                        self.pub_info.publish(self.make_camera_info(stamp, w, h))
                        pub_count += 1

                if len(frames) > 4:
                    stale = [k for k, v in frames.items() if now - v["ts"] > 0.15]
                    for k in stale:
                        frames.pop(k, None)

                if now - last_log >= 5.0:
                    fps = pub_count / (now - last_log)
                    self.get_logger().info(f"Streaming /drone/camera/image_raw @ {fps:.1f} fps")
                    pub_count = 0
                    last_log = now
            except Exception as e:
                self.get_logger().warn(f"Frame packet skipped: {e}")

        sock.close()


def main(args=None):
    rclpy.init(args=args)
    node = DroneCameraNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.running = False
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
