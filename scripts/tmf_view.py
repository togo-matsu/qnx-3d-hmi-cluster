import cv2
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class TmfView(Node):
    def __init__(self):
        super().__init__("tmf_view")
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.latest = None
        self.create_subscription(Image, "/drone/tof_front/debug_image", self.on_img, qos)

    def on_img(self, msg: Image):
        if msg.encoding != "bgr8" or msg.step != msg.width * 3:
            return
        self.latest = np.frombuffer(msg.data, dtype=np.uint8).reshape(
            (msg.height, msg.width, 3)
        ).copy()


def main():
    rclpy.init()
    node = TmfView()
    win = "TMF8829 16x16 (front)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.002)
            if node.latest is not None:
                img = node.latest
                node.latest = None
                cv2.imshow(win, img)
            key = cv2.waitKey(1) & 0xFF
            if key in (27, ord("q")):
                break
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
