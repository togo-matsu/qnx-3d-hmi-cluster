import json, threading, time
import cv2, torch, rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from std_msgs.msg import Int32, String
from cv_bridge import CvBridge
from ultralytics import YOLO

CONF_THRESH = 0.45
CORRIDOR_X_LIMIT = 0.75
MAX_PERSON_NORM_X = 0.85     # 160°広角の最外周歪み領域(85%超)は追従対象外
MIN_PERSON_AREA = 0.015      # 面積2.2%未満の極小誤検知を除外 (1.5m人物は約0.04)
MIN_PERSON_H = 0.20          # 高さ25%未満の誤検知を除外
PERSON_CONFIRM_FRAMES = 2    # 2フレーム連続検出で確定ロック

# 160°広角レンズ向け 人物追従・安全距離 (画面占有率 Area 基準)
TARGET_AREA_MIN = 0.085      # これ未満(約1.8m以上)で前進 (+vX)
TARGET_AREA_MAX = 0.145      # これ超過(約1.2m以内)で後退 (-vX)
PERSON_WARN_AREA = 0.350     # 約1.0mで黄バナー (前進ブロック)
PERSON_DANGER_AREA = 0.650   # 約0.6mで赤バナー (緊急停止)

DEADBAND_X = 0.10
MIN_DRIVE = 0.55
MAX_FWD_SPEED = 0.75
MAX_YAW_RATE = 0.85


def apply_deadband_comp(val: float, min_out: float, max_out: float) -> float:
    if abs(val) < 1e-4:
        return 0.0
    sign = 1.0 if val > 0.0 else -1.0
    mag = max(min_out, min(max_out, abs(val)))
    return sign * mag


def preprocess_noir_frame(bgr_img, gray_infer=True):
    gray = cv2.cvtColor(bgr_img, cv2.COLOR_BGR2GRAY)
    luma = float(gray.mean())
    out = bgr_img
    if luma < 95.0:
        lab = cv2.cvtColor(out, cv2.COLOR_BGR2LAB)
        l, a, b = cv2.split(lab)
        l_eq = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(l)
        out = cv2.cvtColor(cv2.merge((l_eq, a, b)), cv2.COLOR_LAB2BGR)
    if gray_infer:
        g = cv2.cvtColor(out, cv2.COLOR_BGR2GRAY)
        out = cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)
    return out, luma


class TelloVisionNode(Node):
    def __init__(self):
        super().__init__('tello_vision_node')
        self.declare_parameter('gray_infer', True)
        self.declare_parameter('model_name', 'yolov8s.pt')
        self.gray_infer = bool(self.get_parameter('gray_infer').value)
        model_name = str(self.get_parameter('model_name').value)

        self.bridge = CvBridge()
        self.device = 0 if torch.cuda.is_available() else 'cpu'
        self.get_logger().info(f'Loading {model_name} on device={self.device} (gray_infer={self.gray_infer})...')
        try:
            self.model = YOLO(model_name)
        except Exception as e:
            self.get_logger().warn(f'Failed to load {model_name} ({e}), falling back to yolov8n.pt')
            self.model = YOLO('yolov8n.pt')

        self.pub_debug = self.create_publisher(Image, '/tello/vision/debug_image', 5)
        self.pub_vel = self.create_publisher(Twist, '/tello/vision/target_vel', 10)
        self.pub_risk = self.create_publisher(Int32, '/tello/vision/risk_level', 10)
        self.pub_status = self.create_publisher(String, '/tello/vision/status', 10)

        self.create_subscription(Image, '/tello/image_raw', self.on_image, 5)

        self.frame_lock = threading.Lock()
        self.latest_frame = None
        self.frame_seq = 0
        self.danger_streak = 0
        self.person_streak = 0
        self.last_danger_log_ts = 0.0
        self.last_person = None
        self.last_person_ts = 0.0

        threading.Thread(target=self.infer_loop, daemon=True).start()
        self.get_logger().info('Tello Vision Node ready (160deg NoIR Person-Only + Size/Edge Filter)')

    def on_image(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except Exception:
            return
        with self.frame_lock:
            self.latest_frame = frame
            self.frame_seq += 1

    def infer_loop(self):
        last_seq = -1
        while rclpy.ok():
            with self.frame_lock:
                if self.latest_frame is None or self.frame_seq == last_seq:
                    frame = None
                else:
                    frame = self.latest_frame.copy()
                    last_seq = self.frame_seq

            if frame is None:
                time.sleep(0.01)
                continue

            now = time.time()
            h, w = frame.shape[:2]
            frame_area = float(h * w)
            infer_frame, _luma = preprocess_noir_frame(frame, self.gray_infer)
            res = self.model.predict(
                infer_frame, device=self.device, conf=CONF_THRESH, imgsz=640, classes=[0], verbose=False
            )[0]

            best_person = None
            best_person_area = 0.0
            raw_risk = 0
            danger_label = ''
            danger_metric = 0.0

            for box in res.boxes:
                cls_id = int(box.cls[0].item())
                if cls_id != 0:
                    continue
                conf = float(box.conf[0].item())
                x1, y1, x2, y2 = [int(v) for v in box.xyxy[0].tolist()]
                bw = max(1, x2 - x1)
                bh = max(1, y2 - y1)
                cx = 0.5 * (x1 + x2)
                norm_x = abs(cx - 0.5 * w) / (0.5 * w)
                h_ratio = bh / float(h)
                area_ratio = (bw * bh) / frame_area

                # 極小枠・画面最外周の誤検知を除外
                is_valid_person = (
                    area_ratio >= MIN_PERSON_AREA
                    and h_ratio >= MIN_PERSON_H
                    and norm_x <= MAX_PERSON_NORM_X
                )
                if not is_valid_person:
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (140, 140, 140), 1)
                    cv2.putText(frame, f'ign {conf:.2f} A:{area_ratio:.2f}', (x1, max(16, y1 - 4)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.42, (140, 140, 140), 1, cv2.LINE_AA)
                    continue

                if norm_x <= CORRIDOR_X_LIMIT:
                    box_risk = 2 if area_ratio >= PERSON_DANGER_AREA else (1 if area_ratio >= PERSON_WARN_AREA else 0)
                    if box_risk > raw_risk or (box_risk == raw_risk and box_risk > 0 and area_ratio > danger_metric):
                        raw_risk = box_risk
                        danger_label = 'person'
                        danger_metric = area_ratio

                cv2.rectangle(frame, (x1, y1), (x2, y2), (0, 220, 0), 2)
                cv2.putText(frame, f'person {conf:.2f} A:{area_ratio:.2f}', (x1, max(18, y1 - 6)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 220, 0), 1, cv2.LINE_AA)

                if area_ratio > best_person_area:
                    best_person_area = area_ratio
                    best_person = (x1, y1, x2, y2, area_ratio, conf)

            if raw_risk == 2:
                self.danger_streak += 1
            else:
                self.danger_streak = 0

            if self.danger_streak >= 3:
                risk = 2
                if now - self.last_danger_log_ts >= 2.0:
                    self.last_danger_log_ts = now
                    self.get_logger().warn(f'[DANGER TRIGGER] label={danger_label} metric={danger_metric:.2f}')
            elif raw_risk >= 1:
                risk = 1
            else:
                risk = 0

            if best_person is not None:
                self.person_streak += 1
            else:
                self.person_streak = 0

            is_hold = False
            confirmed_person = best_person if self.person_streak >= PERSON_CONFIRM_FRAMES else None
            if confirmed_person is not None:
                self.last_person = confirmed_person
                self.last_person_ts = now
                active_person = confirmed_person
            elif self.last_person is not None and (now - self.last_person_ts) <= 0.35:
                active_person = self.last_person
                is_hold = True
            else:
                active_person = None

            lx, az = 0.0, 0.0
            err_x = 0.0
            p_area = 0.0
            p_conf = 0.0
            if active_person is not None:
                x1, y1, x2, y2, p_area = active_person[:5]
                p_conf = float(active_person[5]) if len(active_person) >= 6 else 1.0
                cx = 0.5 * (x1 + x2)
                cy = 0.5 * (y1 + y2)
                err_x = (cx - 0.5 * w) / (0.5 * w)

                if abs(err_x) > DEADBAND_X:
                    az = apply_deadband_comp(-err_x * 1.15, MIN_DRIVE, MAX_YAW_RATE)
                    if is_hold:
                        az *= 0.8

                if not is_hold:
                    if p_area < TARGET_AREA_MIN and risk == 0:
                        raw_lx = (TARGET_AREA_MIN - p_area) * 8.0
                        lx = apply_deadband_comp(raw_lx, MIN_DRIVE, MAX_FWD_SPEED)
                    elif p_area > TARGET_AREA_MAX:
                        raw_lx = (TARGET_AREA_MAX - p_area) * 8.0
                        lx = apply_deadband_comp(raw_lx, MIN_DRIVE, MAX_FWD_SPEED)

                if not is_hold:
                    cv2.rectangle(frame, (x1, y1), (x2, y2), (255, 160, 0), 3)
                    cv2.circle(frame, (int(cx), int(cy)), 6, (255, 160, 0), -1)
                    cv2.line(frame, (w // 2, h // 2), (int(cx), int(cy)), (255, 160, 0), 2)

            margin_x = int(0.5 * w * (1.0 - CORRIDOR_X_LIMIT))
            cv2.line(frame, (margin_x, 38), (margin_x, h - 4), (180, 180, 180), 1)
            cv2.line(frame, (w - margin_x, 38), (w - margin_x, h - 4), (180, 180, 180), 1)
            cv2.drawMarker(frame, (w // 2, h // 2), (255, 255, 255), cv2.MARKER_CROSS, 20, 1)

            banner_cfg = {
                0: ((0, 150, 0), f'SAFE (A:{p_area:.2f})'),
                1: ((0, 165, 255), f'WARNING ({danger_label} {danger_metric:.2f})'),
                2: ((0, 0, 220), f'DANGER E-STOP ({danger_label} {danger_metric:.2f})'),
            }
            bg, title = banner_cfg[risk]
            cv2.rectangle(frame, (0, 0), (w, 34), bg, -1)
            fps = 1.0 / max(1e-3, time.time() - now)
            cv2.putText(frame, f'{title} | vX:{lx:+.2f} yaw:{az:+.2f} | {fps:.1f} FPS',
                        (10, 24), cv2.FONT_HERSHEY_SIMPLEX, 0.56, (255, 255, 255), 2, cv2.LINE_AA)

            m_risk = Int32(); m_risk.data = risk
            self.pub_risk.publish(m_risk)

            m_vel = Twist()
            m_vel.linear.x = float(lx)
            m_vel.angular.z = float(az)
            self.pub_vel.publish(m_vel)

            m_st = String()
            m_st.data = json.dumps({
                'risk': risk, 'person': (confirmed_person is not None),
                'area': round(p_area, 3), 'conf': round(p_conf, 3), 'err_x': round(err_x, 3),
                'lx': round(lx, 3), 'az': round(az, 3), 'fps': round(fps, 1),
            })
            self.pub_status.publish(m_st)

            img_msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
            img_msg.header.stamp = self.get_clock().now().to_msg()
            img_msg.header.frame_id = 'tello_camera_frame'
            self.pub_debug.publish(img_msg)


def main(args=None):
    rclpy.init(args=args)
    node = TelloVisionNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass
