import json
import math
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, Int32, String

# --- 160°広角レンズ・旋回/前後分離型 追従パラメータ (遠方対応) ---
AREA_HOLD_MIN = 0.130       # 約0.70m: これ未満(遠方含む)で前進接近
AREA_HOLD_MAX = 0.240       # 約0.50m: これ超過で後退
AREA_LENS_LIMIT = 0.500     # レンズ至近距離: 真っ直ぐ後退離脱
MIN_VALID_AREA = 0.015      # 遠方人物(3~5m+)も追従対象に含める

MAX_FWD_MPS = 0.32
MIN_FWD_MPS = 0.10
MAX_BACK_MPS = 0.32
MIN_BACK_MPS = 0.12

DEADBAND_X = 0.07
TURN_ONLY_ERR_X = 0.28      # 横ズレが大きい間は vx=0 でその場旋回に専念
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

# --- 8x8 ToF 障害物回避パラメータ (41s安定飛行実績値) ---
TOF_TIMEOUT_S = 1.00
TOF_BACK_M = 0.38           # 緊急後退しきい値
TOF_STOP_M = 0.52           # 前進停止しきい値
TOF_SLOW_M = 0.85           # 前進減速開始しきい値
TOF_DODGE_M = 0.55          # 左右障害物スライド開始しきい値
TOF_DODGE_MARGIN_M = 0.20   # 反対側がこれ以上空いていればスライド
TOF_BACK_VX = -0.16         # 後退速度 [m/s]
TOF_DODGE_VY = 0.18         # 横回避速度 [m/s] (+Y:左, -Y:右)
TOF_REAR_STOP_M = 0.45      # 後方VL53L8CX 後退停止しきい値 [m]
TOF_REAR_SLOW_M = 0.75      # 後方VL53L8CX 後退減速開始しきい値 [m]
TOF_FRONT_OVERLOAD_HOLD_S = 0.40  # TMF8829 至近過負荷(0x08)直後の<1cm抜け保持 [s]

# --- 距離無制限・矛盾検知型 ゴーストフィルタ ---
TOF_FOV_ERR_X_MAX = 0.42    # VL53L8CX水平FOV(±22.5°)に対応する|err_x|範囲
CAM_AREA_DIST_K = 0.33      # 160°カメラ校正係数: d_cam = K / sqrt(area)
CLOSE_CHECK_MIN_AREA = 0.12 # この面積以上(推定<=1.0m)の近距離枠のみToF矛盾チェックを実施
GHOST_TOF_MIN_M = 2.20      # 近距離枠なのにToFがこれ以上遠ければガラス透過虚像と判定
GHOST_RATIO_MAX = 2.20      # d_tof / d_cam の許容倍率
CONF_ACQUIRE_MIN = 0.40     # 新規捕捉に必要なYOLO信頼度 (遠方人物を拾いやすい値)
CONF_TRACK_MIN = 0.28       # ロック維持に必要なYOLO信頼度
CONFIRM_FRAMES = 3          # 新規捕捉に必要な連続有効フレーム数
JUMP_LOCK_WINDOW_S = 1.20   # 空間ゲーティング有効時間
JUMP_ERR_X_MAX = 0.55       # ロック中に急変を許容する最大Δerr_x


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
        self.create_subscription(String, "/drone/tof_front/status", self.on_tof_front_status, 10)
        self.create_subscription(String, "/drone/tof/status", self.on_tof_rear_status, 10)
        self.create_subscription(Bool, "/drone/follow_enable", self.on_enable, 10)
        self.create_subscription(String, "/drone/state", self.on_state, 10)

        self.enabled = False
        self.armed = False
        self.mode = "UNKNOWN"
        self.risk = 0

        self.person_detected = False
        self.area = 0.0
        self.err_x = 0.0
        self.conf = 0.0
        self.raw_area = 0.0
        self.raw_err_x = 0.0
        self.raw_conf = 0.0
        self.confirm_streak = 0
        self.last_reject_tag = ""
        self.last_reject_ts = 0.0

        self.last_edge_dir = 0.0
        self.last_edge_ts = 0.0
        self.last_vision_ts = 0.0
        self.last_person_ts = 0.0
        self.last_close_ts = 0.0
        self.last_log_ts = 0.0

        # 前方 ToF (TMF8829 16x16: /drone/tof_front/status)
        self.tof_left_m = 6.0
        self.tof_center_m = 6.0
        self.tof_right_m = 6.0
        self.tof_min_m = 6.0
        self.tof_cols_m = [6.0] * 8
        self.tof_front_fstat = 0
        self.last_tof_ts = 0.0
        self.last_front_close_ts = 0.0

        # 後方 ToF (VL53L8CX 8x8: /drone/tof/status)
        self.rear_left_m = 4.0
        self.rear_center_m = 4.0
        self.rear_right_m = 4.0
        self.rear_min_m = 4.0
        self.last_rear_ts = 0.0

        self.create_timer(0.10, self.on_timer_10hz)
        self.get_logger().info(
            f"Drone Follow Node ready (Dual-ToF: Front TMF8829 16x16 / Rear VL53L8CX 8x8 Interlock: "
            f"f_stop<{TOF_STOP_M}m f_back<{TOF_BACK_M}m r_stop<{TOF_REAR_STOP_M}m "
            f"minA={MIN_VALID_AREA} conf>={CONF_ACQUIRE_MIN} confirm={CONFIRM_FRAMES}f)"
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
            self.confirm_streak = 0
            self._emit("[FOLLOW] ENABLED (Long-Range Follow + 8x8 ToF Avoidance ON)")
        else:
            self.enabled = False
            self._send_stop()
            self._emit("[FOLLOW] DISABLED -> Hover brake")

    def on_risk(self, msg: Int32):
        self.risk = int(msg.data)

    def on_tof_front_status(self, msg: String):
        try:
            d = json.loads(msg.data)
            now = time.time()
            l_m = float(d.get("left_m", 6.0))
            c_m = float(d.get("center_m", 6.0))
            r_m = float(d.get("right_m", 6.0))
            min_m = float(d.get("min_m", min(l_m, c_m, r_m)))
            fstat = int(d.get("frame_status", 0))

            # 至近(12cm未満)で過負荷警告(0x08)が出た直後に<1cm抜けで遠方値へ跳んだ場合を短期保持
            if min_m < 0.12 and (fstat & 0x08):
                self.last_front_close_ts = now
            elif min_m >= 5.5 and (fstat & 0x08) and (now - self.last_front_close_ts) <= TOF_FRONT_OVERLOAD_HOLD_S:
                c_m = min(c_m, 0.10)
                min_m = 0.10

            self.tof_left_m = l_m
            self.tof_center_m = c_m
            self.tof_right_m = r_m
            self.tof_min_m = min_m
            self.tof_front_fstat = fstat
            cols = d.get("cols_m")
            if isinstance(cols, list) and len(cols) == 8:
                self.tof_cols_m = [float(v) for v in cols]
            else:
                self.tof_cols_m = [l_m, l_m, l_m, c_m, c_m, r_m, r_m, r_m]
            self.last_tof_ts = now
        except Exception:
            pass

    def on_tof_rear_status(self, msg: String):
        try:
            d = json.loads(msg.data)
            l_m = float(d.get("left_m", 4.0))
            c_m = float(d.get("center_m", 4.0))
            r_m = float(d.get("right_m", 4.0))
            self.rear_left_m = l_m
            self.rear_center_m = c_m
            self.rear_right_m = r_m
            self.rear_min_m = float(d.get("min_m", min(l_m, c_m, r_m)))
            self.last_rear_ts = time.time()
        except Exception:
            pass

    def _tof_dist_for_err_x(self, err_x: float) -> float:
        u = (err_x + TOF_FOV_ERR_X_MAX) / (2.0 * TOF_FOV_ERR_X_MAX)
        col = max(0, min(7, int(round(u * 7.0))))
        c0 = max(0, col - 1)
        c1 = min(7, col + 1)
        return min(self.tof_cols_m[c0 : c1 + 1])

    def _check_ghost(self, area: float, err_x: float, conf: float, now: float) -> str:
        """遠方人物を阻害しない範囲で、明らかな虚像・ノイズのみ棄却する"""
        is_locked = (now - self.last_person_ts) <= JUMP_LOCK_WINDOW_S

        # 1. 極小ノイズのみカット (遠方人物 A>=0.015 は通す)
        if area < MIN_VALID_AREA:
            return f"GHOST_SMALL(A={area:.2f})"

        # 2. 信頼度チェック
        req_conf = CONF_TRACK_MIN if is_locked else CONF_ACQUIRE_MIN
        if conf < req_conf:
            return f"GHOST_CONF({conf:.2f}<{req_conf:.2f})"

        # 3. 近距離限定 ToF 矛盾チェック (遠方 A<0.12 には一切干渉しない)
        tof_alive = (now - self.last_tof_ts) <= TOF_TIMEOUT_S
        if tof_alive and abs(err_x) <= TOF_FOV_ERR_X_MAX and area >= CLOSE_CHECK_MIN_AREA:
            d_cam = CAM_AREA_DIST_K / math.sqrt(area)
            d_tof = self._tof_dist_for_err_x(err_x)
            if d_tof >= max(GHOST_TOF_MIN_M, d_cam * GHOST_RATIO_MAX):
                return f"GHOST_TOF(cam={d_cam:.2f},tof={d_tof:.2f})"

        # 4. ロック中の別位置へのIDジャンプ防止 (空間ゲーティング)
        if is_locked and abs(err_x - self.err_x) > JUMP_ERR_X_MAX and area < (self.area * 0.65):
            return f"GHOST_JUMP(dx={abs(err_x - self.err_x):.2f})"

        return ""

    def on_vision_status(self, msg: String):
        try:
            d = json.loads(msg.data)
            now = time.time()
            self.last_vision_ts = now
            has_p = bool(d.get("person", False))
            area = float(d.get("area", 0.0))
            err_x = float(d.get("err_x", 0.0))
            conf = float(d.get("conf", 1.0))

            self.raw_area = area if has_p else 0.0
            self.raw_err_x = err_x if has_p else 0.0
            self.raw_conf = conf if has_p else 0.0

            if not has_p:
                self.person_detected = False
                self.confirm_streak = 0
                return

            reject = self._check_ghost(area, err_x, conf, now)
            if reject:
                self.person_detected = False
                self.confirm_streak = 0
                self.last_reject_tag = reject
                self.last_reject_ts = now
                return

            is_locked = (now - self.last_person_ts) <= PERSON_HOLD_S
            if not is_locked:
                self.confirm_streak += 1
                if self.confirm_streak < CONFIRM_FRAMES:
                    self.last_reject_tag = f"WAIT_CONFIRM({self.confirm_streak}/{CONFIRM_FRAMES})"
                    self.last_reject_ts = now
                    return

            self.person_detected = True
            self.area = area
            self.err_x = err_x
            self.conf = conf
            self.last_person_ts = now
            self.last_reject_tag = ""

            if area >= AREA_HOLD_MAX and abs(err_x) <= 0.35:
                self.last_close_ts = now
            if abs(err_x) >= EDGE_ERR_THRESH:
                self.last_edge_dir = 1.0 if err_x > 0.0 else -1.0
                self.last_edge_ts = now
        except Exception:
            pass

    def _compute_vision_cmd(self, now: float):
        if (now - self.last_vision_ts) > VISION_TIMEOUT_S:
            return 0.0, 0.0, "TIMEOUT"

        if (now - self.last_person_ts) > PERSON_HOLD_S or self.area < MIN_VALID_AREA:
            if (now - self.last_close_ts) <= BLIND_RETREAT_S:
                return -BLIND_RETREAT_MPS, 0.0, "BLIND_RETREAT"
            if self.last_edge_dir != 0.0 and (now - self.last_edge_ts) <= EDGE_SEARCH_S:
                return 0.0, self.yaw_sign * self.last_edge_dir * EDGE_SEARCH_YAW, "EDGE_SEARCH"
            if self.last_reject_tag and (now - self.last_reject_ts) <= 0.6:
                return 0.0, 0.0, self.last_reject_tag
            return 0.0, 0.0, "SEARCH_HOVER"

        az = 0.0
        abs_ex = abs(self.err_x)
        if abs_ex > DEADBAND_X:
            mag = min(MAX_YAW_RAD, (abs_ex - DEADBAND_X) * YAW_SLOPE)
            sign_ex = 1.0 if self.err_x > 0.0 else -1.0
            az = self.yaw_sign * sign_ex * mag

        if self.area >= AREA_LENS_LIMIT:
            return -MAX_BACK_MPS, 0.0, "TOO_CLOSE_BACK"

        if abs_ex > TURN_ONLY_ERR_X:
            return 0.0, az, "TURN_IN_PLACE"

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

        return vx, az, tag

    def _apply_tof_avoidance(self, vx: float, az: float, tag: str, now: float):
        vy = 0.0
        extra_tags = []

        # 1. 前方 ToF (TMF8829 16x16) による減速・停止・後退・横回避
        if (now - self.last_tof_ts) <= TOF_TIMEOUT_S:
            L, C, R = self.tof_left_m, self.tof_center_m, self.tof_right_m
            min_m = min(L, C, R)

            if min_m < TOF_BACK_M:
                vx = min(vx, TOF_BACK_VX)
                az = 0.0
                tag = f"TOF_BACK({min_m:.2f}m)"
            elif C < TOF_STOP_M or (vx > 0.0 and min_m < TOF_STOP_M):
                if vx > 0.0:
                    vx = 0.0
                extra_tags.append(f"TOF_STOP({min(C, min_m):.2f}m)")
            elif vx > 0.0 and C < TOF_SLOW_M:
                scale = max(0.25, (C - TOF_STOP_M) / max(0.05, TOF_SLOW_M - TOF_STOP_M))
                vx *= scale
                extra_tags.append(f"TOF_SLOW({C:.2f}m)")

            if L < TOF_DODGE_M and R > (L + TOF_DODGE_MARGIN_M):
                vy = -TOF_DODGE_VY
                extra_tags.append("DODGE_R")
            elif R < TOF_DODGE_M and L > (R + TOF_DODGE_MARGIN_M):
                vy = +TOF_DODGE_VY
                extra_tags.append("DODGE_L")
        else:
            extra_tags.append("F_TOF_STALE")

        # 2. 後方 ToF (VL53L8CX 8x8) による後退時インターロック
        if (now - self.last_rear_ts) <= TOF_TIMEOUT_S:
            r_min = self.rear_min_m
            if vx < 0.0:
                if r_min < TOF_REAR_STOP_M:
                    vx = 0.0
                    extra_tags.append(f"REAR_STOP({r_min:.2f}m)")
                elif r_min < TOF_REAR_SLOW_M:
                    r_scale = max(0.25, (r_min - TOF_REAR_STOP_M) / max(0.05, TOF_REAR_SLOW_M - TOF_REAR_STOP_M))
                    vx *= r_scale
                    extra_tags.append(f"REAR_SLOW({r_min:.2f}m)")
        elif vx < 0.0:
            vx = 0.0
            extra_tags.append("R_TOF_STALE")

        if extra_tags:
            tag = f"{tag}+{'+'.join(extra_tags)}"
        return vx, vy, az, tag

    def on_timer_10hz(self):
        now = time.time()
        vx, az, tag = self._compute_vision_cmd(now)
        vx, vy, az, tag = self._apply_tof_avoidance(vx, az, tag, now)

        if now - self.last_log_ts >= 1.0:
            self.last_log_ts = now
            state_str = "ACTIVE" if (self.enabled and self.armed and self.mode == "GUIDED") else "STANDBY"
            hold_active = self.person_detected or (
                (now - self.last_person_ts) <= PERSON_HOLD_S and self.area >= MIN_VALID_AREA
            )
            disp_a = self.area if hold_active else self.raw_area
            disp_ex = self.err_x if hold_active else self.raw_err_x
            disp_c = self.conf if hold_active else self.raw_conf
            hold_tag = "(H)" if (hold_active and not self.person_detected) else ""
            f_str = (
                f"F(L={self.tof_left_m:.2f},C={self.tof_center_m:.2f},R={self.tof_right_m:.2f})"
                if (now - self.last_tof_ts) <= TOF_TIMEOUT_S else "F(STALE)"
            )
            r_str = (
                f"R({self.rear_min_m:.2f})"
                if (now - self.last_rear_ts) <= TOF_TIMEOUT_S else "R(STALE)"
            )
            self.get_logger().info(
                f"[{state_str}:{tag}] area={disp_a:.2f}{hold_tag} err_x={disp_ex:+.2f} conf={disp_c:.2f} "
                f"{f_str} {r_str} "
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
