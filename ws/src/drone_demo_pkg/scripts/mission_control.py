#!/usr/bin/env python3
"""
mission_control.py — 全自動任務協調器
v3.0：整合 MinSnap 軌跡追蹤 + CBF 安全監控

狀態機流程：
  IDLE → TAKEOFF → WAIT_PLAN → NAVIGATE_AVOID → REPLANNING
                                      ↓
                                APPROACH_PAD → LAND_APRILTAG → DONE

各狀態說明：
  IDLE            : 等待啟動指令
  TAKEOFF         : 起飛到巡航高度 1.8m
  WAIT_PLAN       : 觸發 rrt_planner，等待 MinSnap 軌跡就緒
  NAVIGATE_AVOID  : 追蹤 /planner/current_setpoint，疊加 feedforward 速度
                    CBF WARNING → 縮速 0.3x；CBF BRAKE → 切 REPLANNING
  REPLANNING      : 等待 rrt_planner 重規劃完成後回到 NAVIGATE_AVOID
  APPROACH_PAD    : 到達降落平台上方，關閉避障，精確 hover（不修改）
  LAND_APRILTAG   : 交給 apriltag_landing.py 執行精準降落（不修改）
  DONE            : 任務完成（不修改）

控制架構（NAVIGATE_AVOID 段）
------------------------------
  e_x       = current_pos - target_pos        （世界座標位置誤差）
  v_d_world = -Kx * e_x + target_vel          （比例 + feedforward）
  v_d_body  = Rz(ψ)^T * v_d_world             （機體座標系投影）
  ω_z_cmd   = -kR * e_R_z - kΩ * ω̂_z        （SO(3) yaw 控制）
  CBF WARNING: v_d_body *= 0.3
  CBF BRAKE:   停止發布，切換 REPLANNING
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
import numpy as np
import math

from geometry_msgs.msg import Twist, Pose, PoseStamped, TwistStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool, String, Empty


# ─── SE(3) 輔助函數 ──────────────────────────────────────────────────────────

def quat_to_Rz(qw: float, qx: float, qy: float, qz: float):
    yaw = math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz)
    )
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return R, yaw


def Rz(psi: float) -> np.ndarray:
    c, s = math.cos(psi), math.sin(psi)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def so3_attitude_error(R: np.ndarray, R_d: np.ndarray) -> np.ndarray:
    skew = R_d.T @ R - R.T @ R_d
    return 0.5 * np.array([skew[2, 1], skew[0, 2], skew[1, 0]])


def normalize_angle(a: float) -> float:
    while a >  math.pi: a -= 2.0 * math.pi
    while a < -math.pi: a += 2.0 * math.pi
    return a


# ─── 任務參數 ────────────────────────────────────────────────────────────────
CRUISE_HEIGHT     = 1.8   # 巡航高度 (m)
TARGET_X          = 22.0  # 目標 X（降落平台）
TARGET_Y          = 0.0   # 目標 Y
NAV_SPEED         = 1.0   # 巡航最大速度 (m/s)
APPROACH_RADIUS   = 2.5   # APPROACH_PAD 精確接近段的進入距離 (m)（保留給 do_approach 參考）
GOAL_APPROACH_R   = 1.0   # NAVIGATE_AVOID 切換到 APPROACH_PAD 的距離 (m)
TAKEOFF_TIMEOUT   = 30.0  # 起飛最大等待秒數（含 3s 穩定期）
LANDING_TIMEOUT   = 120.0 # 降落最大等待秒數
WAIT_PLAN_TIMEOUT = 30.0  # WAIT_PLAN 超時秒數
REPLAN_TIMEOUT    = 30.0  # REPLANNING 超時秒數
HEIGHT_TOL        = 0.3   # 高度容許誤差 (m)，用於 APPROACH_PAD
TAKEOFF_Z_TOL     = 0.1   # 起飛穩定判斷誤差 (m)
TAKEOFF_STABLE_T  = 3.0   # 穩定在巡航高度需持續秒數
CBF_WARN_SCALE    = 0.3   # CBF WARNING 時速度縮放係數

# ── SE(3) 控制器增益 ─────────────────────────────────────────────────────────
KX          = 1.0
KZ          = 1.0
KZ_I        = 0.08
K_R         = 1.2
K_OMEGA     = 0.35
MAX_YAW_RATE = 1.0
MAX_VZ       = 0.4
SLOWDOWN_R   = 3.0
MIN_SPEED    = 0.15
E_Z_INT_LIM  = 0.5

# ─── 狀態定義 ────────────────────────────────────────────────────────────────
class State:
    IDLE           = "IDLE"
    TAKEOFF        = "TAKEOFF"
    WAIT_PLAN      = "WAIT_PLAN"
    NAVIGATE_AVOID = "NAVIGATE_AVOID"
    REPLANNING     = "REPLANNING"
    APPROACH_PAD   = "APPROACH_PAD"
    LAND_APRILTAG  = "LAND_APRILTAG"
    DONE           = "DONE"
    ABORT          = "ABORT"


class MissionControlNode(Node):

    def __init__(self):
        super().__init__('mission_control')

        # ── Publishers ─────────────────────────────────────────────────────
        self.pub_cmd           = self.create_publisher(Twist,  '/simple_drone/cmd_vel',    10)
        self.pub_takeoff       = self.create_publisher(Empty,  '/simple_drone/takeoff',    10)
        self.pub_land          = self.create_publisher(Empty,  '/simple_drone/land',       10)
        self.pub_avoid_en      = self.create_publisher(Bool,   '/avoidance/enable',        10)
        self.pub_run_landing   = self.create_publisher(Bool,   '/mission/run_landing',     10)
        self.pub_status        = self.create_publisher(String, '/mission/status',          10)
        self.pub_planner_start = self.create_publisher(Bool,   '/planner/start',           10)
        self.pub_actual_path   = self.create_publisher(Path,   '/mission/actual_path',     10)

        # ── Subscribers ────────────────────────────────────────────────────
        _best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.sub_pose    = self.create_subscription(
            Pose, '/simple_drone/gt_pose', self.pose_cb, _best_effort)
        self.sub_avoid   = self.create_subscription(
            String, '/avoidance/status', self.avoid_status_cb, 10)
        self.sub_landing = self.create_subscription(
            String, '/landing/status', self.landing_status_cb, 10)
        self.sub_start   = self.create_subscription(
            Bool, '/mission/start', self.start_cb, 10)

        # planner 訂閱
        self.sub_traj_ready = self.create_subscription(
            Bool, '/planner/trajectory_ready', self.traj_ready_cb, 10)
        self.sub_setpoint   = self.create_subscription(
            PoseStamped, '/planner/current_setpoint', self.setpoint_cb, 10)
        self.sub_velocity   = self.create_subscription(
            TwistStamped, '/planner/current_velocity', self.velocity_cb, 10)

        # CBF 訂閱
        self.sub_cbf_brake  = self.create_subscription(
            Bool, '/cbf/brake', self.cbf_brake_cb, 10)
        self.sub_cbf_status = self.create_subscription(
            String, '/cbf/status', self.cbf_status_cb, 10)

        # ── 狀態 ───────────────────────────────────────────────────────────
        self.state          = State.IDLE
        self.pos            = np.zeros(3)
        self.R              = np.eye(3)
        self.yaw            = 0.0
        self.avoid_active   = False
        self.landing_done   = False
        self.state_timer    = 0.0

        # SE(3) 控制器內部狀態
        self._yaw_prev  = None
        self._e_z_int   = 0.0
        self._stable_z_t = 0.0   # 高度穩定計時器 (s)

        # planner 狀態
        self._traj_ready  = False
        self._setpoint    = None          # np.ndarray [x, y, z] 或 None
        self._target_vel  = np.zeros(3)   # feedforward 速度（世界座標）

        # CBF 狀態
        self._cbf_brake  = False
        self._cbf_status = "SAFE"

        # 已走軌跡累積
        self._actual_path = Path()
        self._actual_path.header.frame_id = 'world'

        # ── 主控制 loop (10Hz) ─────────────────────────────────────────────
        self.loop_timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info("Mission Control 啟動（v3.0）")
        self.get_logger().info("   發布 /mission/start true 開始全自動任務")
        self.get_logger().info(f"   目標位置: ({TARGET_X}, {TARGET_Y}, landing)")

    # ── Callbacks ──────────────────────────────────────────────────────────

    def pose_cb(self, msg: Pose):
        self.pos[0] = msg.position.x
        self.pos[1] = msg.position.y
        self.pos[2] = msg.position.z
        q = msg.orientation
        self.R, self.yaw = quat_to_Rz(q.w, q.x, q.y, q.z)

        stamp = self.get_clock().now().to_msg()
        ps = PoseStamped()
        ps.header.frame_id = 'world'
        ps.header.stamp = stamp
        ps.pose = msg
        self._actual_path.header.stamp = stamp
        self._actual_path.poses.append(ps)
        self.pub_actual_path.publish(self._actual_path)

    def avoid_status_cb(self, msg: String):
        parts = dict(p.split('=') for p in msg.data.split('|') if '=' in p)
        self.avoid_active = parts.get('active', 'False') == 'True'

    def landing_status_cb(self, msg: String):
        if 'DONE' in msg.data or 'LANDED' in msg.data:
            self.landing_done = True

    def start_cb(self, msg: Bool):
        if msg.data and self.state == State.IDLE:
            self.get_logger().info("任務開始！")
            self.transition(State.TAKEOFF)

    def traj_ready_cb(self, msg: Bool):
        if msg.data:
            self._traj_ready = True

    def setpoint_cb(self, msg: PoseStamped):
        self._setpoint = np.array([
            msg.pose.position.x,
            msg.pose.position.y,
            msg.pose.position.z,
        ])

    def velocity_cb(self, msg: TwistStamped):
        self._target_vel = np.array([
            msg.twist.linear.x,
            msg.twist.linear.y,
            msg.twist.linear.z,
        ])

    def cbf_brake_cb(self, msg: Bool):
        self._cbf_brake = msg.data

    def cbf_status_cb(self, msg: String):
        self._cbf_status = msg.data

    # ── 狀態機主迴圈 ───────────────────────────────────────────────────────

    def control_loop(self):
        self.state_timer += 0.1

        if   self.state == State.IDLE:           self.do_idle()
        elif self.state == State.TAKEOFF:         self.do_takeoff()
        elif self.state == State.WAIT_PLAN:       self.do_wait_plan()
        elif self.state == State.NAVIGATE_AVOID:  self.do_navigate()
        elif self.state == State.REPLANNING:      self.do_replanning()
        elif self.state == State.APPROACH_PAD:    self.do_approach()
        elif self.state == State.LAND_APRILTAG:   self.do_land_apriltag()
        elif self.state == State.DONE:            self.do_done()
        elif self.state == State.ABORT:           self.do_abort()

        status = String()
        status.data = (
            f"state={self.state}|"
            f"pos={self.pos[0]:.1f},{self.pos[1]:.1f},{self.pos[2]:.1f}|"
            f"t={self.state_timer:.1f}s"
        )
        self.pub_status.publish(status)

    # ── 各狀態處理 ─────────────────────────────────────────────────────────

    def do_idle(self):
        pass

    def do_takeoff(self):
        if self.state_timer < 0.5:
            self.get_logger().info("起飛中...")
            self.pub_takeoff.publish(Empty())

        if self.state_timer >= 1.0:
            # 比例控制爬升：靠近目標自動減速，避免衝過頭
            e_z = CRUISE_HEIGHT - self.pos[2]
            vz  = float(np.clip(2.0 * e_z, -0.5, 0.5))
            cmd = Twist()
            cmd.linear.z = vz
            self.pub_cmd.publish(cmd)

            # 高度在 CRUISE_HEIGHT ± TAKEOFF_Z_TOL 內才開始計時
            if abs(e_z) <= TAKEOFF_Z_TOL:
                self._stable_z_t += 0.1
                self.get_logger().info(
                    f"高度穩定中 z={self.pos[2]:.2f}m "
                    f"({self._stable_z_t:.1f}/{TAKEOFF_STABLE_T}s)", throttle_duration_sec=1.0)
            else:
                self._stable_z_t = 0.0  # 高度跑掉就重置

            if self._stable_z_t >= TAKEOFF_STABLE_T:
                self.get_logger().info(
                    f"巡航高度確認 z={self.pos[2]:.2f}m，穩定 {TAKEOFF_STABLE_T}s，出發")
                self.transition(State.WAIT_PLAN)

        if self.state_timer > TAKEOFF_TIMEOUT:
            self.get_logger().error("起飛超時！")
            self.transition(State.ABORT)

    def do_wait_plan(self):
        # 確認 Gazebo 已就緒（pose 非零才代表 drone 已 spawn）
        if not np.any(self.pos):
            if self.state_timer % 5.0 < 0.15:
                self.get_logger().info("等待 Gazebo 就緒（尚未收到 gt_pose）...")
            return

        # 進入後第一個有效 tick 發送規劃啟動指令
        if self.state_timer < 0.15:
            msg = Bool(); msg.data = True
            self.pub_planner_start.publish(msg)
            self.get_logger().info("已觸發規劃，等待軌跡就緒...")

        if self._traj_ready:
            self.get_logger().info("軌跡就緒，開始導航")
            self.transition(State.NAVIGATE_AVOID)
            return

        # 等待期間持續發零速，防止 drone 因慣性繼續爬升
        self.pub_cmd.publish(Twist())

        if self.state_timer > WAIT_PLAN_TIMEOUT:
            self.get_logger().error(
                f"WAIT_PLAN 超時 ({WAIT_PLAN_TIMEOUT}s)，繼續等待..."
            )
            self.state_timer = 0.0

    def do_navigate(self):
        """
        MinSnap 軌跡追蹤 + CBF 整合

        控制律：
          e_x       = current_pos - setpoint
          v_d_world = -Kx * e_x + target_vel   （feedforward 疊加）
          v_d_body  = Rz(ψ)^T * v_d_world
          CBF WARNING → v_d_body *= 0.3
          CBF BRAKE   → 停止發布，切 REPLANNING
        """
        # CBF BRAKE 優先處理
        if self._cbf_brake:
            self.pub_cmd.publish(Twist())
            self.get_logger().warn("CBF BRAKE 觸發，切換 REPLANNING")
            self.transition(State.REPLANNING)
            return

        # setpoint 尚未收到：懸停等待
        if self._setpoint is None:
            self.pub_cmd.publish(Twist())
            return

        target_pos = self._setpoint
        target_vel = self._target_vel

        # 抵達目標附近 → 切換 APPROACH_PAD
        dx   = TARGET_X - self.pos[0]
        dy   = TARGET_Y - self.pos[1]
        dist = math.sqrt(dx**2 + dy**2)
        if dist < GOAL_APPROACH_R:
            self.get_logger().info(f"接近降落平台，dist={dist:.2f}m")
            self.transition(State.APPROACH_PAD)
            return

        # ── SE(3) 控制律 ────────────────────────────────────────────────
        e_x = self.pos - target_pos

        # 水平速度：-Kx * e_x + feedforward，再飽和
        v_d_world = np.array([
            -KX * e_x[0] + target_vel[0],
            -KX * e_x[1] + target_vel[1],
            0.0,
        ])

        speed_scale = min(1.0, dist / SLOWDOWN_R)
        h_speed = float(np.linalg.norm(v_d_world[:2]))
        h_limit = max(MIN_SPEED, NAV_SPEED * speed_scale)
        if h_speed > h_limit:
            v_d_world[:2] *= h_limit / h_speed

        # 高度控制（PI，與 target_pos z 對齊）
        e_z = self.pos[2] - target_pos[2]
        if abs(e_z) < 0.1:
            v_d_world[2] = 0.0
            self._e_z_int = 0.0
        else:
            self._e_z_int = float(np.clip(
                self._e_z_int + e_z * 0.1, -E_Z_INT_LIM, E_Z_INT_LIM))
            v_d_world[2] = float(np.clip(
                -KZ * e_z - KZ_I * self._e_z_int + target_vel[2],
                -MAX_VZ, MAX_VZ))

        # 機體座標系投影
        v_d_body = self.R.T @ v_d_world

        # CBF WARNING：縮速
        if self._cbf_status == "WARNING":
            v_d_body = v_d_body * CBF_WARN_SCALE

        # SO(3) yaw 控制
        yaw_d = math.atan2(dy, dx)
        R_d   = Rz(yaw_d)
        e_R   = so3_attitude_error(self.R, R_d)
        e_R_z = float(e_R[2])

        if self._yaw_prev is not None:
            omega_z_est = normalize_angle(self.yaw - self._yaw_prev) / 0.1
        else:
            omega_z_est = 0.0
        self._yaw_prev = self.yaw

        omega_z_cmd = float(np.clip(
            -K_R * e_R_z - K_OMEGA * omega_z_est,
            -MAX_YAW_RATE, MAX_YAW_RATE
        ))

        cmd = Twist()
        cmd.linear.x  = float(v_d_body[0])
        cmd.linear.y  = float(v_d_body[1])
        cmd.linear.z  = float(v_d_body[2])
        cmd.angular.z = omega_z_cmd
        self.pub_cmd.publish(cmd)

        if self.state_timer % 5.0 < 0.15:
            self.get_logger().info(
                f"導航中 | dist={dist:.1f}m | "
                f"pos=({self.pos[0]:.1f},{self.pos[1]:.1f},{self.pos[2]:.1f}) | "
                f"cbf={self._cbf_status} | e_R_z={e_R_z:.3f}"
            )

    def do_replanning(self):
        """
        等待 rrt_planner 重規劃完成（CBF 已觸發 /planner/replan_request）

        進入時發一次零速（CBF 在冷卻期內也持續發零速，不衝突）。
        收到新的 trajectory_ready 後回到 NAVIGATE_AVOID。
        """
        if self.state_timer < 0.15:
            self.get_logger().info("REPLANNING：等待新軌跡...")

        # 等待期間持續發零速
        self.pub_cmd.publish(Twist())

        if self._traj_ready:
            self.get_logger().info("重規劃完成，恢復導航")
            self.transition(State.NAVIGATE_AVOID)
            return

        if self.state_timer > REPLAN_TIMEOUT:
            self.get_logger().error(
                f"REPLANNING 超時 ({REPLAN_TIMEOUT}s)，繼續等待..."
            )
            self.state_timer = 0.0

    def do_approach(self):
        """
        精確接近段：關閉避障，用 SE(3) 控制器對齊降落平台上方（不修改邏輯）
        """
        if self.state_timer < 0.3:
            en = Bool(); en.data = False
            self.pub_avoid_en.publish(en)
            self._e_z_int = 0.0
            self._yaw_prev = None
            self.get_logger().info("避障已關閉，進入精確接近段")

        e_x = self.pos - np.array([TARGET_X, TARGET_Y, CRUISE_HEIGHT])
        dist_xy = float(np.linalg.norm(e_x[:2]))

        v_d_world = np.array([-KX * e_x[0], -KX * e_x[1], 0.0])
        h_speed = float(np.linalg.norm(v_d_world[:2]))
        if h_speed > 0.5:
            v_d_world[:2] *= 0.5 / h_speed

        e_z = e_x[2]
        if abs(e_z) < 0.1:
            v_d_world[2] = 0.0
            self._e_z_int = 0.0
        else:
            self._e_z_int = float(np.clip(
                self._e_z_int + e_z * 0.1, -E_Z_INT_LIM, E_Z_INT_LIM))
            v_d_world[2] = float(np.clip(
                -KZ * e_z - KZ_I * self._e_z_int, -0.2, 0.2))

        v_d_body = self.R.T @ v_d_world

        R_d   = Rz(0.0)
        e_R_z = float(so3_attitude_error(self.R, R_d)[2])
        if self._yaw_prev is not None:
            omega_z_est = normalize_angle(self.yaw - self._yaw_prev) / 0.1
        else:
            omega_z_est = 0.0
        self._yaw_prev = self.yaw
        omega_z_cmd = float(np.clip(
            -K_R * e_R_z - K_OMEGA * omega_z_est, -0.5, 0.5))

        cmd = Twist()
        cmd.linear.x  = float(v_d_body[0])
        cmd.linear.y  = float(v_d_body[1])
        cmd.linear.z  = float(v_d_body[2])
        cmd.angular.z = omega_z_cmd
        self.pub_cmd.publish(cmd)

        hz = abs(e_x[2])
        if dist_xy < 0.5 and hz < HEIGHT_TOL:
            self.get_logger().info("到達平台上方，啟動 AprilTag 降落")
            self.transition(State.LAND_APRILTAG)

    def do_land_apriltag(self):
        if self.state_timer < 0.3:
            msg = Bool(); msg.data = True
            self.pub_run_landing.publish(msg)
            self.get_logger().info("AprilTag 降落啟動")

        if self.landing_done:
            self.get_logger().info("降落完成！")
            self.transition(State.DONE)

        if self.state_timer > LANDING_TIMEOUT:
            self.get_logger().error("降落超時！")
            self.transition(State.ABORT)

    def do_done(self):
        if self.state_timer < 0.5:
            self.get_logger().info(
                "任務完成！\n"
                f"   起飛 → MinSnap 軌跡穿越 → AprilTag 精準降落\n"
                f"   最終位置: ({self.pos[0]:.2f}, {self.pos[1]:.2f}, {self.pos[2]:.2f})"
            )

    def do_abort(self):
        if self.state_timer < 0.5:
            self.get_logger().error("任務中止！緊急降落")
            self.pub_land.publish(Empty())

    # ── 輔助 ───────────────────────────────────────────────────────────────

    def transition(self, new_state: str):
        self.get_logger().info(f"  狀態切換: {self.state} → {new_state}")
        self.state       = new_state
        self.state_timer = 0.0
        self._e_z_int  = 0.0
        self._yaw_prev = None

        if new_state == State.WAIT_PLAN:
            self._traj_ready = False

        elif new_state == State.NAVIGATE_AVOID:
            en = Bool(); en.data = True
            self.pub_avoid_en.publish(en)

        elif new_state == State.REPLANNING:
            # 重置 ready flag，等待 planner 發布新的 trajectory_ready
            self._traj_ready = False


def main(args=None):
    rclpy.init(args=args)
    node = MissionControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
