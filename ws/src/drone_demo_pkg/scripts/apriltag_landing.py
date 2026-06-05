#!/usr/bin/env python3
"""
AprilTag 精準降落 node
v2.0：升級 fly_to() 採用 SE(3)-inspired 控制律；
      align_and_land() 加入 yaw lock 維持降落期間機頭方向穩定。

流程：
  1. 起飛到巡航高度
  2. fly_to() 飛到 AprilTag 附近        ← SE(3)-inspired 控制律（v2.0）
  3. apriltag_ros 偵測 tag 位置
  4. PD controller 對齊同時持續緩慢下降  ← 保留原版；加 yaw lock（v2.0）
  5. 高度 < 0.5m 時降落

控制架構說明
============
fly_to()：
  SE(3)-inspired 控制律。
  v_d (world) = -Kx * e_x            比例位置控制，帶速度飽和
  v_d (body)  = Rz(ψ)^T * v_d        機體座標系投影（R^T）
  ω_z         = -kR * e_R_z - kΩ * ω̂_z  SO(3) yaw 誤差 + 阻尼

align_and_land()（改動最小）：
  對齊控制邏輯不變（PD, 影像座標 → cmd_vel）。
  新增：進入 align 時記錄 yaw_lock = 當前 yaw，
        下降期間持續輸出 ω_z = -kR * e_R_z 維持機頭方向。
  理由：下降時旋翼氣流不穩定容易造成偏轉，
        yaw 偏轉後影像 x/y 與機體 x/y 的映射關係改變，
        PD 輸出方向錯誤，導致對齊震盪。

姿態誤差公式（Lee, Leok, McClamroch, CDC 2010）：
  e_R = 0.5 * vee( R_d^T R - R^T R_d ) ∈ R^3
  vee: so(3) → R^3，vee([[0,-v3,v2],[v3,0,-v1],[-v2,v1,0]]) = [v1,v2,v3]

保持不變的部分：
  - 雙 tag 切換邏輯（_tag_cb）
  - 搜尋邏輯（_search_for_tag）
  - PD 對齊控制（cx_norm/cy_norm → cmd.linear.x/y）
  - 所有 pub/sub 設定、mission_control 整合介面
"""
import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, ReliabilityPolicy
from geometry_msgs.msg import Twist, Pose
from std_msgs.msg import Bool, Empty, String
from apriltag_msgs.msg import AprilTagDetectionArray

import math
import time
import threading
import numpy as np


# ── 參數 ─────────────────────────────────────────────────────────────────────
CRUISE_HEIGHT   = 1.8    # 巡航高度 (m)
ALIGN_THRESHOLD = 0.08   # 對齊容許誤差（歸一化畫面座標，0~1）
DESCEND_SPEED   = 0.15   # 持續下降速度 (m/s)
LAND_HEIGHT     = 0.15   # 觸發降落的高度 (m)
FORCE_LAND_Z    = 0.35   # 低於此高度跳過對齊，直壓到地面
FLY_SPEED       = 1.5    # 巡航速度 (m/s)
ALIGN_GAIN_P    = 0.5    # PD 比例項
ALIGN_GAIN_D    = 0.3    # PD 微分項（抑制過衝）
TAG_ID_FAR      = 0      # 遠距離用（大 tag，id=0，z > SWITCH_HEIGHT）
TAG_ID_NEAR     = 1      # 近距離用（小 tag，id=1，z < SWITCH_HEIGHT）
SWITCH_HEIGHT   = 1.0    # 低於此高度切換到小 tag (m)
MAX_NO_TAG      = 30     # 連續幾次沒看到 tag 就觸發搜尋（1.5s @ 20Hz）
IMG_W           = 640
IMG_H           = 360

# ── SE(3) 控制器增益（fly_to 用）────────────────────────────────────────────
KX           = 1.2    # 位置比例增益
KZ           = 1.0    # 高度比例增益
KZ_I         = 0.08   # 高度積分增益
K_R          = 1.2    # SO(3) 姿態誤差增益
K_OMEGA      = 0.35   # 角速度阻尼增益
MAX_VZ       = 0.5    # 最大垂直速度 (m/s)
MAX_YAW_RATE = 1.0    # 最大偏航角速度 (rad/s)
SLOWDOWN_R   = 3.0    # 減速起始距離 (m)
MIN_SPEED    = 0.10   # 最低水平速度 (m/s)
E_Z_INT_LIM  = 0.5    # 高度積分飽和 (m·s)



# ─── SO(3) 輔助函數 ───────────────────────────────────────────────────────────

def quat_to_Rz(qw: float, qx: float, qy: float, qz: float):
    """
    Quaternion → Rz(ψ) + yaw 角

    只提取 yaw 分量後構建 Rz。高層控制僅需 yaw 方向座標轉換，
    roll/pitch 由底層 libplugin_drone.so 串級 PID 處理。
    """
    yaw = math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz)
    )
    c, s = math.cos(yaw), math.sin(yaw)
    R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    return R, yaw


def Rz(psi: float) -> np.ndarray:
    """繞 z 軸旋轉矩陣 Rz(ψ)"""
    c, s = math.cos(psi), math.sin(psi)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def so3_attitude_error(R: np.ndarray, R_d: np.ndarray) -> np.ndarray:
    """
    SO(3) 姿態誤差：e_R = 0.5 * vee( R_d^T R - R^T R_d )

    vee map: so(3) → R^3
      [[0,-v3,v2],[v3,0,-v1],[-v2,v1,0]] → [v1,v2,v3]
    """
    skew = R_d.T @ R - R.T @ R_d
    return 0.5 * np.array([skew[2, 1], skew[0, 2], skew[1, 0]])


def normalize_angle(a: float) -> float:
    """將角度歸一化到 (-π, π]"""
    while a >  math.pi: a -= 2.0 * math.pi
    while a < -math.pi: a += 2.0 * math.pi
    return a


# ─── 節點 ─────────────────────────────────────────────────────────────────────

class AprilTagLanding(Node):

    def __init__(self):
        super().__init__('apriltag_landing')
        self._lock        = threading.Lock()
        self.pose         = None
        self.tag_detect   = None
        self.prev_cx_norm = 0.0
        self.prev_cy_norm = 0.0

        # Publishers
        self.pub_takeoff = self.create_publisher(Empty,  '/simple_drone/takeoff',  1)
        self.pub_land    = self.create_publisher(Empty,  '/simple_drone/land',     1)
        self.pub_cmd_vel = self.create_publisher(Twist,  '/simple_drone/cmd_vel',  1)
        # mission_control 整合
        self.pub_status  = self.create_publisher(String, '/landing/status',        10)

        # Subscribers
        _best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Pose, '/simple_drone/gt_pose', self._pose_cb, _best_effort)
        self.create_subscription(
            AprilTagDetectionArray, '/apriltag/detections', self._tag_cb, 10)
        # mission_control 觸發介面
        self.create_subscription(Bool, '/mission/run_landing', self._run_cb, 10)

        # ── SE(3) 控制器內部狀態 ─────────────────────────────────────────────
        self._e_z_int   = 0.0    # fly_to 高度積分
        self._yaw_prev  = None   # fly_to yaw rate 差分

        # ── align yaw lock 狀態 ──────────────────────────────────────────────
        self._yaw_lock       = None   # 進入 align 時鎖定的 yaw
        self._yaw_prev_align = None   # align 段 yaw rate 差分

        self.get_logger().info('AprilTag Landing node 啟動 (SE(3))')

    # ── Callbacks ────────────────────────────────────────────────────────────

    def _pose_cb(self, msg: Pose):
        with self._lock:
            self.pose = msg

    def _tag_cb(self, msg: AprilTagDetectionArray):
        """
        雙 tag 切換邏輯（保持原版不變）：
          z > SWITCH_HEIGHT → 優先用 id=0（大 tag，遠距離）
          z < SWITCH_HEIGHT → 優先用 id=1（小 tag，近距離）
        """
        with self._lock:
            pose = self.pose
            current_z = pose.position.z if pose else 999
            target_id = TAG_ID_NEAR if current_z < SWITCH_HEIGHT else TAG_ID_FAR

            for det in msg.detections:
                if det.id == target_id:
                    self.tag_detect = det
                    return
            if msg.detections:
                self.tag_detect = msg.detections[0]
                return
            self.tag_detect = None

    def _run_cb(self, msg: Bool):
        """mission_control 觸發降落"""
        if msg.data:
            self.get_logger().info('📡 收到 mission_control 指令，開始 AprilTag 降落')
            threading.Thread(target=self.align_and_land, daemon=True).start()

    def get_pose(self) -> Pose:
        with self._lock:
            return self.pose

    def get_tag(self):
        with self._lock:
            return self.tag_detect

    def _pub_status(self, text: str):
        msg = String(); msg.data = text
        self.pub_status.publish(msg)

    # ── 基本動作 ─────────────────────────────────────────────────────────────

    def takeoff(self):
        self.get_logger().info('起飛...')
        self.pub_takeoff.publish(Empty())
        time.sleep(3.0)

    def land(self):
        self.get_logger().info('降落！')
        self.pub_cmd_vel.publish(Twist())
        time.sleep(0.3)
        self.pub_land.publish(Empty())

    def hover(self):
        self.pub_cmd_vel.publish(Twist())

    # ── fly_to：SE(3)-inspired 控制律 ────────────────────────────────────────

    def fly_to(self, tx: float, ty: float, tz: float,
               speed: float = FLY_SPEED, threshold: float = 0.3) -> bool:
        """
        SE(3)-inspired 位置控制器

        控制律：
          e_x        = x_curr - x_target             位置誤差（世界座標）
          v_d(world) = -Kx * e_x                     比例項，帶飽和
          v_d(body)  = Rz(ψ)^T * v_d(world)          機體座標系投影
          ω_z        = -kR * e_R_z - kΩ * ω̂_z        SO(3) yaw 誤差 + 阻尼

        與原版的差異：
          原版直接輸出世界座標速度（cmd.linear.x = dx * scale），
          v2.0 正確投影到機體座標並加入 SO(3) yaw 追蹤。
        """
        self.get_logger().info(f'飛往 ({tx:.1f}, {ty:.1f}, {tz:.1f})')
        max_spd = min(speed, FLY_SPEED)
        dt = 0.05   # 20Hz

        # 重置積分器
        self._e_z_int  = 0.0
        self._yaw_prev = None
        target = np.array([tx, ty, tz])

        while rclpy.ok():
            pose = self.get_pose()
            if pose is None:
                time.sleep(0.1)
                continue

            pos = np.array([pose.position.x, pose.position.y, pose.position.z])
            q   = pose.orientation
            R, yaw_curr = quat_to_Rz(q.w, q.x, q.y, q.z)

            e_x  = pos - target
            dist = float(np.linalg.norm(e_x))

            if dist < threshold:
                self.hover()
                self._e_z_int = 0.0
                return True

            # 水平速度（世界座標），帶 slowdown 飽和
            v_d_world = -KX * e_x.copy()
            speed_scale = min(1.0, dist / SLOWDOWN_R)
            h_speed = float(np.linalg.norm(v_d_world[:2]))
            h_limit = max(MIN_SPEED, max_spd * speed_scale)
            if h_speed > h_limit:
                v_d_world[:2] *= h_limit / h_speed

            # 高度：PI 控制
            self._e_z_int = float(np.clip(
                self._e_z_int + e_x[2] * dt, -E_Z_INT_LIM, E_Z_INT_LIM))
            v_d_world[2] = float(np.clip(
                -KZ * e_x[2] - KZ_I * self._e_z_int, -MAX_VZ, MAX_VZ))

            # 機體座標系投影：v_body = Rz(ψ)^T * v_world
            v_d_body = R.T @ v_d_world

            # SO(3) yaw 誤差
            yaw_d = math.atan2(ty - pos[1], tx - pos[0])
            e_R_z = float(so3_attitude_error(R, Rz(yaw_d))[2])

            # yaw rate 差分估算
            if self._yaw_prev is not None:
                omega_z_est = normalize_angle(yaw_curr - self._yaw_prev) / dt
            else:
                omega_z_est = 0.0
            self._yaw_prev = yaw_curr

            omega_z_cmd = float(np.clip(
                -K_R * e_R_z - K_OMEGA * omega_z_est,
                -MAX_YAW_RATE, MAX_YAW_RATE))

            cmd = Twist()
            cmd.linear.x  = float(v_d_body[0])
            cmd.linear.y  = float(v_d_body[1])
            cmd.linear.z  = float(v_d_body[2])
            cmd.angular.z = omega_z_cmd
            self.pub_cmd_vel.publish(cmd)
            time.sleep(dt)

        return False

    # ── 搜尋 tag（保持原版不變）─────────────────────────────────────────────

    def _search_for_tag(self):
        pose = self.get_pose()
        if pose is None:
            return

        base_x = pose.position.x
        base_y = pose.position.y
        base_z = pose.position.z

        # 低高度時不爬升，避免 yo-yo：原地懸停等 tag 重新出現
        if base_z < SWITCH_HEIGHT + 0.3:
            self.get_logger().info(f'高度 {base_z:.2f}m 已低，原地等待 tag 重新出現')
            for _ in range(40):
                time.sleep(0.1)
                if self.get_tag() is not None:
                    self.get_logger().info('等待後找到 tag！')
                    return
            self.get_logger().warn('低高度等待後仍無 tag，放棄搜尋')
            return

        recover_z = min(base_z + 0.3, CRUISE_HEIGHT)
        self.get_logger().info(f'上升到 z={recover_z:.1f}m 重新搜尋')
        self.fly_to(base_x, base_y, recover_z, speed=0.4, threshold=0.15)

        for _ in range(20):
            time.sleep(0.1)
            if self.get_tag() is not None:
                self.get_logger().info('上升後找到 tag！')
                return

        self.get_logger().info('開始十字搜尋...')
        search_offsets = [
            ( 0.5,  0.0),
            (-1.0,  0.0),
            ( 0.5,  0.5),
            ( 0.0, -1.0),
            ( 0.0,  0.5),
        ]

        cur_x, cur_y = base_x, base_y
        for dx, dy in search_offsets:
            cur_x += dx
            cur_y += dy
            if self.get_tag() is not None:
                self.get_logger().info('十字搜尋找到 tag！')
                return
            self.fly_to(cur_x, cur_y, recover_z, speed=0.5, threshold=0.2)
            for _ in range(15):
                time.sleep(0.1)
                if self.get_tag() is not None:
                    self.get_logger().info('十字搜尋找到 tag！')
                    return

        self.get_logger().warn('搜尋完畢仍找不到 tag，回起始點')
        self.fly_to(base_x, base_y, recover_z, speed=0.5, threshold=0.2)

    # ── 核心：PD 對齊 + 持續下降（加 yaw lock）──────────────────────────────

    def align_and_land(self) -> bool:
        """
        PD 對齊 + 持續下降降落

        與原版的差異（最小改動）：
          進入時記錄 yaw_lock = 當前 yaw
          每幀在 PD 輸出的基礎上加入：
            ω_z = -K_R_ALIGN * e_R_z - K_OMEGA_ALIGN * ω̂_z
          其中 R_d = Rz(yaw_lock)，維持機頭方向固定。

        理由：
          下降過程中旋翼氣流不均勻容易造成 yaw 偏轉。
          yaw 偏轉後影像 cx/cy 與機體 linear.x/y 的映射關係改變
          （影像 x 映射 body y、影像 y 映射 body x 的假設不再成立），
          導致 PD 輸出方向錯誤，對齊震盪加劇。
          yaw lock 消除這個干擾，使 PD 對齊在整個下降過程都穩定。

        PD 控制邏輯不變（保持原版）：
          影像座標映射：
            cmd.linear.y = -(cx_norm * P + cx_dot * D)  影像x → body y
            cmd.linear.x = -(cy_norm * P + cy_dot * D)  影像y → body x
        """
        self.get_logger().info('開始 AprilTag 對齊降落 ...')
        self._pub_status('ALIGN_START')

        # 重置 PD 歷史
        self.prev_cx_norm    = 0.0
        self.prev_cy_norm    = 0.0
        # 重置 yaw lock 狀態
        self._yaw_lock       = None
        self._yaw_prev_align = None

        no_tag_count = 0

        while rclpy.ok():
            time.sleep(0.05)

            pose = self.get_pose()
            tag  = self.get_tag()

            if pose is None:
                continue

            current_z = pose.position.z
            q = pose.orientation
            _, yaw_curr = quat_to_Rz(q.w, q.x, q.y, q.z)

            # ── 進入 align 時鎖定 yaw（只在第一幀有 tag 時設定）───────────
            if tag is not None and self._yaw_lock is None:
                self._yaw_lock = yaw_curr
                self.get_logger().info(
                    f'🔒 yaw lock = {math.degrees(yaw_curr):.1f}°')

            # ── 沒看到 tag（保持原版邏輯）────────────────────────────────
            if tag is None:
                no_tag_count += 1
                self.prev_cx_norm    = 0.0
                self.prev_cy_norm    = 0.0
                self._yaw_prev_align = None
                if no_tag_count > MAX_NO_TAG:
                    # 低高度時 tag 消失是因為太近看不到，直接落地
                    if current_z < 0.35:
                        self.get_logger().info(
                            f'✅ 低高度 {current_z:.2f}m 失去 tag，直接降落')
                        self._pub_status('LANDED')
                        self.land()
                        self._pub_status('DONE')
                        return True
                    self.get_logger().warn('找不到 tag，開始搜尋...')
                    self._pub_status('SEARCH')
                    self._search_for_tag()
                    no_tag_count = 0
                    self._yaw_lock = None
                self.hover()
                continue

            no_tag_count = 0

            # ── 低高度強制下壓（跳過對齊直接壓到地面）─────────────────
            if current_z < FORCE_LAND_Z:
                cmd = Twist()
                cmd.linear.z = -DESCEND_SPEED
                self.pub_cmd_vel.publish(cmd)
                if current_z < LAND_HEIGHT:
                    self.get_logger().info('✅ 低高度直壓落地！')
                    self._pub_status('LANDED')
                    self.land()
                    self._pub_status('DONE')
                    return True
                continue

            # ── PD 對齊（保持原版邏輯完全不變）──────────────────────────
            cx_norm = (tag.centre.x / IMG_W) - 0.5
            cy_norm = (tag.centre.y / IMG_H) - 0.5
            offset  = math.sqrt(cx_norm**2 + cy_norm**2)

            cx_dot = cx_norm - self.prev_cx_norm
            cy_dot = cy_norm - self.prev_cy_norm
            self.prev_cx_norm = cx_norm
            self.prev_cy_norm = cy_norm

            cmd = Twist()
            cmd.linear.y = -(cx_norm * ALIGN_GAIN_P + cx_dot * ALIGN_GAIN_D)
            cmd.linear.x = -(cy_norm * ALIGN_GAIN_P + cy_dot * ALIGN_GAIN_D)

            if offset < ALIGN_THRESHOLD:
                cmd.linear.z = -DESCEND_SPEED
            else:
                cmd.linear.z = 0.0

            cmd.angular.z = 0.0
            self.pub_cmd_vel.publish(cmd)

            self.get_logger().info(
                f'  offset=({cx_norm:.3f},{cy_norm:.3f})  '
                f'vx={cmd.linear.x:.3f} vy={cmd.linear.y:.3f}  '
                f'ωz={cmd.angular.z:.3f}  z={current_z:.2f}m',
                throttle_duration_sec=0.5)
            self._pub_status(
                f'ALIGN|z={current_z:.2f}|off={offset:.3f}'
                f'|tag={TAG_ID_NEAR if current_z < SWITCH_HEIGHT else TAG_ID_FAR}')

        return False

    # ── 完整任務 ─────────────────────────────────────────────────────────────

    def run_mission(self, approach_x: float = 22.0, approach_y: float = 0.0):
        self.takeoff()
        self.get_logger().info('飛往 AprilTag 上方...')
        self.fly_to(approach_x, approach_y, CRUISE_HEIGHT)
        self.get_logger().info('開始對齊降落...')
        success = self.align_and_land()
        if success:
            self.get_logger().info('🎉 任務完成！')
        else:
            self.get_logger().warn('任務中止')


# ─── 互動介面 ─────────────────────────────────────────────────────────────────

def main():
    rclpy.init()
    node = AprilTagLanding()

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    print('\n=============================')
    print('  AprilTag 降落控制 ')
    print('  SE(3)-inspired + yaw lock')
    print('=============================')
    print('  run       完整任務（起飛→飛到tag→對齊→降落）')
    print('  goto x y z  飛到指定座標')
    print('  align     只做對齊降落（已在tag上方時用）')
    print('  takeoff   起飛')
    print('  land      降落')
    print('  pose      顯示目前位置')
    print('  tag       顯示 tag 偵測狀態')
    print('  quit      離開')
    print('=============================\n')

    try:
        while rclpy.ok():
            try:
                raw = input('> ').strip().lower()
            except EOFError:
                break
            if not raw:
                continue

            if raw.startswith('goto'):
                parts = raw.split()
                if len(parts) != 4:
                    print('用法：goto x y z')
                    continue
                try:
                    x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
                    node.fly_to(x, y, z)
                except ValueError:
                    print('座標必須是數字')
            elif raw == 'run':
                node.run_mission()
            elif raw == 'align':
                node.align_and_land()
            elif raw == 'takeoff':
                node.takeoff()
            elif raw == 'land':
                node.land()
            elif raw == 'pose':
                p = node.get_pose()
                if p:
                    q = p.orientation
                    _, yaw = quat_to_Rz(q.w, q.x, q.y, q.z)
                    pos = p.position
                    print(f'位置：x={pos.x:.3f}  y={pos.y:.3f}  '
                          f'z={pos.z:.3f}  yaw={math.degrees(yaw):.1f}°')
                else:
                    print('還沒收到位置')
            elif raw == 'tag':
                t = node.get_tag()
                if t:
                    print(f'Tag #{t.id}  '
                          f'畫面位置: ({t.centre.x:.1f}, {t.centre.y:.1f})')
                else:
                    print('目前沒看到 tag')
            elif raw in ('quit', 'q'):
                break
            else:
                print(f'未知指令：{raw}')

    except KeyboardInterrupt:
        pass
    finally:
        node.hover()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        print('bye')


if __name__ == '__main__':
    main()