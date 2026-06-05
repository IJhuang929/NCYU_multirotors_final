#!/usr/bin/env python3
"""
fly_to.py — SE(3)-inspired 飛行控制腳本
v2.0：升級高層位置控制器，採用 SE(3) 姿態誤差計算

控制架構說明
============
本腳本實作的是「SE(3)-inspired 高層控制器」，輸出 cmd_vel (Twist) 給底層
libplugin_drone.so 的串級 PID 執行。整體架構為：

  [本腳本] SE(3)-inspired P controller   → cmd_vel (Twist, body frame)
  [plugin]  串級 PID (速度環 + 姿態環)    → 旋翼推力

與原版（純比例控制）的差異
--------------------------
原版：
  cmd.linear.x = dx * scale          ← 世界座標系速度（錯誤的座標系）
  cmd.angular.z = Kp * (yaw_d - yaw) ← 純角度差

v2.0：
  v_d (world) = -Kx * e_x            ← 比例位置控制，帶速度飽和
  v_d (body)  = R^T * v_d (world)    ← 正確的機體座標系投影
  cmd.angular.z = -kR * e_R_z        ← SO(3) 姿態誤差（e_R 的 z 分量）
                - kΩ * ω_z_est       ← 角速度阻尼項（從 pose 差分估算）

數學背景（Lee, Leok, McClamroch, CDC 2010）
------------------------------------------
狀態空間： (x, v, R, Ω) ∈ SE(3) × R^3

位置誤差：     e_x = x - x_d  ∈ R^3
速度誤差：     e_v = v - v_d  ∈ R^3  （本實作省略，直接用位置比例項）

姿態誤差（SO(3) vee map）：
  e_R = 0.5 * vee( R_d^T R - R^T R_d ) ∈ R^3

  其中 vee: so(3) → R^3 是反對稱矩陣到向量的映射：
    vee([[0, -v3, v2],[v3, 0, -v1],[-v2, v1, 0]]) = [v1, v2, v3]

  R_d = Rz(ψ_d)，只在 yaw 方向下指令（因 cmd_vel 無法直接控 roll/pitch）

角速度誤差：   e_Ω = Ω - R^T R_d Ω_d
  本實作簡化：Ω_d = 0，且只用 z 分量，由 pose 差分估算 ω_z

座標系說明
----------
sjtu_drone 的 cmd_vel 在機體座標系（body frame）：
  linear.x  = 前進速度（機頭方向）
  linear.y  = 左移速度
  linear.z  = 上升速度
  angular.z = 偏航角速度

因此必須用 R^T 將世界座標速度轉換到機體座標。

注意：飛行時 roll/pitch 不為零，R^T 的嚴格展開應包含完整旋轉，
      但因底層 plugin 已處理姿態穩定，高層只需考慮 yaw。
      本實作使用 Rz(yaw)^T 作為近似，對巡航飛行已足夠準確。
"""

import rclpy
from rclpy.node import Node
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import Twist, Pose
from std_msgs.msg import Empty

import math
import time
import threading
import numpy as np


# ─── 控制器增益 ──────────────────────────────────────────────────────────────
# 位置控制
KX          = 1.2    # 位置比例增益（對應 Lee 2010 的 kx）
KZ          = 1.0    # 高度比例增益
KZ_I        = 0.08   # 高度積分增益（消除穩態誤差）
MAX_SPEED   = 1.5    # 水平最大速度 (m/s)
MAX_VZ      = 0.5    # 垂直最大速度 (m/s)
MIN_SPEED   = 0.15   # 最低速度（避免停滯）

# 姿態控制（SE(3) 誤差）
K_R         = 1.2    # 姿態誤差增益（對應 Lee 2010 的 kR）
K_OMEGA     = 0.35   # 角速度阻尼增益（對應 kΩ）
MAX_YAW_RATE = 1.0   # 最大偏航角速度 (rad/s)

# 導航參數
SLOWDOWN_RADIUS = 3.0  # 開始減速的距離 (m)
ARRIVE_THRESH   = 0.25 # 判定到達的閾值 (m)
CTRL_HZ         = 20   # 控制迴圈頻率 (Hz)
E_Z_INT_LIMIT   = 0.5  # 高度積分飽和限制 (m·s)


# ─── SO(3) 輔助函數 ───────────────────────────────────────────────────────────

def quat_to_Rz(qw: float, qx: float, qy: float, qz: float) -> np.ndarray:
    """
    Quaternion → 2D yaw-only 旋轉矩陣 Rz(ψ)

    精確提取 yaw 角後構建 Rz，比直接用完整 3x3 R 更穩定。
    原因：高層只需要 yaw 方向的座標轉換，roll/pitch 由底層 plugin 處理。

    Returns:
        R : np.ndarray, shape (3,3), SO(3) 旋轉矩陣（yaw only）
    """
    yaw = math.atan2(
        2.0 * (qw * qz + qx * qy),
        1.0 - 2.0 * (qy * qy + qz * qz)
    )
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0],
                     [s,  c, 0.0],
                     [0.0, 0.0, 1.0]]), yaw


def so3_attitude_error(R: np.ndarray, R_d: np.ndarray) -> np.ndarray:
    """
    SO(3) 姿態誤差：e_R = 0.5 * vee( R_d^T R - R^T R_d )

    這是 Lee 2010 Eq.(9) 定義的姿態誤差，在 SO(3) 流形上定義，
    不依賴任何旋轉參數化（Euler angles, RPY 等），因此不會有
    gimbal lock 或角度包裹（angle wrapping）問題。

    對於 yaw-only 的 R_d = Rz(ψ_d)：
      e_R 的 z 分量 ≈ sin(ψ - ψ_d)，小角度下 ≈ ψ - ψ_d

    Args:
        R   : 當前旋轉矩陣（body → world）
        R_d : 期望旋轉矩陣（期望朝向）

    Returns:
        e_R : np.ndarray, shape (3,), 姿態誤差向量
    """
    skew = R_d.T @ R - R.T @ R_d          # so(3) 元素（反對稱矩陣）
    return 0.5 * np.array([skew[2, 1],    # vee map
                            skew[0, 2],
                            skew[1, 0]])


def Rz(psi: float) -> np.ndarray:
    """繞 z 軸的旋轉矩陣 Rz(ψ)"""
    c, s = math.cos(psi), math.sin(psi)
    return np.array([[c, -s, 0.0],
                     [s,  c, 0.0],
                     [0.0, 0.0, 1.0]])


def normalize_angle(a: float) -> float:
    """將角度歸一化到 (-π, π]"""
    while a >  math.pi: a -= 2.0 * math.pi
    while a < -math.pi: a += 2.0 * math.pi
    return a


# ─── 節點 ─────────────────────────────────────────────────────────────────────

class FlyTo(Node):

    def __init__(self):
        super().__init__('fly_to')
        self.pose    = None
        self._lock   = threading.Lock()

        self.pub_takeoff = self.create_publisher(Empty, '/simple_drone/takeoff', 1)
        self.pub_land    = self.create_publisher(Empty, '/simple_drone/land',    1)
        self.pub_cmd_vel = self.create_publisher(Twist, '/simple_drone/cmd_vel', 1)

        self.sub_pose = self.create_subscription(
            Pose, '/simple_drone/gt_pose', self._pose_cb, 10)

        # 積分器與前幀狀態（用於 yaw rate 差分估算）
        self._e_z_int  = 0.0
        self._yaw_prev = None
        self._t_prev   = None

    def _pose_cb(self, msg: Pose):
        with self._lock:
            self.pose = msg

    def get_pose(self) -> Pose:
        with self._lock:
            return self.pose

    # ── 高階指令 ──────────────────────────────────────────────────────────────

    def takeoff(self):
        print('起飛...')
        self.pub_takeoff.publish(Empty())
        time.sleep(3.0)

    def land(self):
        print('降落...')
        self.pub_cmd_vel.publish(Twist())
        time.sleep(0.5)
        self.pub_land.publish(Empty())

    def hover(self):
        self.pub_cmd_vel.publish(Twist())

    # ── 主要飛行函數 ──────────────────────────────────────────────────────────

    def fly_to(self, tx: float, ty: float, tz: float,
               speed: float = 1.5, threshold: float = 0.25) -> bool:
        """
        SE(3)-inspired 位置控制器

        控制律：
            v_d (world) = -Kx * e_x  + 速度飽和
            v_d (body)  = Rz(ψ)^T * v_d (world)
            ω_z_cmd     = -kR * e_R_z - kΩ * ω̂_z

        其中：
            e_x   = x_curr - x_target  （位置誤差，世界座標）
            e_R_z = [0.5 * vee(R_d^T R - R^T R_d)]_z  （SO(3) yaw 誤差）
            ω̂_z   = Δψ / Δt  （從 pose 差分估算的 yaw rate）

        Args:
            tx, ty, tz : 目標位置（世界座標，m）
            speed      : 最大飛行速度覆寫（m/s），預設用全域 MAX_SPEED
            threshold  : 到達判定閾值（m）

        Returns:
            True 若成功到達目標，False 若 rclpy 中止
        """
        print(f'目標：({tx:.1f}, {ty:.1f}, {tz:.1f})')
        max_spd = min(speed, MAX_SPEED)
        dt = 1.0 / CTRL_HZ

        # 重置積分器（每次新的 fly_to 呼叫）
        self._e_z_int  = 0.0
        self._yaw_prev = None

        target = np.array([tx, ty, tz])

        while rclpy.ok():
            pose = self.get_pose()
            if pose is None:
                time.sleep(0.1)
                continue

            # ── 讀取當前狀態 ─────────────────────────────────────────────
            pos = np.array([pose.position.x,
                            pose.position.y,
                            pose.position.z])
            q   = pose.orientation
            R, yaw_curr = quat_to_Rz(q.w, q.x, q.y, q.z)

            # ── 到達判定 ─────────────────────────────────────────────────
            e_x  = pos - target                    # 位置誤差（世界座標）
            dist = float(np.linalg.norm(e_x))

            print(f'\r  現在({pos[0]:.2f},{pos[1]:.2f},{pos[2]:.2f})'
                  f'  dist={dist:.2f}m  yaw={math.degrees(yaw_curr):.1f}°  ',
                  end='')

            if dist < threshold:
                print(f'\n✅ 到達目標！')
                self.hover()
                self._e_z_int = 0.0
                return True

            # ── 位置控制：v_d 在世界座標系 ──────────────────────────────
            # v_d = -Kx * e_x（比例項），水平方向帶速度飽和
            v_d_world = -KX * e_x

            # 水平速度飽和（保持方向，限制大小）
            # 靠近目標時線性減速（slowdown zone）
            speed_scale = min(1.0, dist / SLOWDOWN_RADIUS)
            h_speed = float(np.linalg.norm(v_d_world[:2]))
            h_limit = max(MIN_SPEED, max_spd * speed_scale)
            if h_speed > h_limit:
                v_d_world[:2] *= h_limit / h_speed

            # 垂直方向：PI 控制（消除懸停時穩態誤差）
            self._e_z_int = float(np.clip(
                self._e_z_int + e_x[2] * dt,
                -E_Z_INT_LIMIT, E_Z_INT_LIMIT
            ))
            vz = float(np.clip(
                -KZ * e_x[2] - KZ_I * self._e_z_int,
                -MAX_VZ, MAX_VZ
            ))
            v_d_world[2] = vz

            # ── 座標投影：世界座標 → 機體座標 ────────────────────────────
            # sjtu_drone cmd_vel 在機體座標系
            # v_body = R^T * v_world  （R = Rz(ψ)，只考慮 yaw 旋轉）
            v_d_body = R.T @ v_d_world

            # ── 姿態控制：SO(3) yaw 誤差 ─────────────────────────────────
            # 期望朝向：正對目標方向
            yaw_d = math.atan2(ty - pos[1], tx - pos[0])
            R_d   = Rz(yaw_d)

            # e_R = 0.5 * vee( R_d^T R - R^T R_d )
            e_R   = so3_attitude_error(R, R_d)
            e_R_z = float(e_R[2])   # yaw 分量

            # yaw rate 估算（pose 差分）
            if self._yaw_prev is not None:
                omega_z_est = normalize_angle(yaw_curr - self._yaw_prev) / dt
            else:
                omega_z_est = 0.0
            self._yaw_prev = yaw_curr

            # ω_z_cmd = -kR * e_R_z - kΩ * ω̂_z
            omega_z_cmd = float(np.clip(
                -K_R * e_R_z - K_OMEGA * omega_z_est,
                -MAX_YAW_RATE, MAX_YAW_RATE
            ))

            # ── 發布指令 ─────────────────────────────────────────────────
            cmd = Twist()
            cmd.linear.x  = float(v_d_body[0])
            cmd.linear.y  = float(v_d_body[1])
            cmd.linear.z  = float(v_d_body[2])
            cmd.angular.z = omega_z_cmd
            self.pub_cmd_vel.publish(cmd)

            time.sleep(dt)

        return False


# ─── 互動介面 ─────────────────────────────────────────────────────────────────

def main():
    rclpy.init()
    node = FlyTo()

    executor = SingleThreadedExecutor()
    executor.add_node(node)
    spin_thread = threading.Thread(target=executor.spin, daemon=True)
    spin_thread.start()

    print('\n=============================')
    print('  無人機飛行控制 v2.0')
    print('  SE(3)-inspired controller')
    print('=============================')
    print('  takeoff       起飛')
    print('  land          降落')
    print('  hover         停在原地')
    print('  goto x y z    飛到指定座標')
    print('  tag           飛到 AprilTag 上方 (22, 0, 2)')
    print('  pose          顯示目前位置')
    print('  quit          離開')
    print('=============================\n')

    try:
        while rclpy.ok():
            try:
                raw = input('> ').strip().lower()
            except EOFError:
                break
            if not raw:
                continue

            if raw == 'takeoff':
                node.takeoff()
            elif raw == 'land':
                node.land()
            elif raw == 'hover':
                node.hover()
                print('停在原地')
            elif raw == 'tag':
                node.fly_to(22.0, 0.0, 2.0)
            elif raw.startswith('goto'):
                parts = raw.split()
                if len(parts) != 4:
                    print('用法：goto x y z')
                    continue
                try:
                    x, y, z = float(parts[1]), float(parts[2]), float(parts[3])
                    node.fly_to(x, y, z)
                except ValueError:
                    print('座標必須是數字')
            elif raw == 'pose':
                p = node.get_pose()
                if p:
                    q = p.orientation
                    _, yaw = quat_to_Rz(q.w, q.x, q.y, q.z)
                    print(f'位置：x={p.position.x:.3f}  '
                          f'y={p.position.y:.3f}  '
                          f'z={p.position.z:.3f}  '
                          f'yaw={math.degrees(yaw):.1f}°')
                else:
                    print('還沒收到位置資訊')
            elif raw in ('quit', 'q', 'exit'):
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