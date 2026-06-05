#!/usr/bin/env python3
"""
obstacle_avoidance.py 
演算法：
  - 訂閱 /simple_drone/depth/points (PointCloud2)
  - 將前方 pointcloud 分成 5 個水平扇區 (L2, L1, C, R1, R2)
  - 計算每個扇區最近障礙物距離
  - 優先級：正前方 < 側前方 < 側方
  - 輸出閃避速度到 /simple_drone/cmd_vel
  - 透過 /avoidance/status 發布狀態供 mission_control 使用

Phase 2 升級路徑：
  - 加入 RRT* 全域路徑規劃
  - 目前先用 reactive 快速跑起來
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

import numpy as np
import struct

from geometry_msgs.msg import Twist
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String, Bool
import sensor_msgs_py.point_cloud2 as pc2


# ─── 參數 ───────────────────────────────────────────────────────────────────
DANGER_DIST   = 1.2   # (m) 觸發緊急閃避
WARN_DIST     = 2.5   # (m) 開始減速轉向
MAX_SPEED     = 0.8   # (m/s) 最大前進速度
AVOID_YAW     = 0.5   # (rad/s) 閃避旋轉速度
AVOID_LAT     = 0.3   # (m/s) 側飛速度

# 扇區角度定義（相對 depth cam 前方，水平方向）
# depth_cam_link 沿 X 軸前向，左右用 Y 軸
SECTOR_BOUNDS = {
    #  name  :  (y_min, y_max)  相對 X=1m 時的 Y 偏移 (即 atan 角度)
    "L2"    : (-np.inf,  -1.2),
    "L1"    : (-1.2,     -0.5),
    "C"     : (-0.5,      0.5),
    "R1"    : ( 0.5,      1.2),
    "R2"    : ( 1.2,  np.inf),
}

# 只看前方 (X > 0)，且高度在 drone 附近
X_MIN    = 0.3   # 忽略太近的雜訊
X_MAX    = 4.0   # 只看前方 4m
Z_RANGE  = 0.6   # 上下各 0.6m (drone 高度方向)


class ObstacleAvoidanceNode(Node):

    def __init__(self):
        super().__init__('obstacle_avoidance')

        # ── QoS ────────────────────────────────────────────────────────────
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # ── Subscribers ────────────────────────────────────────────────────
        self.sub_pc = self.create_subscription(
            PointCloud2,
            '/simple_drone/depth/points',
            self.pointcloud_cb,
            sensor_qos
        )
        # 接收 mission_control 的指令（是否啟用避障）
        self.sub_enable = self.create_subscription(
            Bool,
            '/avoidance/enable',
            self.enable_cb,
            10
        )

        # ── Publishers ─────────────────────────────────────────────────────
        self.pub_cmd = self.create_publisher(Twist, '/simple_drone/cmd_vel', 10)
        self.pub_status = self.create_publisher(String, '/avoidance/status', 10)

        # ── 狀態 ───────────────────────────────────────────────────────────
        self.enabled = False          # 由 mission_control 控制是否輸出
        self.sector_min = {}          # 每個扇區最近距離
        self.avoidance_active = False # 目前是否在閃避
        self.last_avoid_dir = 0.0     # 上次閃避方向（保持慣性）

        # ── 定時發布狀態 ───────────────────────────────────────────────────
        self.timer = self.create_timer(0.1, self.publish_status)

        self.get_logger().info("🛡️  Obstacle Avoidance Node 啟動（reactive mode）")
        self.get_logger().info(f"   危險距離: {DANGER_DIST}m | 警告距離: {WARN_DIST}m")

    # ── Callbacks ──────────────────────────────────────────────────────────

    def enable_cb(self, msg: Bool):
        self.enabled = msg.data
        state = "啟用" if self.enabled else "停用"
        self.get_logger().info(f"避障 {state}")

    def pointcloud_cb(self, msg: PointCloud2):
        """主要處理：解析 pointcloud → 計算扇區距離 → 輸出速度指令"""

        # 解析 pointcloud（取 x, y, z）
        try:
            points = np.array([
                [p[0], p[1], p[2]]
                for p in pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
            ])
        except Exception as e:
            self.get_logger().warn(f"PointCloud2 解析錯誤: {e}")
            return

        if len(points) == 0:
            self.sector_min = {s: np.inf for s in SECTOR_BOUNDS}
            return

        # 過濾：只看前方 + 合理高度
        mask = (
            (points[:, 0] > X_MIN) &
            (points[:, 0] < X_MAX) &
            (np.abs(points[:, 2]) < Z_RANGE)
        )
        fwd = points[mask]

        if len(fwd) == 0:
            self.sector_min = {s: np.inf for s in SECTOR_BOUNDS}
            self.avoidance_active = False
            return

        # 計算每個扇區最小距離（用 x 作為前向距離，y 做分扇）
        # depth_cam_link: X=前, Y=左, Z=上（不加 optical frame 時）
        self.sector_min = {}
        for name, (y_min, y_max) in SECTOR_BOUNDS.items():
            sector_mask = (fwd[:, 1] >= y_min) & (fwd[:, 1] < y_max)
            sec_pts = fwd[sector_mask]
            if len(sec_pts) > 0:
                # 用歐氏距離（水平面）
                dist = np.sqrt(sec_pts[:, 0]**2 + sec_pts[:, 1]**2)
                self.sector_min[name] = float(np.min(dist))
            else:
                self.sector_min[name] = np.inf

        # 計算閃避指令
        if self.enabled:
            cmd = self.compute_avoidance()
            self.pub_cmd.publish(cmd)

    def compute_avoidance(self) -> Twist:
        """
        根據扇區距離計算閃避速度指令。

        策略（由高到低優先）：
          1. C 危險 → 停止前進 + 旋轉遠離
          2. C 警告 + L 空曠 → 左飛
          3. C 警告 + R 空曠 → 右飛
          4. C 警告但兩側都滿 → 後退 + 旋轉
          5. 正常 → 正常前進（讓 mission_control 控速度）
        """
        cmd = Twist()
        d = self.sector_min

        c  = d.get("C",  np.inf)
        l1 = d.get("L1", np.inf)
        l2 = d.get("L2", np.inf)
        r1 = d.get("R1", np.inf)
        r2 = d.get("R2", np.inf)

        left_clear  = min(l1, l2) > WARN_DIST
        right_clear = min(r1, r2) > WARN_DIST

        if c < DANGER_DIST:
            # ── 緊急閃避 ──────────────────────────────────────────────────
            self.avoidance_active = True
            cmd.linear.x = -0.2  # 輕微後退

            if left_clear and not right_clear:
                # L 扇區(負 Y = body RIGHT)空曠 → 往右飛
                cmd.angular.z = -AVOID_YAW
                cmd.linear.y  = -AVOID_LAT
                self.last_avoid_dir = -1.0
            elif right_clear and not left_clear:
                # R 扇區(正 Y = body LEFT)空曠 → 往左飛
                cmd.angular.z =  AVOID_YAW
                cmd.linear.y  =  AVOID_LAT
                self.last_avoid_dir = 1.0
            elif left_clear and right_clear:
                # 兩側都空曠，選上次方向保持慣性
                if self.last_avoid_dir >= 0:
                    cmd.angular.z =  AVOID_YAW
                    cmd.linear.y  =  AVOID_LAT
                else:
                    cmd.angular.z = -AVOID_YAW
                    cmd.linear.y  = -AVOID_LAT
            else:
                # 四面牆——上升逃脫
                cmd.linear.x  =  0.0
                cmd.linear.z  =  0.3
                self.get_logger().warn("⚠️  四面障礙，嘗試上升逃脫！")

            self.get_logger().info(
                f"🚨 緊急避障 C={c:.2f}m | "
                f"L1={l1:.2f} R1={r1:.2f} | "
                f"yaw={cmd.angular.z:.2f} y={cmd.linear.y:.2f}"
            )

        elif c < WARN_DIST:
            # ── 提前轉向 ──────────────────────────────────────────────────
            self.avoidance_active = True
            # 減速：距離越近速度越低
            ratio = (c - DANGER_DIST) / (WARN_DIST - DANGER_DIST)
            cmd.linear.x = MAX_SPEED * ratio * 0.5

            if left_clear:
                cmd.angular.z = -AVOID_YAW * 0.7
                self.last_avoid_dir = -1.0
            elif right_clear:
                cmd.angular.z =  AVOID_YAW * 0.7
                self.last_avoid_dir = 1.0
            else:
                cmd.linear.x  = 0.0
                cmd.linear.z  = 0.2

            self.get_logger().debug(
                f"⚡ 提前轉向 C={c:.2f}m | x={cmd.linear.x:.2f} yaw={cmd.angular.z:.2f}"
            )

        else:
            # ── 路徑淨空 ──────────────────────────────────────────────────
            self.avoidance_active = False
            # 不輸出速度，讓 mission_control 主導
            # （此行讓 Twist 保持全 0，mission_control 自己控制前進）

        return cmd

    def publish_status(self):
        """發布避障狀態，mission_control 用來決定任務推進時機"""
        status_parts = [
            f"active={self.avoidance_active}",
            f"enabled={self.enabled}",
        ]
        if self.sector_min:
            c = self.sector_min.get("C", 9.9)
            status_parts.append(f"C={c:.2f}m")

        msg = String()
        msg.data = "|".join(status_parts)
        self.pub_status.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
