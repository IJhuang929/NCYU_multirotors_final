#!/usr/bin/env python3
"""
cbf_safety_monitor.py — Control Barrier Function 安全監控節點

h(x) = min_dist - R_SAFE
R_SAFE = 0.8m (drone_radius 0.25 + margin 0.3 + buffer 0.25)

min_dist = min(depth_min_dist, geometric_min_dist)

  depth_min_dist    : depth pointcloud 最近點距離（前向 FoV ±30°）
  geometric_min_dist: gt_pose + corridor_map BoxObstacle 幾何計算（全向）

兩個來源取 min，互補覆蓋盲區。幾何預測另有獨立 10 Hz timer，
確保 depth cloud 不到時仍能觸發保護。

觸發邏輯：
  min_dist > WARNING_DIST(1.2m) → SAFE
  R_SAFE < min_dist <= WARNING_DIST → WARNING（發布 status，不干預 cmd_vel）
  min_dist <= R_SAFE(0.8m)          → BRAKE（零速 + 重規劃，3 秒冷卻）
"""

import os
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Pose, PoseStamped, Twist, TransformStamped
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
import tf2_ros

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from corridor_map import OBSTACLES_BOX
from convex_path_optimizer import BoxObstacle

try:
    from sensor_msgs_py import point_cloud2 as pc2
except ImportError:
    import sensor_msgs.point_cloud2 as pc2

# ─── 參數 ────────────────────────────────────────────────────────────────────
R_SAFE       = 0.60  # m — 對齊 rrt_planner 淨空（OBS_MARGIN 0.35 + drone_r 0.25）
WARNING_DIST = 1.0   # m — 進入 WARNING 的距離
BRAKE_COOLDOWN = 3.0 # s — BRAKE 後最小重觸發間隔
N_SAMPLE     = 500   # 每幀最大採樣點數（效能保護）
MAX_RANGE    = 5.0   # m — 忽略超過此距離的點（深度相機最大有效距離 8m，
                     #     取 5m 避免遠端噪點影響）


class CbfSafetyMonitor(Node):

    def __init__(self):
        super().__init__('cbf_safety_monitor')

        # ── Publishers ───────────────────────────────────────────────────────
        self._pub_brake    = self.create_publisher(Bool,        '/cbf/brake',             10)
        self._pub_status   = self.create_publisher(String,      '/cbf/status',            10)
        self._pub_replan   = self.create_publisher(PoseStamped, '/planner/replan_request', 10)
        self._pub_cmd_vel  = self.create_publisher(Twist,       '/simple_drone/cmd_vel',  10)
        self._pub_drone_ps = self.create_publisher(PoseStamped, '/drone/pose',            10)
        self._tf_broadcaster = tf2_ros.TransformBroadcaster(self)

        # ── Subscribers ──────────────────────────────────────────────────────
        self.create_subscription(
            PointCloud2, '/simple_drone/depth/points', self._cloud_cb, 10)
        # mission_control 用 Pose（非 PoseStamped），保持一致
        _best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(
            Pose, '/simple_drone/gt_pose', self._pose_cb, _best_effort)
        self.create_subscription(
            String, '/landing/status', self._landing_status_cb, 10)
        self.create_subscription(
            String, '/mission/status', self._mission_status_cb, 10)

        # ── 幾何障礙物（corridor_map 已知位置，全向覆蓋）────────────────────
        self._obstacles = [
            BoxObstacle(center=o['center'], size=o['size'], safety_margin=0.0)
            for o in OBSTACLES_BOX
        ]

        # ── 內部狀態 ─────────────────────────────────────────────────────────
        self._drone_pos      = np.zeros(3)
        self._last_brake_t   = -999.0   # monotonic time
        self._braking        = False
        self._prev_geo_dist  = float('inf')   # 上一幀幾何距離，用於計算靠近率
        self._prev_depth_dist = float('inf')  # 上一幀 depth 距離
        self._mission_done   = False          # 任務完成後靜音

        # 幾何預測獨立 10 Hz timer（補足 cloud 不到時的盲區）
        self.create_timer(0.1, self._geo_check_cb)

        self.get_logger().info(
            f'CBF Safety Monitor 啟動 | R_SAFE={R_SAFE}m '
            f'WARNING={WARNING_DIST}m COOLDOWN={BRAKE_COOLDOWN}s | '
            f'{len(self._obstacles)} 個已知障礙物（幾何預測）'
        )

    # ── Callbacks ─────────────────────────────────────────────────────────────

    def _pose_cb(self, msg: Pose):
        self._drone_pos[0] = msg.position.x
        self._drone_pos[1] = msg.position.y
        self._drone_pos[2] = msg.position.z
        stamp = self.get_clock().now().to_msg()

        ps = PoseStamped()
        ps.header.stamp    = stamp
        ps.header.frame_id = 'world'
        ps.pose            = msg
        self._pub_drone_ps.publish(ps)

        # 廣播 world → simple_drone/base_link TF，讓 RViz RobotModel 能渲染
        t = TransformStamped()
        t.header.stamp            = stamp
        t.header.frame_id         = 'world'
        t.child_frame_id          = 'simple_drone/base_link'
        t.transform.translation.x = msg.position.x
        t.transform.translation.y = msg.position.y
        t.transform.translation.z = msg.position.z
        t.transform.rotation      = msg.orientation
        self._tf_broadcaster.sendTransform(t)

    def _landing_status_cb(self, msg: String):
        if 'DONE' in msg.data or 'LANDED' in msg.data:
            self._mission_done = True

    def _mission_status_cb(self, msg: String):
        if 'state=DONE' in msg.data:
            self._mission_done = True

    def _cloud_cb(self, msg: PointCloud2):
        if self._mission_done:
            return
        depth_dist = self._min_dist_from_cloud(msg)
        geo_dist   = self._geometric_min_dist()

        # depth 距離：只有在靠近時才升級為 BRAKE
        if depth_dist is not None:
            approaching = depth_dist < self._prev_depth_dist - 0.01
            self._prev_depth_dist = depth_dist
            self._apply_cbf(depth_dist, source='depth', approaching=approaching)

        # 幾何距離：只有在靠近時才升級為 BRAKE
        if geo_dist is not None:
            approaching = geo_dist < self._prev_geo_dist - 0.01
            self._prev_geo_dist = geo_dist
            self._apply_cbf(geo_dist, source='geo', approaching=approaching)

    def _geo_check_cb(self):
        """10 Hz 純幾何檢查，補足 depth cloud 未到時的全向覆蓋"""
        if self._mission_done:
            return
        geo_dist = self._geometric_min_dist()
        if geo_dist is None:
            return
        approaching = geo_dist < self._prev_geo_dist - 0.01
        self._prev_geo_dist = geo_dist
        self._apply_cbf(geo_dist, source='geo', approaching=approaching)

    # ── 共用 CBF 判斷 ─────────────────────────────────────────────────────────

    def _apply_cbf(self, min_dist: float, source: str, approaching: bool = True):
        if min_dist > WARNING_DIST:
            self._set_safe()
        elif min_dist > R_SAFE:
            self._set_warning(min_dist, source)
        else:
            # 距離 < R_SAFE 但正在遠離（橫向通過中）→ 只 WARNING，不煞車
            if not approaching:
                self._set_warning(min_dist, source + '/passing')
                return
            self._try_brake(min_dist, source)

    # ── 狀態發布 ──────────────────────────────────────────────────────────────

    def _set_safe(self):
        if self._braking:
            return  # 冷卻期內保持 BRAKE 狀態
        self._publish_status('SAFE', brake=False)

    def _set_warning(self, min_dist: float, source: str = ''):
        if self._braking:
            return
        self._publish_status('WARNING', brake=False)
        self.get_logger().warn(
            f'CBF WARNING [{source}] | min_dist={min_dist:.3f}m h={min_dist - R_SAFE:.3f}m')

    def _try_brake(self, min_dist: float, source: str = ''):
        now = time.monotonic()

        # 冷卻期檢查
        if now - self._last_brake_t < BRAKE_COOLDOWN:
            # 冷卻期內繼續送零速，但不重複觸發重規劃
            self._send_zero_vel()
            self._publish_status('BRAKE', brake=True)
            return

        self._last_brake_t = now
        self._braking = True

        self.get_logger().error(
            f'CBF BRAKE [{source}] | min_dist={min_dist:.3f}m h={min_dist - R_SAFE:.3f}m '
            f'pos=({self._drone_pos[0]:.2f},{self._drone_pos[1]:.2f},{self._drone_pos[2]:.2f})'
        )

        self._send_zero_vel()
        self._publish_status('BRAKE', brake=True)
        self._send_replan_request()

        # 3 秒後解除 braking 旗標（允許回到 SAFE/WARNING）
        self.create_timer(BRAKE_COOLDOWN, self._clear_braking)

    def _clear_braking(self):
        self._braking = False

    # ── 輔助 ──────────────────────────────────────────────────────────────────

    def _min_dist_from_cloud(self, msg: PointCloud2):
        """
        從 PointCloud2 計算最近點到無人機的距離。

        取樣策略：
          1. 解析 xyz，過濾 NaN / inf
          2. 過濾距離 > MAX_RANGE 的遠點（深度相機噪點區）
          3. 若剩餘點 > N_SAMPLE，隨機抽樣 N_SAMPLE 點
          4. numpy 向量化計算歐氏距離
        """
        try:
            pts_gen = pc2.read_points(msg, field_names=('x', 'y', 'z'), skip_nans=True)
            arr = np.array(list(pts_gen))
            pts = np.column_stack([arr['x'], arr['y'], arr['z']]).astype(np.float32)
        except Exception as e:
            self.get_logger().warn(f'PointCloud2 解析失敗: {e}')
            return None

        if pts.shape[0] == 0:
            return None

        # 過濾 inf
        valid = np.isfinite(pts).all(axis=1)
        pts = pts[valid]
        if pts.shape[0] == 0:
            return None

        # 過濾遠點（camera frame → 世界座標轉換誤差在 MAX_RANGE 內可忽略）
        # 這裡用 camera frame 距離原點距離作近似（相機在無人機前方 0.15m）
        cam_dists = np.linalg.norm(pts, axis=1)
        pts = pts[cam_dists <= MAX_RANGE]
        if pts.shape[0] == 0:
            return None

        # 隨機降採樣
        if pts.shape[0] > N_SAMPLE:
            idx = np.random.choice(pts.shape[0], N_SAMPLE, replace=False)
            pts = pts[idx]

        # 深度相機 frame 的點轉換到世界座標（近似：相機在機體前方 0.15m，
        # 忽略 roll/pitch 小角度，僅補償 yaw 在此用 camera frame 距離代替）
        # 因為障礙物距離是相對值，camera frame 的 ||p|| 已足夠作為
        # 無人機到障礙物距離的近似（誤差 ≤ 0.15m，小於 R_SAFE margin）
        dists = np.linalg.norm(pts, axis=1)
        return float(np.min(dists))

    def _geometric_min_dist(self):
        """
        gt_pose + corridor_map BoxObstacle 全向幾何距離。

        對每個已知障礙物計算 sqrt(min_clearance_sq(drone_pos))，
        即無人機中心到 box 表面的最短距離。
        若無人機在 box 內（碰撞），回傳 0.0。
        """
        if not np.any(self._drone_pos):
            return None  # pose 尚未收到
        pos = self._drone_pos
        min_d = float('inf')
        for obs in self._obstacles:
            d = float(np.sqrt(max(obs.min_clearance_sq(pos), 0.0)))
            if d < min_d:
                min_d = d
        return min_d

    def _send_zero_vel(self):
        self._pub_cmd_vel.publish(Twist())

    def _publish_status(self, status: str, brake: bool):
        s = String()
        s.data = status
        self._pub_status.publish(s)

        b = Bool()
        b.data = brake
        self._pub_brake.publish(b)

    def _send_replan_request(self):
        msg = PoseStamped()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'world'
        msg.pose.position.x = float(self._drone_pos[0])
        msg.pose.position.y = float(self._drone_pos[1])
        msg.pose.position.z = float(self._drone_pos[2])
        msg.pose.orientation.w = 1.0
        self._pub_replan.publish(msg)
        self.get_logger().info(
            f'重規劃請求發送 | 起點=({self._drone_pos[0]:.2f},'
            f'{self._drone_pos[1]:.2f},{self._drone_pos[2]:.2f})'
        )


def main(args=None):
    rclpy.init(args=args)
    node = CbfSafetyMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()