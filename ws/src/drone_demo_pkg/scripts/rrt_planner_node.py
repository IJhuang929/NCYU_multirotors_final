#!/usr/bin/env python3
import os
import sys
import threading
import time

import numpy as np
import rclpy
from scipy.spatial import KDTree
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Path
from std_msgs.msg import Bool, ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

# 讓同目錄下的模組可以 import（symlink-install 時 __file__ 指向原始 scripts/）
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))

from corridor_map import (CRUISE_HEIGHT, FLIGHT_ENVELOPE, GOAL_XY,
                          OBSTACLES_BOX, START_XY)
from convex_path_optimizer import (BoxObstacle, ConvexPathOptimizer,
                                   FlightEnvelope)
from min_snap_trajectory import MinSnapTrajectory

DRONE_RADIUS = 0.25
OBS_MARGIN   = 0.35  # 0.35 + drone_r(0.25) = 0.60m 淨空，對齊 CBF R_SAFE=0.60m
REPLAN_COOLDOWN = 3.0   # 秒


# ─── RRT* (2D, xy 平面) ──────────────────────────────────────────────────────

def _safe_pt_2d(pt2d, obstacles, drone_r):
    pt3d = np.array([pt2d[0], pt2d[1], CRUISE_HEIGHT])
    return all(obs.is_safe(pt3d, drone_r) for obs in obstacles)

def _safe_seg_2d(a, b, obstacles, drone_r, n=8):
    # 自適應採樣：間距不超過 0.12m，確保不漏過窄障礙物（sx=0.6m）
    n_check = max(n, int(np.linalg.norm(b - a) / 0.12))
    for k in range(n_check + 1):
        if not _safe_pt_2d(a + k / n_check * (b - a), obstacles, drone_r):
            return False
    return True

def _filter_close_wps(wps_3d, min_dist=0.4):
    """移除與前一個點距離 < min_dist 的中間 waypoints，避免 MinSnap 多項式振盪超速。"""
    if len(wps_3d) <= 2:
        return wps_3d
    result = [wps_3d[0]]
    for wp in wps_3d[1:-1]:
        if np.linalg.norm(np.array(wp) - np.array(result[-1])) >= min_dist:
            result.append(wp)
    result.append(wps_3d[-1])
    return result


def _make_safe_start(pt2d, obstacles, drone_r):
    """若 pt2d 落在某障礙物的安全邊界內，把它推到最近的安全位置。"""
    pt2d = np.array(pt2d, dtype=float)
    if _safe_pt_2d(pt2d, obstacles, drone_r):
        return pt2d
    for dist in np.arange(0.05, 1.5, 0.05):
        for angle in np.linspace(0, 2 * np.pi, 36, endpoint=False):
            candidate = pt2d + dist * np.array([np.cos(angle), np.sin(angle)])
            if _safe_pt_2d(candidate, obstacles, drone_r):
                return candidate
    return pt2d  # fallback：原地不動，讓 RRT 盡力而為


def _shortcut_path(path_2d, obstacles, drone_r=DRONE_RADIUS):
    """Greedy visibility shortcut：移除視線內的冗餘節點，大幅壓縮路徑點數。"""
    if len(path_2d) <= 2:
        return path_2d
    result = [path_2d[0]]
    i = 0
    while i < len(path_2d) - 1:
        j = len(path_2d) - 1
        while j > i + 1:
            if _safe_seg_2d(path_2d[i], path_2d[j], obstacles, drone_r):
                break
            j -= 1
        result.append(path_2d[j])
        i = j
    return result


class RRTStar:
    def __init__(self, start, goal, obstacles,
                 x_range, y_range,
                 step_size=0.7, rewire_radius=1.5,
                 max_iter=3000, goal_tol=0.5,
                 drone_radius=DRONE_RADIUS):
        self.start       = np.array(start, dtype=float)
        self.goal        = np.array(goal,  dtype=float)
        self.obstacles   = obstacles
        self.x_range     = x_range
        self.y_range     = y_range
        self.step_size   = step_size
        self.rewire_r    = rewire_radius
        self.max_iter    = max_iter
        self.goal_tol    = goal_tol
        self.drone_r     = drone_radius

        self._nodes  = [self.start.copy()]
        self._parent = {0: None}
        self._cost   = {0: 0.0}

    def _safe_pt(self, pt2d):
        return _safe_pt_2d(pt2d, self.obstacles, self.drone_r)

    def _safe_seg(self, a, b):
        return _safe_seg_2d(a, b, self.obstacles, self.drone_r)

    def _sample(self):
        if np.random.random() < 0.15:   # 15% goal bias
            return self.goal.copy()
        return np.array([
            np.random.uniform(*self.x_range),
            np.random.uniform(*self.y_range),
        ])

    def _steer(self, src, dst):
        d = np.linalg.norm(dst - src)
        return dst.copy() if d <= self.step_size else src + self.step_size * (dst - src) / d

    def plan(self):
        best_goal_idx  = None
        best_goal_cost = float('inf')

        # KDTree 每新增 REBUILD_EVERY 個節點重建一次，攤平建樹成本
        # 輕微 staleness 不影響 RRT* 正確性，只影響最優性（可接受）
        REBUILD_EVERY  = 50
        tree           = KDTree(self._nodes)
        last_rebuild_n = 1

        for _ in range(self.max_iter):
            n = len(self._nodes)
            if n - last_rebuild_n >= REBUILD_EVERY:
                tree           = KDTree(self._nodes)
                last_rebuild_n = n

            q_rand   = self._sample()
            _, ii    = tree.query(q_rand)
            near_idx = int(ii)
            q_new    = self._steer(self._nodes[near_idx], q_rand)

            if not self._safe_pt(q_new) or not self._safe_seg(self._nodes[near_idx], q_new):
                continue

            near_idxs = tree.query_ball_point(q_new, self.rewire_r)

            best_par  = near_idx
            best_cost = self._cost[near_idx] + np.linalg.norm(q_new - self._nodes[near_idx])
            for idx in near_idxs:
                c = self._cost[idx] + np.linalg.norm(q_new - self._nodes[idx])
                if c < best_cost and self._safe_seg(self._nodes[idx], q_new):
                    best_par, best_cost = idx, c

            new_idx = len(self._nodes)
            self._nodes.append(q_new)
            self._parent[new_idx] = best_par
            self._cost[new_idx]   = best_cost

            for idx in near_idxs:
                c = best_cost + np.linalg.norm(self._nodes[idx] - q_new)
                if c < self._cost[idx] and self._safe_seg(q_new, self._nodes[idx]):
                    self._parent[idx] = new_idx
                    self._cost[idx]   = c

            if np.linalg.norm(q_new - self.goal) <= self.goal_tol:
                if best_cost < best_goal_cost:
                    best_goal_idx, best_goal_cost = new_idx, best_cost

        if best_goal_idx is None:
            return None

        path, idx = [], best_goal_idx
        while idx is not None:
            path.append(self._nodes[idx])
            idx = self._parent[idx]
        path.reverse()
        if np.linalg.norm(path[-1] - self.goal) > 0.05:
            path.append(self.goal.copy())
        return path


# ─── ROS 2 節點 ──────────────────────────────────────────────────────────────

class RRTPlannerNode(Node):

    def __init__(self):
        super().__init__('rrt_planner')

        # 從 corridor_map 建立 BoxObstacle，center/size 直接對應新格式
        self._obstacles = [
            BoxObstacle(center=o['center'], size=o['size'], safety_margin=OBS_MARGIN)
            for o in OBSTACLES_BOX
        ]

        # Publishers
        self._pub_ready     = self.create_publisher(Bool,         '/planner/trajectory_ready',  10)
        self._pub_waypoints = self.create_publisher(Path,         '/planner/waypoints',          10)
        self._pub_setpoint  = self.create_publisher(PoseStamped,  '/planner/current_setpoint',   10)
        self._pub_velocity  = self.create_publisher(TwistStamped, '/planner/current_velocity',   10)
        self._pub_viz       = self.create_publisher(MarkerArray,  '/visualization/obstacles',    10)

        self._mission_done = False

        # Subscribers
        self.create_subscription(Bool,        '/planner/start',          self._start_cb,  10)
        self.create_subscription(PoseStamped, '/planner/replan_request', self._replan_cb, 10)
        self.create_subscription(String,      '/mission/status',         self._mission_status_cb, 10)

        # 軌跡狀態（在規劃執行緒寫入，計時器執行緒讀取，GIL 保護足夠）
        self._traj            = None
        self._traj_t0         = None     # 規劃完成時的 monotonic 時間
        self._last_replan_t   = -999.0
        self._planning_lock   = threading.Lock()

        # 發布靜態可視化 markers（0.5s 後等 RViz 連上）
        self.create_timer(0.5, self._publish_viz_once)

        # 10 Hz setpoint 發布
        self.create_timer(0.1, self._setpoint_cb)
        self.get_logger().info('rrt_planner 節點啟動，等待 /planner/start ...')

    # ── Callbacks ────────────────────────────────────────────────────────────

    def _start_cb(self, msg: Bool):
        if msg.data:
            threading.Thread(
                target=self._run_pipeline, args=(None,), daemon=True
            ).start()

    def _replan_cb(self, msg: PoseStamped):
        if self._mission_done:
            return
        now = time.monotonic()
        if now - self._last_replan_t < REPLAN_COOLDOWN:
            return
        self._last_replan_t = now
        start_xy = (msg.pose.position.x, msg.pose.position.y)
        threading.Thread(
            target=self._run_pipeline, args=(start_xy,), daemon=True
        ).start()

    def _mission_status_cb(self, msg: String):
        if 'state=DONE' in msg.data:
            self._mission_done = True

    def _setpoint_cb(self):
        if self._mission_done or self._traj is None or self._traj_t0 is None:
            return
        t = min(time.monotonic() - self._traj_t0, self._traj.total_time)
        pos, vel, _ = self._traj.sample(t)
        stamp = self.get_clock().now().to_msg()

        sp = PoseStamped()
        sp.header.stamp    = stamp
        sp.header.frame_id = 'world'
        sp.pose.position.x = float(pos[0])
        sp.pose.position.y = float(pos[1])
        sp.pose.position.z = float(pos[2])
        sp.pose.orientation.w = 1.0
        self._pub_setpoint.publish(sp)

        tv = TwistStamped()
        tv.header.stamp    = stamp
        tv.header.frame_id = 'world'
        tv.twist.linear.x  = float(vel[0])
        tv.twist.linear.y  = float(vel[1])
        tv.twist.linear.z  = float(vel[2])
        self._pub_velocity.publish(tv)

    # ── 規劃 pipeline（在獨立執行緒執行）────────────────────────────────────

    def _run_pipeline(self, start_xy):
        if not self._planning_lock.acquire(blocking=False):
            self.get_logger().warn('規劃中，忽略重複請求')
            return
        try:
            self._plan(start_xy)
        finally:
            self._planning_lock.release()

    def _plan(self, start_xy):
        if start_xy is None:
            start_xy = START_XY
        start_2d = _make_safe_start(np.array(start_xy), self._obstacles, DRONE_RADIUS)
        if not np.allclose(start_2d, start_xy):
            self.get_logger().warn(
                f'start {np.round(start_xy,2)} 在障礙物邊界內，推移至 {np.round(start_2d,2)}'
            )
        start_xy = tuple(start_2d)
        self.get_logger().info(f'開始規劃: {start_xy} → {GOAL_XY}')

        # 1. RRT*
        rrt = RRTStar(
            start=start_xy, goal=GOAL_XY,
            obstacles=self._obstacles,
            x_range=FLIGHT_ENVELOPE['x'],
            y_range=FLIGHT_ENVELOPE['y'],
        )
        path_2d = rrt.plan()
        if path_2d is None:
            self.get_logger().error('RRT* 找不到路徑！')
            return
        self.get_logger().info(f'RRT* 完成，{len(path_2d)} 個節點（未壓縮）')

        # 2. 路徑壓縮：移除視線內的冗餘節點
        path_2d = _shortcut_path(path_2d, self._obstacles)
        self.get_logger().info(f'壓縮後: {len(path_2d)} 個節點')

        # 3. 補 z → 3D waypoints
        waypoints_3d = [(p[0], p[1], CRUISE_HEIGHT) for p in path_2d]

        # 4. ConvexPathOptimizer 平滑化
        env = FlightEnvelope(
            x_range=FLIGHT_ENVELOPE['x'],
            y_range=FLIGHT_ENVELOPE['y'],
            z_range=FLIGHT_ENVELOPE['z'],
        )
        optimizer = ConvexPathOptimizer(drone_radius=DRONE_RADIUS, v_max=1.0, a_max=1.2, env=env)
        for obs in self._obstacles:
            optimizer.add_obstacle(obs)
        smooth_wps, info = optimizer.optimize(waypoints_3d, n_intermediate=1)
        self.get_logger().info(
            f'Optimizer: {info["solver"]}, {info["n_waypoints"]} wps, safe={info["path_safe"]}'
        )

        # 5. 過濾過近的 waypoints，防止 MinSnap 多項式振盪超速
        smooth_wps = _filter_close_wps(smooth_wps, min_dist=0.4)
        self.get_logger().info(f'過濾後: {len(smooth_wps)} wps')

        # 6. MinSnapTrajectory
        traj = MinSnapTrajectory(smooth_wps, v_max=1.0, a_max=1.2)
        self.get_logger().info(f'MinSnap 完成，總時 {traj.total_time:.1f}s')

        # 儲存（先設 _traj_t0=None 避免 setpoint 讀到舊的）
        self._traj    = None
        self._traj_t0 = time.monotonic()
        self._traj    = traj

        # 5. 發布
        ready = Bool(); ready.data = True
        self._pub_ready.publish(ready)
        self._publish_waypoints(smooth_wps)

    def _publish_waypoints(self, waypoints):
        path = Path()
        path.header.frame_id = 'world'
        path.header.stamp    = self.get_clock().now().to_msg()
        for wp in waypoints:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(wp[0])
            ps.pose.position.y = float(wp[1])
            ps.pose.position.z = float(wp[2])
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self._pub_waypoints.publish(path)

    def _publish_viz_once(self):
        """啟動時發布一次障礙物 + AprilTag 靜態 markers，之後每 2 秒重發（確保 RViz 訂閱後能看到）。"""
        ma = MarkerArray()
        stamp = self.get_clock().now().to_msg()

        # ── 障礙物 boxes ──────────────────────────────────────────────────
        for i, obs in enumerate(OBSTACLES_BOX):
            m = Marker()
            m.header.frame_id = 'world'
            m.header.stamp    = stamp
            m.ns              = 'obstacles'
            m.id              = i
            m.type            = Marker.CUBE
            m.action          = Marker.ADD
            m.pose.position.x = float(obs['center'][0])
            m.pose.position.y = float(obs['center'][1])
            m.pose.position.z = float(obs['center'][2])
            m.pose.orientation.w = 1.0
            m.scale.x = float(obs['size'][0])
            m.scale.y = float(obs['size'][1])
            m.scale.z = float(obs['size'][2])
            m.color   = ColorRGBA(r=0.9, g=0.3, b=0.1, a=0.7)
            m.lifetime.sec = 0  # 永久
            ma.markers.append(m)

        # ── AprilTag 降落平台 ─────────────────────────────────────────────
        tag = Marker()
        tag.header.frame_id = 'world'
        tag.header.stamp    = stamp
        tag.ns              = 'apriltag'
        tag.id              = 0
        tag.type            = Marker.CYLINDER
        tag.action          = Marker.ADD
        tag.pose.position.x = float(GOAL_XY[0])
        tag.pose.position.y = float(GOAL_XY[1])
        tag.pose.position.z = 0.02
        tag.pose.orientation.w = 1.0
        tag.scale.x = 0.6
        tag.scale.y = 0.6
        tag.scale.z = 0.04
        tag.color   = ColorRGBA(r=0.0, g=0.9, b=0.2, a=0.9)
        tag.lifetime.sec = 0
        ma.markers.append(tag)

        # ── AprilTag 文字標籤 ─────────────────────────────────────────────
        txt = Marker()
        txt.header.frame_id = 'world'
        txt.header.stamp    = stamp
        txt.ns              = 'apriltag'
        txt.id              = 1
        txt.type            = Marker.TEXT_VIEW_FACING
        txt.action          = Marker.ADD
        txt.pose.position.x = float(GOAL_XY[0])
        txt.pose.position.y = float(GOAL_XY[1])
        txt.pose.position.z = 0.5
        txt.pose.orientation.w = 1.0
        txt.scale.z = 0.3
        txt.color   = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
        txt.text    = 'AprilTag'
        txt.lifetime.sec = 0
        ma.markers.append(txt)

        self._pub_viz.publish(ma)

        # 改為 2 秒重發，確保 RViz 訂閱後能收到
        self.create_timer(2.0, lambda: self._pub_viz.publish(ma))


def main(args=None):
    rclpy.init(args=args)
    node = RRTPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
