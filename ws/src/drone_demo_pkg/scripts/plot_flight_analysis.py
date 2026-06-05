#!/usr/bin/env python3
"""Offline ROS 2 bag flight analysis — produces 3 PNG figures."""

import sys
import os
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import matplotlib.patches as patches

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

# ---------------------------------------------------------------------------
# Constants
# ---------------------------------------------------------------------------
OBSTACLES = [
    {'center': [ 4.0,  1.2], 'size': [0.6, 1.6]},
    {'center': [ 6.5, -1.0], 'size': [0.6, 1.6]},
    {'center': [ 9.0,  1.2], 'size': [0.6, 1.6]},
    {'center': [11.5, -1.0], 'size': [0.6, 1.6]},
    {'center': [14.0,  1.0], 'size': [0.6, 1.6]},
]
GOAL = (22.0, 0.0)

TOPICS = {
    'gt_pose':    '/simple_drone/gt_pose',
    'setpoint':   '/planner/current_setpoint',
    'waypoints':  '/planner/waypoints',
    'cbf_status': '/cbf/status',
    'cbf_brake':  '/cbf/brake',
    'traj_ready': '/planner/trajectory_ready',
}

# ---------------------------------------------------------------------------
# Bag reading — stores (bag_timestamp_sec, msg) tuples
# ---------------------------------------------------------------------------

def read_bag(bag_path: str) -> dict:
    storage = rosbag2_py.StorageOptions(uri=bag_path, storage_id='sqlite3')
    converter = rosbag2_py.ConverterOptions('', '')
    reader = rosbag2_py.SequentialReader()
    reader.open(storage, converter)

    topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    topic_to_key = {v: k for k, v in TOPICS.items()}

    data = {k: [] for k in TOPICS}  # list of (t_sec, msg)

    while reader.has_next():
        topic, raw, bag_ts_ns = reader.read_next()
        if topic not in topic_to_key:
            continue
        key = topic_to_key[topic]
        if topic not in topic_types:
            continue
        msg_type = get_message(topic_types[topic])
        msg = deserialize_message(raw, msg_type)
        t_sec = bag_ts_ns * 1e-9
        data[key].append((t_sec, msg))

    for key, entries in data.items():
        if not entries:
            print(f'[WARN] No data for topic: {TOPICS[key]}')

    return data


# ---------------------------------------------------------------------------
# Helpers — all accept list of (t_sec, msg)
# ---------------------------------------------------------------------------

def pose_xy_series(entries, stamped=True):
    """Return (t, x, y) arrays. stamped=True uses header.stamp; False uses bag ts."""
    if not entries:
        return np.array([]), np.array([]), np.array([])
    ts, xs, ys = [], [], []
    for bag_t, m in entries:
        if stamped:
            try:
                s = m.header.stamp
                t = s.sec + s.nanosec * 1e-9
            except AttributeError:
                t = bag_t
            x, y = m.pose.position.x, m.pose.position.y
        else:
            t = bag_t
            x, y = m.position.x, m.position.y
        ts.append(t); xs.append(x); ys.append(y)
    return np.array(ts), np.array(xs), np.array(ys)


def bool_series(entries):
    """Return (t, values) arrays using bag timestamp."""
    if not entries:
        return np.array([]), np.array([], dtype=bool)
    t = np.array([e[0] for e in entries])
    v = np.array([e[1].data for e in entries])
    return t, v


def string_series(entries):
    """Return (t, strings) using bag timestamp."""
    if not entries:
        return np.array([]), []
    t = np.array([e[0] for e in entries])
    v = [e[1].data for e in entries]
    return t, v


def nearest_interp_status(t_query, t_src, v_src):
    """Nearest-neighbour mapping of string status onto t_query timeline."""
    if len(t_src) == 0:
        return ['SAFE'] * len(t_query)
    idx = np.searchsorted(t_src, t_query)
    idx = np.clip(idx, 0, len(t_src) - 1)
    idx_prev = np.maximum(idx - 1, 0)
    pick = np.where(
        np.abs(t_src[idx] - t_query) <= np.abs(t_src[idx_prev] - t_query),
        idx, idx_prev
    )
    return [v_src[i] for i in pick]


def draw_obstacles(ax):
    for obs in OBSTACLES:
        cx, cy = obs['center']
        w, h = obs['size']
        rect = patches.Rectangle(
            (cx - w / 2, cy - h / 2), w, h,
            linewidth=1, edgecolor='black', facecolor='gray', alpha=0.6, zorder=2
        )
        ax.add_patch(rect)


# ---------------------------------------------------------------------------
# Figure 1: top-down trajectory
# ---------------------------------------------------------------------------

def plot_trajectory(data, out_dir):
    # gt_pose is geometry_msgs/Pose (no header) — use bag timestamp
    gt_t, gt_x, gt_y = pose_xy_series(data['gt_pose'], stamped=False)
    # setpoint is PoseStamped
    sp_t, sp_x, sp_y = pose_xy_series(data['setpoint'], stamped=True)

    if len(gt_t) == 0 and len(sp_t) == 0:
        print('[WARN] Skipping Fig 1: no gt_pose or setpoint data.')
        return

    brake_t, brake_v = bool_series(data['cbf_brake'])
    cbf_st_t, cbf_st_v = string_series(data['cbf_status'])

    warn_xs, warn_ys, brake_xs, brake_ys = [], [], [], []

    if len(gt_t) and len(cbf_st_t):
        status_at_gt = nearest_interp_status(gt_t, cbf_st_t, cbf_st_v)
        for i, s in enumerate(status_at_gt):
            if s == 'WARNING':
                warn_xs.append(gt_x[i]); warn_ys.append(gt_y[i])
            elif s == 'BRAKE':
                brake_xs.append(gt_x[i]); brake_ys.append(gt_y[i])

    # Supplement brake dots from Bool topic
    if len(brake_t) and len(gt_t):
        for bt, bv in zip(brake_t, brake_v):
            if bv:
                idx = np.argmin(np.abs(gt_t - bt))
                brake_xs.append(gt_x[idx]); brake_ys.append(gt_y[idx])

    fig, ax = plt.subplots(figsize=(14, 6))
    draw_obstacles(ax)

    if len(sp_x):
        ax.plot(sp_x, sp_y, color='orange', linewidth=1.5, label='Planned setpoint', zorder=3)
    if len(gt_x):
        ax.plot(gt_x, gt_y, color='green', linewidth=1.5, label='Actual trajectory', zorder=3)
    if brake_xs:
        ax.scatter(brake_xs, brake_ys, color='red', s=50, zorder=5, label='CBF BRAKE')
    if warn_xs:
        ax.scatter(warn_xs, warn_ys, color='yellow', edgecolors='orange', s=40, zorder=5, label='CBF WARNING')

    ax.annotate('S', xy=(0, 0), fontsize=13, fontweight='bold', color='blue',
                ha='center', va='center',
                bbox=dict(boxstyle='round,pad=0.2', fc='white', ec='blue'))
    ax.annotate('G', xy=GOAL, fontsize=13, fontweight='bold', color='purple',
                ha='center', va='center',
                bbox=dict(boxstyle='round,pad=0.2', fc='white', ec='purple'))

    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.set_title('Top-Down Flight Trajectory')
    ax.legend(loc='upper left')
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.3)

    out = os.path.join(out_dir, 'flight_trajectory.png')
    fig.savefig(out, dpi=150, bbox_inches='tight')
    plt.close(fig)
    print(f'[OK] Saved {out}')


# ---------------------------------------------------------------------------
# Figure 2: CBF time-series
# ---------------------------------------------------------------------------

def plot_cbf_analysis(data, out_dir):
    gt_t, gt_x, gt_y = pose_xy_series(data['gt_pose'], stamped=False)
    cbf_st_t, cbf_st_v = string_series(data['cbf_status'])
    brake_t, brake_v   = bool_series(data['cbf_brake'])
    traj_t,  traj_v    = bool_series(data['traj_ready'])

    if len(gt_t) == 0:
        print('[WARN] Skipping Fig 2: no gt_pose data.')
        return

    t0 = gt_t[0]
    rel_gt = gt_t - t0

    STATUS_MAP = {'SAFE': 0, 'WARNING': 1, 'BRAKE': 2}
    if len(cbf_st_t):
        status_at_gt = nearest_interp_status(gt_t, cbf_st_t, cbf_st_v)
        cbf_num = np.array([STATUS_MAP.get(s, 0) for s in status_at_gt])
    else:
        cbf_num = np.zeros(len(gt_t), dtype=int)

    n_warn        = int(np.sum(cbf_num == 1))
    n_brake_status = int(np.sum(cbf_num == 2))
    n_brake_bool  = int(np.sum(brake_v)) if len(brake_v) else 0
    n_brake = max(n_brake_status, n_brake_bool)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(14, 8), sharex=True)

    ax1.plot(rel_gt, gt_x, label='X (m)', color='steelblue')
    ax1.plot(rel_gt, gt_y, label='Y (m)', color='darkorange')
    ax1.set_ylabel('Position (m)')
    ax1.set_title(f'CBF Analysis  |  BRAKE: {n_brake}  WARNING: {n_warn}')
    ax1.legend()
    ax1.grid(True, alpha=0.3)

    ax2.step(rel_gt, cbf_num, where='post', color='black', linewidth=1.2, label='CBF status')
    ax2.set_yticks([0, 1, 2])
    ax2.set_yticklabels(['SAFE', 'WARNING', 'BRAKE'])
    ax2.set_ylabel('CBF State')
    ax2.set_xlabel('Time (s)')
    ax2.grid(True, alpha=0.3)

    if len(brake_t):
        for bt, bv in zip(brake_t, brake_v):
            if bv:
                ax2.axvline(bt - t0, color='red', linestyle='--', alpha=0.7, linewidth=0.9)
        ax2.axvline(np.nan, color='red', linestyle='--', alpha=0.7, linewidth=0.9, label='BRAKE trigger')

    if len(traj_t):
        for tt, tv in zip(traj_t, traj_v):
            if tv:
                ax2.axvline(tt - t0, color='blue', linestyle='--', alpha=0.7, linewidth=0.9)
        ax2.axvline(np.nan, color='blue', linestyle='--', alpha=0.7, linewidth=0.9, label='Replan ready')

    ax2.legend(loc='upper right')

    out = os.path.join(out_dir, 'cbf_analysis.png')
    fig.savefig(out, dpi=150, bbox_inches='tight')
    plt.close(fig)
    print(f'[OK] Saved {out}')


# ---------------------------------------------------------------------------
# Figure 3: landing precision
# ---------------------------------------------------------------------------

def plot_landing_precision(data, out_dir):
    gt_t, gt_x, gt_y = pose_xy_series(data['gt_pose'], stamped=False)

    if len(gt_t) == 0:
        print('[WARN] Skipping Fig 3: no gt_pose data.')
        return

    t_end = gt_t[-1]
    mask = gt_t >= (t_end - 20.0)
    lx, ly = gt_x[mask], gt_y[mask]

    final_x, final_y = gt_x[-1], gt_y[-1]
    error = np.hypot(final_x - GOAL[0], final_y - GOAL[1])

    fig, ax = plt.subplots(figsize=(7, 7))

    ax.scatter(lx - GOAL[0], ly - GOAL[1], s=8, color='steelblue', alpha=0.6, label='Last 20 s')
    ax.scatter(final_x - GOAL[0], final_y - GOAL[1],
               s=80, color='red', zorder=5, label=f'Final ({final_x:.3f}, {final_y:.3f})')
    ax.plot(0, 0, 'k+', markersize=14, markeredgewidth=2, label='Target (22, 0)')

    for r, color in [(0.1, 'green'), (0.2, 'orange'), (0.5, 'red')]:
        circle = plt.Circle((0, 0), r, fill=False, linestyle='--',
                             color=color, linewidth=1.2, label=f'{r} m')
        ax.add_patch(circle)

    lim = max(0.6, error * 1.5)
    ax.set_xlim(-lim, lim)
    ax.set_ylim(-lim, lim)
    ax.set_aspect('equal')
    ax.set_xlabel('ΔX (m)')
    ax.set_ylabel('ΔY (m)')
    ax.set_title(
        f'Landing Precision\n'
        f'Final: ({final_x:.3f}, {final_y:.3f})  |  Error: {error:.4f} m'
    )
    ax.legend(loc='upper right', fontsize=8)
    ax.grid(True, alpha=0.3)

    out = os.path.join(out_dir, 'landing_precision.png')
    fig.savefig(out, dpi=150, bbox_inches='tight')
    plt.close(fig)
    print(f'[OK] Saved {out}')


# ---------------------------------------------------------------------------
# Summary
# ---------------------------------------------------------------------------

def print_summary(data):
    gt_t, gt_x, gt_y = pose_xy_series(data['gt_pose'], stamped=False)
    brake_t, brake_v  = bool_series(data['cbf_brake'])
    cbf_st_t, cbf_st_v = string_series(data['cbf_status'])

    flight_time = (gt_t[-1] - gt_t[0]) if len(gt_t) >= 2 else 0.0

    STATUS_MAP = {'SAFE': 0, 'WARNING': 1, 'BRAKE': 2}
    if len(gt_t) and len(cbf_st_t):
        status_at_gt = nearest_interp_status(gt_t, cbf_st_t, cbf_st_v)
        cbf_num = np.array([STATUS_MAP.get(s, 0) for s in status_at_gt])
        n_warn   = int(np.sum(cbf_num == 1))
        n_brake_s = int(np.sum(cbf_num == 2))
    else:
        n_warn, n_brake_s = 0, 0

    n_brake_b = int(np.sum(brake_v)) if len(brake_v) else 0
    n_brake   = max(n_brake_s, n_brake_b)

    final_x = gt_x[-1] if len(gt_x) else float('nan')
    final_y = gt_y[-1] if len(gt_y) else float('nan')
    error   = np.hypot(final_x - GOAL[0], final_y - GOAL[1])

    print('\n========== Flight Analysis Summary ==========')
    print(f'  Total flight time      : {flight_time:.2f} s')
    print(f'  CBF WARNING triggers   : {n_warn}')
    print(f'  CBF BRAKE triggers     : {n_brake}')
    print(f'  Final landing position : ({final_x:.4f}, {final_y:.4f})')
    print(f'  Landing error (m)      : {error:.4f}')
    print('=============================================\n')


# ---------------------------------------------------------------------------
# Main
# ---------------------------------------------------------------------------

def main():
    if len(sys.argv) < 2:
        print('Usage: python3 plot_flight_analysis.py <bag_directory>')
        sys.exit(1)

    bag_path = sys.argv[1]
    out_dir  = bag_path.rstrip('/')

    print(f'Reading bag: {bag_path}')
    data = read_bag(bag_path)

    plot_trajectory(data, out_dir)
    plot_cbf_analysis(data, out_dir)
    plot_landing_precision(data, out_dir)
    print_summary(data)


if __name__ == '__main__':
    main()
