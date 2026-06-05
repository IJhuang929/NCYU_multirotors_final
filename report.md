# 自主無人機 Slalom Demo — 實作報告

## 1. 專案概述

本專案實作了一套完整的**自主四旋翼無人機飛行 Demo**，於 Gazebo 11 模擬環境中執行，使用 ROS 2 Humble 作為中間件。

Demo 目標：無人機從原點自主起飛，穿越 22 公尺長、包含 5 個交錯障礙物的 slalom 走廊，最終利用 AprilTag 視覺辨識精準降落於終點平台，全程無人介入。

**平台與工具：**

| 項目 | 技術選擇 |
|------|---------|
| 模擬器 | Gazebo 11 (ODE physics) |
| 中間件 | ROS 2 Humble |
| 無人機模型 | sjtu_drone (自訂 URDF + mesh) |
| 路徑規劃 | RRT* + Convex Optimization + Minimum Snap |
| 安全監控 | Control Barrier Function (CBF) |
| 視覺降落 | AprilTag 36h11 + PD 控制 |
| 最佳化求解 | CVXPY (Quadratic Programming) |
| 容器化 | Docker + docker-compose |

---

## 2. 環境定義

走廊地圖定義於 `corridor_map.py`，所有模組共用同一份常數：

```
起點：(0, 0, 0)       終點：(22, 0, 0)
巡航高度：1.8 m
飛行包絡：x ∈ [-1, 24]，y ∈ [-1.5, 1.5]，z ∈ [0.5, 3.0]
```

**5 個 slalom 障礙物（交錯左右，強迫繞行）：**

```
obs_1: (4.0,  +1.2, 1.25)  size: 0.6 × 1.6 × 2.5 m  ← 右側
obs_2: (6.5,  -1.0, 1.25)  size: 0.6 × 1.6 × 2.5 m  ← 左側
obs_3: (9.0,  +1.2, 1.25)  size: 0.6 × 1.6 × 2.5 m  ← 右側
obs_4: (11.5, -1.0, 1.25)  size: 0.6 × 1.6 × 2.5 m  ← 左側
obs_5: (14.0, +1.0, 1.25)  size: 0.6 × 1.6 × 2.5 m  ← 右側
```

---

## 3. 系統架構

### 3.1 模組關係圖

```
                  ┌─────────────────────────────────────┐
                  │           demo_full.launch            │
                  │  Gazebo → AprilTag → Planner → Mission│
                  └─────────────────────────────────────┘
                                     │
          ┌──────────────────────────┼──────────────────────────┐
          │                          │                          │
  ┌───────────────┐        ┌─────────────────┐       ┌──────────────────┐
  │ rrt_planner   │        │ cbf_safety      │       │ apriltag_landing │
  │ _node.py      │        │ _monitor.py     │       │ .py              │
  │               │        │                 │       │                  │
  │ RRT* → Convex │        │ Depth Camera    │       │ 視覺PD控制        │ 
  │ Opt → MinSnap │        │ + Geometry CBF  │       │ 雙標記切換         │
  └───────┬───────┘        └────────┬────────┘       └────────┬─────────┘
          │ trajectory_ready        │ brake/status            │ landing/status
          │ current_setpoint        │ replan_request          │
          └──────────────────┐      │      ┌──────────────────┘
                             ▼      ▼      ▼
                      ┌──────────────────────┐
                      │   mission_control.py │
                      │                      │
                      │   State Machine      │
                      │   IDLE → TAKEOFF →   │
                      │   NAVIGATE → LAND    │
                      └──────────┬───────────┘
                                 │ cmd_vel / takeoff / land
                                 ▼
                      ┌──────────────────────┐
                      │   simple_drone       │
                      │   (Gazebo 模擬)       │
                      └──────────────────────┘
```

### 3.2 ROS 2 Topic 流向

```
rrt_planner_node
  ├── Pub: /planner/trajectory_ready   (Bool)         → mission_control
  ├── Pub: /planner/current_setpoint   (PoseStamped)  → mission_control
  ├── Pub: /planner/current_velocity   (TwistStamped) → mission_control
  ├── Pub: /planner/waypoints          (Path)         → RViz
  ├── Sub: /planner/start              (Bool)
  └── Sub: /planner/replan_request     (PoseStamped)  ← cbf_safety_monitor

cbf_safety_monitor
  ├── Pub: /cbf/brake                  (Bool)         → mission_control
  ├── Pub: /cbf/status                 (String)       → mission_control
  ├── Pub: /planner/replan_request     (PoseStamped)  → rrt_planner_node
  ├── Sub: /simple_drone/depth/points  (PointCloud2)
  └── Sub: /simple_drone/gt_pose       (Pose)

mission_control
  ├── Pub: /simple_drone/cmd_vel       (Twist)        → drone
  ├── Pub: /simple_drone/takeoff       (Empty)        → drone
  ├── Pub: /simple_drone/land          (Empty)        → drone
  ├── Pub: /mission/run_landing        (Bool)         → apriltag_landing
  ├── Sub: /planner/trajectory_ready, /planner/current_setpoint
  ├── Sub: /cbf/brake, /cbf/status
  ├── Sub: /landing/status             ← apriltag_landing
  └── Sub: /mission/start              (Bool)

apriltag_landing
  ├── Pub: /simple_drone/cmd_vel       (Twist)        → drone
  ├── Pub: /landing/status             (String)       → mission_control
  ├── Sub: /apriltag/detections        (AprilTagDetectionArray)
  ├── Sub: /simple_drone/gt_pose       (Pose)
  └── Sub: /mission/run_landing        (Bool)
```

---

## 4. 實作內容

### 4.1 Mission Control（`mission_control.py`）

**角色：** 整個飛行任務的狀態機協調器。

**狀態機：**

```
IDLE
  └─(收到 /mission/start)→ TAKEOFF
       └─(z ≥ 1.8m 穩定)→ WAIT_PLAN
            └─(trajectory_ready)→ NAVIGATE_AVOID
                 ├─(CBF WARNING)→ 速度降為 30%，繼續飛行
                 ├─(CBF BRAKE)→ REPLANNING（等待 replan 完成）
                 ├─(距終點 < 1m)→ APPROACH_PAD
                 │    └─→ LAND_APRILTAG（交棒給 apriltag_landing）
                 │         └─(landing/status=done)→ DONE
                 └─(任意異常)→ EMERGENCY_LAND
```

**低階控制律（SE(3) 啟發）：**

位置誤差 → 速度指令（P 控制器），再投影到機體坐標系：

```
v_world = -Kx * (pos - setpoint) + feedforward_vel
v_body  = Rz(ψ)ᵀ · v_world

Kx = 1.0,  Kz = 1.0,  max_vel = 1.0 m/s
```

Yaw 控制採用 SO(3) 誤差 + 阻尼：

```
ω_z = -K_R * e_R_z - K_Ω * ω̂_z

K_R = 1.2,  K_Ω = 0.35,  max_yaw_rate = 1.0 rad/s
```

---

### 4.2 RRT* 路徑規劃（`rrt_planner_node.py`）

**角色：** 在 2D 平面（z = 1.8m）中找出從起點到終點的無碰撞路徑。

**演算法：RRT*（Rapidly-exploring Random Tree Star）**

```
迭代次數：3000
步長：0.7 m
Rewire 半徑：1.5 m
障礙物安全邊界：0.35 m（+ 無人機半徑 0.25 m = 總 0.60 m clearance）
Goal bias：15%（提升收斂速度）
```

**後處理 Pipeline：**

```
RRT* raw path
    ↓
Greedy Visibility Shortcut（移除多餘中間點）
    ↓
Convex Path Optimizer（軟約束平滑，保持安全邊距）
    ↓
Minimum Snap Trajectory（7 次多項式，平滑加速度/jerk）
    ↓
10 Hz setpoint + feedforward velocity 發佈
```

---

### 4.3 Convex Path Optimizer（`convex_path_optimizer.py`）

**角色：** 將 RRT* 的折線路徑平滑化，同時保持安全距離。

**最佳化問題（CVXPY QP）：**

```
minimize:  ||waypoints - original_path||² + λ × smoothness_penalty
subject to:
  ‖wp_i - obs_j‖ ≥ r_obs + r_drone + margin  (碰撞約束，線性化)
  z ∈ [0.5, 3.0]
  y ∈ [-1.5, 1.5]
  x ∈ [-1.0, 24.0]
```

障礙物以 `BoxObstacle` 物件表示，提供 `min_clearance_sq(point)` 距離查詢。

---

### 4.4 Minimum Snap Trajectory（`min_snap_trajectory.py`）

**角色：** 將平滑 waypoints 轉換為在時間上可取樣的連續軌跡。

**理論：** 最小化 snap（4 階導數）的積分，保證飛行動作流暢、耗能低：

```
minimize  ∫ ‖d⁴p/dt⁴‖² dt
```

**實作：**
- 每段 7 次多項式（8 個係數 / 軸）
- 段時間自動估算：`t_seg = max(d/v_max, √(2d/a_max)) × 1.65`
- 位置、速度、加速度在 waypoint 處連續
- 輸出：`sample(t)` → (position, velocity, acceleration)

---

### 4.5 CBF Safety Monitor（`cbf_safety_monitor.py`）

**角色：** 即時安全守衛，獨立於規劃器，防止碰撞。

**Barrier Function：**

```
h(x) = min_dist - R_SAFE
R_SAFE = 0.60 m
```

**雙重距離估測（互補）：**

| 方法 | 資料來源 | 特點 |
|------|---------|------|
| Depth Camera | `/simple_drone/depth/points` (PointCloud2) | 偵測未知障礙物，有視角盲區 |
| Geometric Prediction | GT Pose + `corridor_map.py` | 360° 全覆蓋，即時幾何計算 |

**觸發邏輯：**

```
min_dist > 1.0 m      → SAFE
0.60 < min_dist ≤ 1.0 → WARNING（mission_control 降速至 30%）
min_dist ≤ 0.60 m     → BRAKE（歸零速度，觸發 replan，3 秒冷卻）
```

BRAKE 時同時發佈 `/cbf/brake` → mission_control 切換至 REPLANNING 狀態，並發布 `/planner/replan_request` 給規劃器以當前位置重規。

---

### 4.6 AprilTag 精準降落（`apriltag_landing.py`）

**角色：** 利用視覺定位，在終點 AprilTag 平台上精準降落。

**雙標記策略：**

| 標記 | ID | 尺寸 | 使用時機 |
|------|----|------|---------|
| 大標記 | 0 | 0.8 × 0.8 m | z > 1.0 m（遠距偵測穩定） |
| 小標記 | 1 | 0.15 × 0.15 m | z < 1.0 m（近距精度高） |

**兩階段降落流程：**

**Phase 1：SE(3) 接近**
- 與 mission_control 相同的 P 控制律
- 飛至目標上方 0.3 m 範圍內

**Phase 2：PD 影像對準 + 下降**

```python
cx_norm = (tag.centre.x / IMG_W) - 0.5   # [-0.5, 0.5]
cy_norm = (tag.centre.y / IMG_H) - 0.5

cmd.linear.y = -(cx_norm * Kp + cx_dot * Kd)   # 影像 x → 機體 y
cmd.linear.x = -(cy_norm * Kp + cy_dot * Kd)   # 影像 y → 機體 x

Kp = 0.5,  Kd = 0.3
```

**Yaw 鎖定機制：** 偵測到標記後記錄初始 yaw，下降過程維持固定，避免 yaw 旋轉導致影像坐標系與機體坐標系失配。

**高度策略：**
- 偏移 > 0.08 m：維持高度，先對準再下降
- 偏移 ≤ 0.08 m：以 0.15 m/s 下降
- z < 0.35 m：標記已超出視野，強制直接下降
- z < 0.15 m：發送 Land 指令

**標記丟失處理：** 30 幀未偵測到 → 爬升 0.3 m，以 ±0.5 m 十字形搜尋。

---

## 5. Demo 飛行流程

```
t = 0s
  Gazebo 啟動 + 無人機 spawn

t = 12s
  AprilTag detection node 啟動

t = 14s
  rrt_planner_node + cbf_safety_monitor 啟動（平行）

t = 16s
  mission_control + apriltag_landing 啟動

t = 25s
  自動發布 /mission/start → 任務開始

─────────── 任務執行 ───────────

[TAKEOFF]
  • P 控制器爬升至 z = 1.8 m
  • 穩定 3 秒

[WAIT_PLAN]
  • RRT* 規劃路徑（~5s）
  • Convex Opt → MinSnap 生成軌跡

[NAVIGATE_AVOID]
  • 跟蹤 10 Hz setpoint 穿越 slalom
  • CBF 持續監控（WARNING → 降速；BRAKE → replan）
  • 重規劃：以當前位置為新起點，重跑完整規劃 pipeline

[APPROACH_PAD]
  • 距終點 < 1 m 時切換
  • 關閉 CBF 避障（避免干擾降落）
  • SE(3) 精準接近

[LAND_APRILTAG]
  • 交棒給 apriltag_landing.py
  • 大標記對準 → 下降 → 切換小標記 → 精準著陸

[DONE]
  • 任務完成，記錄至 ROS 2 bag
```

---

## 6. 技術亮點

### SE(3) 控制架構
位置控制採用 SO(3) 誤差（Lie group 表示），避免 Euler 角的 gimbal lock 問題，yaw 指令以角速度誤差 + 阻尼項表達，控制品質更穩定。

### 階層式運動規劃
```
全域規劃（RRT*）
    ↓ 幾何可行路徑
軌跡最佳化（Convex Opt + MinSnap）
    ↓ 動力學可行軌跡
低階控制（SE(3) P controller）
    ↓ cmd_vel
```

### 雙重安全保護
CBF 同時使用深度相機（感測器，應對未知障礙物）與幾何模型（解析解，360° 無盲區），兩者互補，觸發 BRAKE 後自動重規劃，不依賴人工介入。

### 視覺降落雙標記策略
遠距用大標記（穩定偵測），近距換小標記（高精度定位），加上 yaw 鎖定避免坐標系混亂，解決單一標記在不同高度偵測可靠性不一致的問題。

### 完全自動化 Launch
`demo_full.launch.py` 以時序延遲確保各節點依序初始化，`auto_start:=true` 可實現零人工介入的端到端 demo。

---

## 7. Demo 飛行結果分析

以下三張圖來自 `ws/flight_demo_1/` 的錄製資料，由 `plot_flight_analysis.py` 讀取 ROS 2 bag 產生。

---

### 7.1 飛行軌跡（`flight_trajectory.png`）

![flight_trajectory](ws/flight_demo_1/flight_trajectory.png)

俯視圖中橘線為規劃器發出的 setpoint 路徑，綠線為無人機實際飛行軌跡。可以觀察到：

- **軌跡追蹤良好**：實際軌跡（綠）與規劃路徑（橘）高度吻合，SE(3) P 控制器在整段 22 m 走廊中都能穩定跟蹤，無明顯偏移。
- **CBF 事件集中在障礙物附近**：黃點（WARNING）密集出現在每個障礙柱旁側，紅點（BRAKE）則對應到無人機與障礙物距離進入安全邊界的瞬間，符合預期的觸發位置。
- **重規劃後路徑收斂**：多次 BRAKE → replan 後，每段新路徑仍能正確繞過障礙並向終點推進，系統整體穩定。

**缺點：** 目前避障僅依賴前置深度相機（FOV 有限）搭配幾何模型。在真實場景中若出現側方或後方的未知障礙物，前置深度相機完全無法偵測，僅靠幾何 CBF 也只對已知靜態障礙物有效。若要應對動態或未知環境，需要加裝多方向感測器（如 360° LiDAR 或多組深度相機），才能提供全向距離資訊。

---

### 7.2 CBF 安全監控（`cbf_analysis.png`）

![cbf_analysis](ws/flight_demo_1/cbf_analysis.png)

上圖為 X/Y 位置隨時間變化，下圖為 CBF 狀態（SAFE / WARNING / BRAKE）與 BRAKE trigger、Replan ready 事件標記。

**整體統計：BRAKE 146 次，WARNING 886 次。**

- **X 位置呈階梯狀前進**：每次 BRAKE 觸發後無人機暫停（速度歸零），等待 replan 完成再繼續，因此 X 方向進度出現明顯的停頓段。這是 RRT* + Convex Opt + MinSnap 完整 pipeline 耗時（數秒）造成的直接影響。
- **WARNING 期間持續前進**：WARNING 狀態下速度降為 30%，X 仍緩慢推進，顯示 CBF 的分級降速設計有效延緩碰撞風險，同時不完全停止任務。
- **CBF 的核心價值**：CBF 作為獨立的安全層，在規劃器路徑不夠精準或跟蹤偏差累積時提供最後一道防線，確保無人機在模擬中全程零碰撞。若沒有 CBF，單靠開迴路的 MinSnap 軌跡跟蹤無法保證面對偏差時的安全性。

**改進方向：** 目前 BRAKE 觸發後需等待完整 replan（RRT* 耗時約 2–5 s），導致整段飛行時間拉長至約 200 s。若要讓系統達到真正的即時避障，有兩個主要方向：

1. **更換即時規劃演算法**：以 MPPI、MPC 或 online RRT 取代離線 RRT*，可在 100 ms 內重新規劃，消除停頓。
2. **調整 CBF 安全邊距**：擴大 WARNING 區間（如從 1.0 m 提升至 1.5 m），讓無人機更早降速，減少需要完全 BRAKE 的次數，降低重規劃頻率。

---

### 7.3 降落精度（`landing_precision.png`）

![landing_precision](ws/flight_demo_1/landing_precision.png)

圖中顯示降落前最後 20 秒的水平位置分布（藍點）與最終著陸點（紅點），以 0.1 m、0.2 m、0.5 m 精度圈標示。

**最終降落誤差：0.0001 m**（目標 (22, 0)，實際 (22.000, 0.000)）。

- 著陸點完全落在最內圈（0.1 m）內，幾乎與目標重合，驗證了雙標記 PD 控制策略的有效性。
- 最後 20 秒的位置分布可看出無人機在下降過程中持續對準中心，沒有明顯的橫向漂移。
- 誤差極小的主因是：PD 影像控制在 z < 1 m 後切換至小標記（0.15 m），提供更高的角解析度；加上 yaw 鎖定避免降落過程中坐標軸旋轉引入系統誤差。

---

## 8. 檔案索引

| 檔案 | 功能 |
|------|------|
| `scripts/mission_control.py` | 任務狀態機、低階控制律 |
| `scripts/rrt_planner_node.py` | RRT* 規劃 + 後處理 pipeline |
| `scripts/cbf_safety_monitor.py` | CBF 安全監控 |
| `scripts/apriltag_landing.py` | 視覺精準降落 |
| `scripts/min_snap_trajectory.py` | Minimum snap 軌跡生成 |
| `scripts/convex_path_optimizer.py` | Convex QP 路徑平滑 |
| `scripts/corridor_map.py` | 環境常數定義 |
| `scripts/plot_flight_analysis.py` | 飛行後分析（讀 ROS bag） |
| `launch/demo_full.launch.py` | 完整自動化啟動 |
| `worlds/corridor.world` | Gazebo 障礙物走廊 |
| `urdf/sjtu_drone.urdf.xacro` | 無人機模型描述 |
