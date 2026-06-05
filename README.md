# Multirotor Final Project — Autonomous Drone Slalom Demo

ROS 2 Humble + Gazebo 11，無人機自主起飛、穿越走廊、AprilTag 精準降落。

> 詳細實作說明與結果分析請見 [report.md](report.md)

---

## 系統需求

| 項目 | 版本 / 規格 |
|------|------------|
| OS | Ubuntu 22.04（或任何支援 Docker 的 Linux） |
| Docker | 24+ |
| docker compose | v2（`docker compose` 指令） |
| GPU | NVIDIA GPU + nvidia-container-toolkit |

> **無 NVIDIA GPU？** 編輯 `docker-compose.yml`，移除 `deploy.resources.reservations.devices` 整個區塊，Gazebo 會改用 CPU 軟體渲染（較慢）。

---

## 快速開始

### 1. Clone repo

```bash
git clone <repo-url>
cd mutirotor_final_project
```

### 2. Build Docker image（首次約 10–20 分鐘）

```bash
docker compose build
```

### 3. 啟動容器

```bash
docker compose up -d
```

### 4. 開瀏覽器連 noVNC 桌面

```
http://localhost:6080/vnc.html
密碼：dronedemo
```

> 若從另一台機器連線，將 `localhost` 換成主機 IP：`ip addr show | grep "inet " | grep -v 127`

---

## 編譯 ROS 2 workspace

容器啟動後，開一個 terminal 進入容器並編譯：

```bash
docker exec -it drone-demo bash

cd /root/ws
colcon build
source install/setup.bash
```

> 之後每次重開容器都需要重新 `source install/setup.bash`，或直接在 noVNC 桌面的 terminal 執行。

---

## 執行完整 Demo

編譯完成後，在容器內執行：

```bash
cd /root/ws
source install/setup.bash

ros2 launch drone_demo_pkg demo_full.launch.py
```

### Launch 參數（選填）

| 參數 | 預設 | 說明 |
|------|------|------|
| `auto_start` | `true` | `true`：約 25 秒後自動起飛；`false`：手動觸發 |
| `rviz` | `false` | `true`：同時開啟 RViz 可視化 |

範例：手動觸發 + 開 RViz：

```bash
ros2 launch drone_demo_pkg demo_full.launch.py auto_start:=false rviz:=true
```

手動起飛指令（`auto_start:=false` 時使用）：

```bash
ros2 topic pub /mission/start std_msgs/msg/Bool "data: true" --once
```

---

## Demo 流程說明

```
啟動後自動執行：
  t=0s    Gazebo + 無人機 spawn
  t=12s   AprilTag 偵測節點
  t=14s   RRT* 規劃器 + CBF 安全監控
  t=16s   Mission Control + 降落節點
  t=25s   自動起飛（auto_start:=true 時）

飛行序列：
  起飛（1.8 m）→ RRT* 路徑規劃 → 穿越 slalom 走廊（CBF 保護）
  → 接近終點 → AprilTag 精準降落
```

---

## 常用指令

```bash
# 進入容器
docker exec -it drone-demo bash

# 查看即時 log
docker compose logs -f

# 停止容器
docker compose down

# 重新 build（更新 Dockerfile 後）
docker compose build --no-cache
```

---

## 專案結構

```
.
├── Dockerfile
├── docker-compose.yml
├── entrypoint.sh
├── report.md                          ← 實作報告
└── ws/
    └── src/
        └── drone_demo_pkg/
            ├── CMakeLists.txt
            ├── package.xml
            ├── launch/
            │   ├── demo_full.launch.py    ← 完整自動化 demo
            │   ├── demo_gazebo.launch.py  ← Gazebo + 無人機
            │   └── apriltag.launch.py     ← AprilTag 偵測
            ├── scripts/
            │   ├── mission_control.py     ← 狀態機
            │   ├── rrt_planner_node.py    ← RRT* 規劃
            │   ├── cbf_safety_monitor.py  ← CBF 安全層
            │   ├── apriltag_landing.py    ← 精準降落
            │   ├── min_snap_trajectory.py
            │   ├── convex_path_optimizer.py
            │   └── corridor_map.py
            ├── worlds/corridor.world
            ├── models/                    ← AprilTag 地標模型
            ├── meshes/                    ← 無人機 3D 模型
            ├── urdf/sjtu_drone.urdf.xacro
            └── config/drone_debug.rviz
```
