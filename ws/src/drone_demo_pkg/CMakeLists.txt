cmake_minimum_required(VERSION 3.8)
project(drone_demo_pkg)

find_package(ament_cmake REQUIRED)

# ── Python 節點安裝 ──────────────────────────────────────────────────────────
install(PROGRAMS
  scripts/fly_to.py
  RENAME fly_to
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/apriltag_landing.py
  RENAME apriltag_landing
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/obstacle_avoidance.py
  RENAME obstacle_avoidance
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/mission_control.py
  RENAME mission_control
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/rrt_planner_node.py
  RENAME rrt_planner_node
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/cbf_safety_monitor.py
  RENAME cbf_safety_monitor
  DESTINATION lib/${PROJECT_NAME}
)

# ── 輔助 Python 模組（被各節點 import，需與執行檔同目錄）───────────────────
install(PROGRAMS
  scripts/corridor_map.py
  RENAME corridor_map.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/convex_path_optimizer.py
  RENAME convex_path_optimizer.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS
  scripts/min_snap_trajectory.py
  RENAME min_snap_trajectory.py
  DESTINATION lib/${PROJECT_NAME}
)

# ── Launch / World / URDF / Models 安裝 ─────────────────────────────────────
install(DIRECTORY
  launch
  worlds
  models
  urdf
  meshes
  config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()