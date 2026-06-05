CRUISE_HEIGHT = 1.8
START_XY = (0.0, 0.0)
GOAL_XY  = (22.0, 0.0)

FLIGHT_ENVELOPE = {
    'x': (-1.0, 24.0),
    'y': (-1.5, 1.5),   # 夾緊 y 軸，障礙物外邊在 ±1.8~2.0，強制走廊穿越
    'z': (0.5, 3.0),
}

# 從 corridor.world 解析，每個 dict 直接傳入 BoxObstacle(center=..., size=..., safety_margin=0.3)
# pose "cx cy cz 0 0 0" → center；<box><size>sx sy sz</size></box> → size
OBSTACLES_BOX = [
    {'center': [ 4.0,  1.2, 1.25], 'size': [0.6, 1.6, 2.5]},  # obs_1
    {'center': [ 6.5, -1.0, 1.25], 'size': [0.6, 1.6, 2.5]},  # obs_2
    {'center': [ 9.0,  1.2, 1.25], 'size': [0.6, 1.6, 2.5]},  # obs_3
    {'center': [11.5, -1.0, 1.25], 'size': [0.6, 1.6, 2.5]},  # obs_4
    {'center': [14.0,  1.0, 1.25], 'size': [0.6, 1.6, 2.5]},  # obs_5
]
