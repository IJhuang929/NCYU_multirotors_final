#!/bin/bash
set -e

# ── 清理舊的 VNC lock ────────────────────────────────────────
rm -f /tmp/.X1-lock /tmp/.X11-unix/X1

# ── 啟動 VNC server（背景）───────────────────────────────────
vncserver :1 \
    -geometry ${VNC_RESOLUTION:-1600x900} \
    -depth 24 \
    -passwd /root/.vnc/passwd \
    -localhost no

echo "✅ VNC server started on :${VNC_PORT:-5900}"

# ── 啟動 noVNC（背景）────────────────────────────────────────
websockify --web=/usr/share/novnc/ \
    --wrap-mode=ignore \
    ${NOVNC_PORT:-6080} \
    localhost:${VNC_PORT:-5900} &

echo "✅ noVNC started on port ${NOVNC_PORT:-6080}"
echo ""
echo "👉 在 Mac 開瀏覽器連 http://<Ubuntu-IP>:6080/vnc.html"
echo "   密碼: ${VNC_PW:-dronedemo}"
echo ""

# ── source ROS 2 ────────────────────────────────────────────
source /opt/ros/humble/setup.bash
source /ros2_ws/install/setup.bash

# ── source 使用者自訂 workspace（掛載於 /root/ws）───────────
if [ -f /root/ws/install/setup.bash ]; then
    source /root/ws/install/setup.bash
fi

export DISPLAY=:1

# ── 執行傳入的指令，或預設進 bash ────────────────────────────
if [ $# -eq 0 ]; then
    exec /bin/bash
else
    exec "$@"
fi
