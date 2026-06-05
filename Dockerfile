FROM osrf/ros:humble-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble

# ── 基礎工具 ────────────────────────────────────────────────
RUN apt-get update && apt-get install -y \
    git wget curl gnupg2 lsb-release \
    python3-pip python3-colcon-common-extensions python3-rosdep \
    python3-vcstool \
    # Gazebo Classic 11
    gazebo libgazebo-dev ros-humble-gazebo-ros-pkgs \
    # 視覺 / 點雲
    ros-humble-octomap ros-humble-octomap-ros \
    ros-humble-octomap-server \
    ros-humble-pcl-conversions ros-humble-pcl-ros \
    # AprilTag
    ros-humble-apriltag-ros \
    # 工具
    ros-humble-rqt ros-humble-rqt-common-plugins \
    ros-humble-rviz2 ros-humble-image-transport-plugins \
    ros-humble-cv-bridge \
    # VNC / 桌面
    xfce4 xfce4-goodies xterm \
    tigervnc-standalone-server tigervnc-common \
    novnc websockify \
    dbus-x11 x11-xserver-utils \
    && rm -rf /var/lib/apt/lists/*

# ── Python 依賴 ──────────────────────────────────────────────
RUN pip3 install --no-cache-dir \
    numpy \
    scipy \
    cvxpy \
    matplotlib

# ── 建立 workspace 並 clone sjtu_drone ──────────────────────
RUN mkdir -p /ros2_ws/src && \
    cd /ros2_ws/src && \
    git clone https://github.com/NovoG93/sjtu_drone.git -b ros2

RUN cd /ros2_ws && \
    . /opt/ros/humble/setup.sh && \
    apt-get update && \
    rosdep update && \
    rosdep install -r -y --from-paths src --ignore-src --rosdistro humble \
        --skip-keys "imu_tools" && \
    colcon build --packages-select-regex sjtu* \
    && rm -rf build log

# ── 預下載 Gazebo model（避免每次啟動等待）──────────────────
RUN mkdir -p /root/.gazebo/models && \
    cd /root/.gazebo/models && \
    for model in ground_plane sun sky skybox \
                 construction_cone jersey_barrier \
                 grey_wall willowgarage; do \
        wget -q --tries=3 --timeout=30 \
            "http://models.gazebosim.org/${model}/model.tar.gz" \
            -O ${model}.tar.gz \
        && tar xzf ${model}.tar.gz \
        && rm ${model}.tar.gz \
        && echo "✅ ${model}" \
        || echo "⚠️  ${model} skipped"; \
    done

# ── VNC 設定 ────────────────────────────────────────────────
ENV VNC_PORT=5900
ENV NOVNC_PORT=6080
ENV VNC_RESOLUTION=1600x900
ENV VNC_PW=dronedemo

RUN mkdir -p /root/.vnc && \
    echo "${VNC_PW}" | vncpasswd -f > /root/.vnc/passwd && \
    chmod 600 /root/.vnc/passwd

# xstartup：啟動 XFCE 桌面
RUN echo '#!/bin/bash\n\
unset SESSION_MANAGER\n\
unset DBUS_SESSION_BUS_ADDRESS\n\
exec startxfce4' > /root/.vnc/xstartup && \
    chmod +x /root/.vnc/xstartup

# ── 環境變數 ────────────────────────────────────────────────
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc && \
    echo "source /ros2_ws/install/setup.bash" >> /root/.bashrc && \
    echo 'if [ -f /root/ws/install/setup.bash ]; then source /root/ws/install/setup.bash; fi' >> /root/.bashrc && \
    echo "export DISPLAY=:1" >> /root/.bashrc && \
    echo "export LIBGL_ALWAYS_SOFTWARE=0" >> /root/.bashrc

# ── entrypoint ──────────────────────────────────────────────
COPY entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

EXPOSE ${VNC_PORT} ${NOVNC_PORT}

ENTRYPOINT ["/entrypoint.sh"]