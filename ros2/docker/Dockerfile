# syntax=docker/dockerfile:1
# 本組 ROS 2 映像（E03；決策 D16、D03、D17、D10）｜負責：C
#
# 上游 wildbot_workspace（commit b13c4b9）的 Dockerfile 再加：nav2-bringup、slam_toolbox、
# explore_lite、robot_localization、vision_msgs、depth_image_proc、ultralytics、wit_ros2_imu。
# 車上與筆電用同一個映像（D10）。ROS 相依套件以 ros2/wildbot_team_ros/package.xml 為唯一來源，
# 這裡用 rosdep 照它安裝，不另列一份。
#
# 從原始碼建置、覆蓋 apt 版的套件放在 /ext（overlay）：
#   - slam_toolbox 2.8.5＋ros2/patches/slam_toolbox-map-edge.patch（外牆缺格；上游 PR #911）
#   - m-explore-ros2 326cf8a＋ros2/patches/m-explore-centroid.patch（explore_lite 沒有 Jazzy apt 套件；
#     邊界中心偏移，上游 issue #57）
#   - yahaoom_CMP10A_IMU ff674d0 的 wit_ros2_imu（CMP10A IMU 驅動，決策 D03）
#
# 建置（repo 根目錄，Git Bash；context 是 ros2/）：
#   docker build -t wildbot_team -f ros2/docker/Dockerfile ros2
# 筆電模擬（Unity 連 127.0.0.1:9090–9093 到 UnityBridgeNode）：
#   MSYS_NO_PATHCONV=1 docker run -it --rm --name wildbot-team -p 127.0.0.1:9090-9093:9090-9093 \
#     -v "$(pwd -W):/workspaces/src/wildbot_team" wildbot_team
#   容器內：cd /workspaces && colcon build --symlink-install --packages-select wildbot_navfn_grid wildbot_team_ros \
#           && source install/setup.bash
# 車上的用法：上游容器照常啟動（launch_shell.sh → 00_start_all.sh），本組映像另開容器加入同一
# docker 網路（--network compose_my_bridge_network、--device /dev/imu），見 docs/platform_notes.md「實車建圖啟動」。

# 上游基底映像（只有 amd64）；固定 digest，換版時一併更新這行與 docs/platform_notes.md
ARG BASE_IMAGE=ghcr.io/wildbot-ncku/wildbot_base_image:latest@sha256:36c5e16bcddef7b00112cc2b11e15dd7e375779d5045d3e87495ff6768038e19
FROM ${BASE_IMAGE}

SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV ROS_DISTRO=jazzy \
    DEBIAN_FRONTEND=noninteractive \
    PIP_BREAK_SYSTEM_PACKAGES=1 \
    PIP_NO_CACHE_DIR=1

ARG SLAM_TOOLBOX_REF=2.8.5
ARG M_EXPLORE_COMMIT=326cf8a
ARG WIT_IMU_COMMIT=ff674d0
# torch 的 wheel 來源；預設 CPU 版（車上沒有 NVIDIA GPU，待 E01 確認）。筆電要 CUDA 時改成
# --build-arg TORCH_INDEX=https://download.pytorch.org/whl/cu128
ARG TORCH_INDEX=https://download.pytorch.org/whl/cpu
ARG ULTRALYTICS_VERSION=8.4.231

# 1. 基本工具與 Cyclone DDS（WSL mirrored 網路下 Fast DDS 找不到節點，見 docs/platform_notes.md）；
#    STVL：實車建圖的局部即時深度層（D47）
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        git python3-pip python3-colcon-common-extensions python3-rosdep \
        ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
        ros-${ROS_DISTRO}-spatio-temporal-voxel-layer && \
    rm -rf /var/lib/apt/lists/*

# 2. 本組套件的 ROS 相依（照 package.xml；explore_lite 由第 3 步從原始碼建置）
COPY wildbot_team_ros/package.xml /tmp/deps/wildbot_team_ros/package.xml
RUN apt-get update && \
    { [ -f /etc/ros/rosdep/sources.list.d/20-default.list ] || rosdep init; } && \
    rosdep update --rosdistro ${ROS_DISTRO} && \
    source /opt/ros/${ROS_DISTRO}/setup.bash && \
    rosdep install -y --rosdistro ${ROS_DISTRO} --from-paths /tmp/deps --ignore-src \
        --skip-keys "explore_lite explore_lite_msgs" && \
    rm -rf /var/lib/apt/lists/* /tmp/deps

# 3. 從原始碼建置的 overlay：/ext
COPY patches /ext/patches
# Windows 的 clone（core.autocrlf=true）會把 patch 轉成 CRLF，git apply 就對不上，先轉回 LF
RUN sed -i 's/\r$//' /ext/patches/*.patch
WORKDIR /ext/src
RUN git clone --branch ${SLAM_TOOLBOX_REF} --depth 1 https://github.com/SteveMacenski/slam_toolbox.git && \
    git -C slam_toolbox apply /ext/patches/slam_toolbox-map-edge.patch && \
    git clone https://github.com/robo-friends/m-explore-ros2.git && \
    git -C m-explore-ros2 checkout ${M_EXPLORE_COMMIT} && \
    git -C m-explore-ros2 apply /ext/patches/m-explore-centroid.patch && \
    rm -rf m-explore-ros2/map_merge && \
    git clone https://github.com/alianlbj23/yahaoom_CMP10A_IMU.git /tmp/imu && \
    git -C /tmp/imu checkout ${WIT_IMU_COMMIT} && \
    mv /tmp/imu/wit_ros2_imu . && rm -rf /tmp/imu
WORKDIR /ext
# wit_ros2_imu 的視覺化相依（rviz、rosbridge、foxglove）只有它的示範 launch 用到，不裝
RUN apt-get update && \
    source /opt/ros/${ROS_DISTRO}/setup.bash && \
    rosdep install -y --rosdistro ${ROS_DISTRO} --from-paths src --ignore-src \
        --skip-keys "rviz2 rviz_imu_plugin rosbridge_server foxglove_bridge" && \
    colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
        --event-handlers console_direct- && \
    rm -rf build log /var/lib/apt/lists/*

# 4. ultralytics（YOLO 推論）。numpy、opencv 限制在系統 numpy 1.x 能用的版本，
#    避免 pip 換掉 ROS 套件依賴的 numpy
RUN printf 'numpy<2\nopencv-python<4.12\n' > /tmp/constraints.txt && \
    pip3 install --index-url ${TORCH_INDEX} -c /tmp/constraints.txt torch torchvision && \
    pip3 install -c /tmp/constraints.txt ultralytics==${ULTRALYTICS_VERSION} && \
    rm /tmp/constraints.txt

# 5. 執行環境：/opt/ros → /ext → /workspaces（有建置時）；common/ 經 PYTHONPATH 匯入
ENV PYTHONPATH=/workspaces/src/wildbot_team
COPY docker/wildbot_entrypoint.bash /wildbot_entrypoint.bash
RUN sed -i 's/\r$//' /wildbot_entrypoint.bash && chmod +x /wildbot_entrypoint.bash && \
    printf '%s\n' '# wildbot_team：overlay 要在 /opt/ros 之後 source' \
        'source /ext/install/setup.bash' \
        '[ -f /workspaces/install/setup.bash ] && source /workspaces/install/setup.bash' \
        >> /etc/bash.bashrc

WORKDIR /workspaces
ENTRYPOINT ["/wildbot_entrypoint.bash"]
CMD ["bash", "-l"]
