#!/bin/bash
# 本組映像的 entrypoint（E03）：取代上游 /ros_entrypoint.bash，保留它做的事（/root/.bashrc、
# /opt/ros、$DRIVER_WS 車上驅動、$ROS2_WS），並在 $DRIVER_WS 之後插入 /ext overlay。
# 順序不能反：後 source 的套件優先，/ext 的修補版 slam_toolbox 要蓋過 apt 版。
set -e
source /root/.bashrc
source "/opt/ros/${ROS_DISTRO}/setup.bash" --
if [ -f "${DRIVER_WS}/install/setup.bash" ]; then
  source "${DRIVER_WS}/install/setup.bash"
fi
source /ext/install/setup.bash
if [ -f "${ROS2_WS}/install/setup.bash" ]; then
  source "${ROS2_WS}/install/setup.bash"
fi
exec "$@"
