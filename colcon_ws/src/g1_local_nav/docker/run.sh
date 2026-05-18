#!/bin/bash
# 启动 g1nav 容器 (host 网络 + 特权 + 挂载 workspace 和 /dev)。
# 用法:
#   bash docker/run.sh              -> 进入交互 shell
#   bash docker/run.sh <命令...>    -> 在容器内执行命令
set -e
WS="/home/unitree/my_ros2_workspace"

INNER='
source /opt/ros/humble/setup.bash
[ -f /workspace/colcon_ws/install/setup.bash ] && source /workspace/colcon_ws/install/setup.bash
export LD_LIBRARY_PATH=/workspace/Livox-SDK2/build/sdk_core:$LD_LIBRARY_PATH
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
'

if [ "$#" -eq 0 ]; then
  CMD="$INNER; exec bash"
else
  CMD="$INNER; $*"
fi

sudo docker run -it --rm --network host --privileged \
  -v "$WS":/workspace \
  -v /dev:/dev \
  g1nav:latest bash -lc "$CMD"
