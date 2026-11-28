#!/bin/bash
# 컨테이너 시작(docker start) 때 CMD로 자동 실행되면 건너뜀 → 직접 실행할 때만 시뮬레이션을 띄운다
if [ "$PPID" = 1 ]; then echo "[sim.sh] auto-start skipped. 직접 실행: ./sim.sh"; exit 0; fi
export ROS_LOCALHOST_ONLY=1
export GAZEBO_IP=127.0.0.1
export GAZEBO_MASTER_URI=http://127.0.0.1:11345
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch limo_car roboracer_sim.launch.py
