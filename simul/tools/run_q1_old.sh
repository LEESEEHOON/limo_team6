#!/bin/bash
# Q1 주행만 확인: q1_test_track + SLAM 매핑 모드 + raceline_pursuit track:=q1 (q1_raceline.csv는 이미 있음)
export ROS_LOCALHOST_ONLY=1 GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345
source /opt/ros/humble/setup.bash; source /home/seehoon/Documents/ws_limo_humble/install/setup.bash
cd /home/seehoon/Documents/ws_limo_humble; T=hq1old
ros2 launch limo_car roboracer_sim.launch.py gui:=false rviz:=false world:=src/limo_ros2/limo_car/worlds/roboracer/q1_test_track.world > /tmp/q2_${T}_sim.log 2>&1 & P1=$!
sleep 35
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=src/limo_ros2/limo_slam/config/mapper_params_online_async.yaml use_sim_time:=true > /tmp/q2_${T}_loc.log 2>&1 & P2=$!
sleep 15
python3 -u src/limo_ros2/limo_slam/scripts/raceline_pursuit_switching_backup.py --ros-args -p track:=q1 > /tmp/q2_${T}_run.log 2>&1 & P4=$!
for i in $(seq 1 100); do sleep 5; grep -q '완주' /tmp/q2_${T}_run.log && break; done
sleep 2; kill -INT $P4 $P2 $P1; sleep 8
pkill -9 gzserver; pkill -9 -f async_slam_toolbox_node; pkill -9 -f robot_state_publisher; pkill -9 -f ackermann_twist_adapter
echo DONE >> /tmp/q2_${T}_run.log
