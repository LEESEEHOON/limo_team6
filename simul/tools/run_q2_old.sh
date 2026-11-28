#!/bin/bash
# usage: run_q2.sh <world_name> <tag> [extra pursuit args]
export ROS_LOCALHOST_ONLY=1 GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345
source /opt/ros/humble/setup.bash; source /home/seehoon/Documents/ws_limo_humble/install/setup.bash
cd /home/seehoon/Documents/ws_limo_humble
W=src/limo_ros2/limo_car/worlds/roboracer/$1.world; T=$2; shift 2
ros2 launch limo_car roboracer_sim.launch.py gui:=false rviz:=false world:=$W > /tmp/q2_${T}_sim.log 2>&1 & P1=$!
sleep 35
ros2 launch slam_toolbox localization_launch.py slam_params_file:=src/limo_ros2/limo_slam/config/mapper_params_localization.yaml use_sim_time:=true > /tmp/q2_${T}_loc.log 2>&1 & P2=$!
sleep 15
python3 -u .qtest/pose_rec.py .qtest/traj_${T}.csv > /dev/null 2>&1 & P3=$!
python3 -u src/limo_ros2/limo_slam/scripts/raceline_pursuit_switching_backup.py "$@" > /tmp/q2_${T}_run.log 2>&1 & P4=$!
for i in $(seq 1 120); do sleep 5; grep -q '완주' /tmp/q2_${T}_run.log && break; done
sleep 2
kill -INT $P4 $P3 $P2 $P1; sleep 8
pkill -9 gzserver; pkill -9 -f localization_slam_toolbox_node; pkill -9 -f robot_state_publisher; pkill -9 -f ackermann_twist_adapter
cp /tmp/q2_${T}_run.log .qtest/
echo DONE >> /tmp/q2_${T}_run.log
