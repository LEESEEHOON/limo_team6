#!/bin/bash
export ROS_LOCALHOST_ONLY=1 GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345
source /opt/ros/humble/setup.bash; source /home/seehoon/Documents/ws_limo_humble/install/setup.bash
WS=/home/seehoon/Documents/ws_limo_humble; cd $WS; R=/tmp/rtest2; L=$R/log3; mkdir -p $L
WD=src/limo_ros2/limo_car/worlds/roboracer; W=${1:-ifac_roboracer_obstacles_1}; TAG=${2:-new}
SIMP="-p use_sim_time:=true -p output:=twist -p wheelbase:=0.24 -p v_max:=1.0 -p v_avoid:=0.6 -p v_min:=0.25 -p a_lat_max:=0.8 -p a_long_max:=0.6 -p v_gap_min:=0.4 -p a_brake:=0.6 -p reverse_speed:=0.2 $3"
ros2 launch limo_car roboracer_sim.launch.py gui:=false rviz:=false world:=$WD/$W.world > $L/sim.log 2>&1 & S=$!; sleep 35
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=src/limo_ros2/limo_slam/config/mapper_params_online_async.yaml use_sim_time:=true > $L/slam.log 2>&1 & M=$!; sleep 15
python3 -u $WS/.qtest/pose_rec.py $L/traj_$TAG.csv >/dev/null 2>&1 & P1=$!
python3 -u $R/cmdrec.py $L/cmd_$TAG.csv >/dev/null 2>&1 & P2=$!
python3 -u $R/real/raceline_pursuit_real.py --ros-args $SIMP > $L/run_$TAG.log 2>&1 & P3=$!
for i in $(seq 1 40); do sleep 5; grep -q '완주' $L/run_$TAG.log && break; done
sleep 2; kill -INT $P1 $P2 $P3 $M $S; sleep 6
for n in gzserver async_slam_toolbox_node robot_state_publisher ackermann_twist_adapter pose_rec cmdrec raceline_pursuit; do pkill -9 -f $n; done
grep -E '완주|최소 간격' $L/run_$TAG.log; echo DONE3
