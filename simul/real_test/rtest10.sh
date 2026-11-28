#!/bin/bash
export ROS_LOCALHOST_ONLY=1 GAZEBO_IP=127.0.0.1 GAZEBO_MASTER_URI=http://127.0.0.1:11345
source /opt/ros/humble/setup.bash; source /home/seehoon/Documents/ws_limo_humble/install/setup.bash
WS=/home/seehoon/Documents/ws_limo_humble; cd $WS
R=/tmp/rtest2; L=$R/log; mkdir -p $L
WD=src/limo_ros2/limo_car/worlds/roboracer
SIMP="-p use_sim_time:=true -p output:=twist -p wheelbase:=0.24 -p v_max:=1.0 -p v_avoid:=0.6 -p v_min:=0.25 -p a_lat_max:=0.8 -p a_long_max:=0.6 -p v_gap_min:=0.4 -p a_brake:=0.6 -p reverse_speed:=0.2"
SLAMY=src/limo_ros2/limo_slam/config/mapper_params_online_async.yaml
pids=()
start_sim(){ ros2 launch limo_car roboracer_sim.launch.py gui:=false rviz:=false world:=$WD/$1.world > $L/sim_$1.log 2>&1 & pids+=($!); sleep 35
             ros2 launch slam_toolbox online_async_launch.py slam_params_file:=$SLAMY use_sim_time:=true > $L/slam_$1.log 2>&1 & pids+=($!); sleep 15; }
stop_all(){ kill -INT ${pids[@]} 2>/dev/null; sleep 6; pids=()
            for n in gzserver async_slam_toolbox_node robot_state_publisher ackermann_twist_adapter pose_rec raceline_pursuit build_raceline_real mover.py spawn_entity; do pkill -9 -f $n; done; sleep 3; }
wait_for(){ for i in $(seq 1 $3); do sleep 5; grep -q "$2" $1 && return 0; done; return 1; }
run_lap(){ # $1 tag, rest = command
  local tag=$1; shift
  python3 -u $WS/.qtest/pose_rec.py $L/traj_$tag.csv > /dev/null 2>&1 & local pr=$!
  "$@" > $L/run_$tag.log 2>&1 & local pp=$!
  wait_for $L/run_$tag.log '완주' 60; echo "$tag done=$?"
  sleep 3; kill -INT $pp $pr 2>/dev/null; sleep 3; kill -9 $pp $pr 2>/dev/null; }

L=$R/log10; mkdir -p $L
C="-p a_lat_max:=1.0 -p v_gap_min:=0.6 -p gap_full:=0.20 -p a_brake:=1.0 -p a_long_max:=0.8 -p a_emerg:=1.5"
OFF="-p use_tracking:=false -p use_ttc:=false -p trans_scales:=[1.0] -p local_length_max:=3.0 -p w_speed:=0.0"
declare -A CFG=(
 [off]="$C $OFF"
 [safe]="$C -p trans_scales:=[1.0] -p local_length_max:=3.0 -p w_speed:=0.0"
 [full]="$C"
)
summ(){ f=$L/run_$1.log; echo "[$1] $(grep -o '랩타임 [0-9.]*' $f | head -1) | 걸림 $(grep -c '움직이지 않음' $f) 후진 $(grep -c '후진 복구 (' $f) | $(grep -o 'TTC 감속 [0-9]*회, 움직이는 장애물 감지 [0-9]*회' $f) | $(grep -o '평균 [0-9.]* ms / 최대 [0-9.]* ms' $f) | $2"; }
echo "== 움직이는 장애물"
for SC in follow reverse; do for REP in 1 2; do for K in off full; do
  start_sim ifac_roboracer
  ros2 run gazebo_ros spawn_entity.py -file $R/mover.sdf -entity mover -x 4.152 -y -0.504 -z 0.02 -Y -0.091 > $L/spawn.log 2>&1
  python3 -u $R/mover.py $R/real/q1_raceline_real.csv $L/mover_${SC}_${K}_$REP.csv $SC > $L/mover_${SC}_${K}_$REP.log 2>&1 & pids+=($!)
  run_lap ${SC}_${K}_$REP python3 -u $R/real/raceline_pursuit_real.py --ros-args $SIMP ${CFG[$K]}
  stop_all
  summ ${SC}_${K}_$REP "$(python3 $R/mgmove.py $L/traj_${SC}_${K}_$REP.csv $L/mover_${SC}_${K}_$REP.csv 2>&1 | tail -1)"
done; done; done
echo "== 고정 장애물 맵"
for REP in 1 2; do for W in ifac_roboracer_obstacles_3 ifac_roboracer_obstacles_1 ifac_roboracer; do
  start_sim $W
  for K in off safe full; do run_lap ${K}_${W}_$REP python3 -u $R/real/raceline_pursuit_real.py --ros-args $SIMP ${CFG[$K]}; done
  stop_all
  for K in off safe full; do summ ${K}_${W}_$REP "$(python3 $R/mg.py $L/traj_${K}_${W}_$REP.csv $WS/$WD/$W.world 2>&1 | tail -1 | grep -o 'min_gap_cm=[0-9.]*')"; done
done; done
echo ALLDONE
