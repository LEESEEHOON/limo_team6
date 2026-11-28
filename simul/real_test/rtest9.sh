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
            for n in gzserver async_slam_toolbox_node robot_state_publisher ackermann_twist_adapter pose_rec raceline_pursuit build_raceline_real; do pkill -9 -f $n; done; sleep 3; }
wait_for(){ for i in $(seq 1 $3); do sleep 5; grep -q "$2" $1 && return 0; done; return 1; }
run_lap(){ # $1 tag, rest = command
  local tag=$1; shift
  python3 -u $WS/.qtest/pose_rec.py $L/traj_$tag.csv > /dev/null 2>&1 & local pr=$!
  "$@" > $L/run_$tag.log 2>&1 & local pp=$!
  wait_for $L/run_$tag.log '완주' 60; echo "$tag done=$?"
  sleep 3; kill -INT $pp $pr 2>/dev/null; sleep 3; kill -9 $pp $pr 2>/dev/null; }

L=$R/log9; mkdir -p $L
C="-p a_lat_max:=1.0 -p v_gap_min:=0.6 -p gap_full:=0.20 -p a_brake:=1.0 -p a_long_max:=0.8"
T="$C -p transition_min:=1.8"
declare -A CFG=(
 [C]="$C"
 [trans18]="$T"
 [Tm6]="$T -p safety_margin:=0.06"
 [Tclr]="$T -p clear_pref:=0.25 -p w_clear:=1.2"
 [Tgap]="$T -p gap_full:=0.15 -p v_gap_min:=0.7"
)
ORDER="trans18 Tclr"
MAPS="ifac_roboracer"
for REP in 1; do for W in $MAPS; do
  echo "== $REP $W"; start_sim $W
  for K in $ORDER $ORDER; do run_lap ${K}_${W}_$((++N)) python3 -u $R/real/raceline_pursuit_real.py --ros-args $SIMP ${CFG[$K]}; done
  stop_all
done; done
echo "== 결과"; for f in $L/run_*.log; do echo "$(basename $f) $(grep -o "랩타임 [0-9.]* s" $f|head -1) 비켜감 $(grep -c 비켜감 $f) 후진 $(grep -c "후진 복구 (" $f)"; done; echo ALLDONE; exit 0
for W in $MAPS; do for K in $ORDER; do
  line="[$K $W]"
  for REP in 1 2 3; do f=$L/run_${K}_${W}_$REP.log
    line="$line | $(grep -o '랩타임 [0-9.]*' $f | head -1 | cut -d' ' -f2)s 걸림$(grep -c '움직이지 않음' $f) 후진$(grep -c '후진 복구 (' $f) $(python3 $R/mg.py $L/traj_${K}_${W}_$REP.csv $WS/$WD/$W.world 2>&1 | tail -1 | grep -o 'min_gap_cm=[0-9.]*')"
  done; echo "$line"
done; done
echo ALLDONE
