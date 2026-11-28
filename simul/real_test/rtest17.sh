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

L=$R/log17; mkdir -p $L
BASE="-p use_sim_time:=true -p output:=twist -p wheelbase:=0.24 -p v_min:=0.25 -p reverse_speed:=0.2 -p v_max:=1.0 -p a_lat_max:=1.0 -p a_long_max:=0.8 -p a_brake:=1.0 -p a_emerg:=1.5"
declare -A CMD=(
 [oldC]="$R/real/raceline_pursuit_old.py --ros-args $BASE -p v_avoid:=0.6 -p v_gap_min:=0.6 -p gap_full:=0.20"
 [oldwk]="$R/real/raceline_pursuit_old.py --ros-args $BASE -p v_avoid:=0.6 -p v_gap_min:=1.0 -p local_length:=2.0 -p local_length_max:=2.0"
 [new]="$R/real/raceline_pursuit_real.py --ros-args $BASE -p steer_trigger:=2.0"
 [new05]="$R/real/raceline_pursuit_real.py --ros-args $BASE -p safety_margin:=0.05"
)
ORDER="new"
summ(){ f=$L/run_$1.log; echo "[$1] $(grep -o '랩타임 [0-9.]*' $f | head -1) | 걸림 $(grep -c '움직이지 않음' $f) 후진 $(grep -c '후진 복구 (' $f) 대기 $(grep -c '후진 대신 정지 대기' $f) | TTC $(grep -o 'TTC 감속 [0-9]*' $f | grep -o '[0-9]*') | $(grep -o '늦은 브레이크 [0-9.]* s, 급회피 [0-9.]* s' $f) | $2"; }
# 상대 리모: 이름 모드 속도 오프셋 출발거리(우리 출발점 기준 앞)
MOVERS="m1:cruise:0.40:0.0:3.0 m2:cruise:0.55:0.2:6.5 m3:defend:0.50:0.0:10.0 m4:brake:0.50:-0.1:13.5"
RL=$R/real/q1_raceline_real.csv; GRID=$R/real/maps/q1_grid.npz
echo "== 상대 리모 4대와 레이싱 (느린 0.4 / 옆 차선 0.55 / 막는 0.5 / 급정거 0.5)"
for REP in 1 2 3; do for K in $ORDER; do
  start_sim ifac_roboracer
  for M in $MOVERS; do IFS=: read NM MD SP OF S0 <<< "$M"
    sed "s#<model name=\"mover\">#<model name=\"$NM\">#; s#/mover<#/$NM<#" $R/mover.sdf > $L/$NM.sdf
    read X Y YW <<< "$(python3 $R/race_spawn.py $RL $S0 $OF)"
    ros2 run gazebo_ros spawn_entity.py -file $L/$NM.sdf -entity $NM -x $X -y $Y -z 0.02 -Y $YW > $L/spawn_$NM.log 2>&1
    python3 -u $R/race_mover.py $RL $L/mv_${NM}_${K}_$REP.csv $NM $MD $SP $OF $GRID > $L/mv_${NM}_${K}_$REP.log 2>&1 & pids+=($!)
  done
  run_lap race_${K}_$REP python3 -u ${CMD[$K]}
  stop_all
  grep -aq "gzserver.*exit code 255" $L/sim_ifac_roboracer.log && echo "!! race_${K}_$REP gzserver 죽음 → 무효"
  G=""; for M in $MOVERS; do NM=${M%%:*}; G="$G $NM=$(python3 $R/mgmove.py $L/traj_race_${K}_$REP.csv $L/mv_${NM}_${K}_$REP.csv 2>&1 | tail -1 | grep -o '[0-9.]*$')"; done
  summ race_${K}_$REP "상대와 최소 간격 cm:$G"
done; done
echo ALLDONE
