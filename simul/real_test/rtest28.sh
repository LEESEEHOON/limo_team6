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
  python3 -u $R/gt_rec.py $L/gt_$tag.csv > /dev/null 2>&1 & local gr=$!
  "$@" > $L/run_$tag.log 2>&1 & local pp=$!
  wait_for $L/run_$tag.log '완주' 60; echo "$tag done=$?"
  sleep 3; kill -INT $pp $pr $gr 2>/dev/null; sleep 3; kill -9 $pp $pr $gr 2>/dev/null; }

L=$R/log28; mkdir -p $L
BASE="-p use_sim_time:=true -p output:=twist -p wheelbase:=0.24 -p v_min:=0.25 -p reverse_speed:=0.2 -p v_max:=1.0 -p a_lat_max:=1.0 -p a_long_max:=0.8 -p a_brake:=1.0 -p a_emerg:=1.5"
P=$R/real/raceline_pursuit_real.py
declare -A CMD=(
 [N]="$P --ros-args $BASE"
 [T]="$P --ros-args $BASE -p use_tracking:=true"
)
ORDER="${ORDER:-N T}"
# 상황: 이름|상대(이름:모드:속도:오프셋:출발거리)|추가 인자
SCEN=(
 #"grid|a1:cruise:0.65:0.35:0.0 a2:cruise:0.75:0.0:-0.7|"
 #"fastbehind|b1:cruise:0.95:0.0:-1.5 b2:cruise:0.40:0.0:5.0|"
 #"cornerslow|c1:cruise:0.30:0.0:7.5 c2:cruise:0.30:0.0:27.0|"
 "stopped|d1:cruise:0.0:0.0:13.5 d2:cruise:0.0:0.15:33.5|"
 "weave|e1:weave:0.45:0.0:4.0 e2:weave:0.50:0.0:20.0|"
 "pair|p1:cruise:0.45:0.25:5.0 p2:cruise:0.45:-0.25:5.0|"
 "traffic2|t1:cruise:0.35:0.0:6.0 t2:cruise:0.45:0.1:18.0 t3:brake:0.40:-0.1:30.0|-p laps:=2"
)
[ -n "$ONLY" ] && SCEN=("${SCEN[@]:$ONLY:1}")
summ(){ f=$L/run_$1.log; echo "[$1] $(grep -o '랩타임 [0-9.]*' $f | head -1) | 걸림 $(grep -c '움직이지 않음' $f) 후진 $(grep -c '후진 복구 (' $f) 대기 $(grep -c '후진 대신 정지 대기' $f) 튐 $(grep -c 'SLAM 위치가 갑자기' $f) | TTC $(grep -o 'TTC 감속 [0-9]*' $f | grep -o '[0-9]*') 움직임감지 $(grep -o '움직이는 장애물 감지 [0-9]*' $f | grep -o '[0-9]*$') | $(grep -o '급회피 [0-9.]* s' $f) | $2"; }
RL=$R/real/q1_raceline_real.csv; GRID=$R/real/maps/q1_grid.npz
for REP in 1; do for SC in "${SCEN[@]}"; do IFS='|' read SN MOVERS EXTRA <<< "$SC"
 echo "== $SN"
 for K in $ORDER; do
  T=${SN}_${K}_$REP
  start_sim ifac_roboracer
  for M in $MOVERS; do IFS=: read NM MD SP OF S0 <<< "$M"
    sed "s#<model name=\"mover\">#<model name=\"$NM\">#; s#/mover<#/$NM<#" $R/mover.sdf > $L/$NM.sdf
    read X Y YW <<< "$(python3 $R/race_spawn.py $RL $S0 $OF)"
    timeout 60 ros2 run gazebo_ros spawn_entity.py -file $L/$NM.sdf -entity $NM -x $X -y $Y -z 0.02 -Y $YW > $L/spawn_$NM.log 2>&1
    python3 -u $R/race_mover.py $RL $L/mv_${NM}_$T.csv $NM $MD $SP $OF $GRID > $L/mv_${NM}_$T.log 2>&1 & pids+=($!)
  done
  run_lap $T python3 -u ${CMD[$K]} $EXTRA
  stop_all
  grep -aq "gzserver.*exit code 255" $L/sim_ifac_roboracer.log && echo "!! $T gzserver 죽음 → 무효"
  LAP=$(grep -o '랩타임 [0-9.]*' $L/run_$T.log | head -1 | grep -o '[0-9.]*$')
  TEND=$(python3 -c "import numpy as np,sys; g=np.loadtxt('$L/gt_$T.csv',delimiter=',',ndmin=2); v=np.hypot(*np.diff(g[:,1:3],axis=0).T); i=int(np.argmax(v>0.002)); print(g[i,0]+float('${LAP:-999}'))")
  G=""; for M in $MOVERS; do NM=${M%%:*}; G="$G $NM=$(python3 $R/mgmove.py $L/gt_$T.csv $L/mv_${NM}_$T.csv $TEND 2>&1 | tail -1 | grep -o '[0-9.]*$')"; done
  summ $T "간격cm:$G"
 done
done; done
echo ALLDONE
