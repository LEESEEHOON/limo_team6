#!/bin/bash
# 팀6 LIMO 실행 — 명령 세 개 (LIMO1(agilex, 도커) / LIMO2 PRO(wego, 도커 없음) 자동 구분)
# 리모에 SSH 로 들어가서 (LIMO1 은 컨테이너 밖) real 폴더에서:
#
#   ./team6.sh map     ① 터미널 1: bringup + SLAM → teleop 한 바퀴(기록되면 자동 종료) → 글로벌 패스 저장
#                         끝나도 이 터미널은 켜 둔다 (SLAM 이 여기서 돈다). 리모컨으로 돌 거면 ./team6.sh map teleop:=false
#   ./team6.sh drive   ② 터미널 2: 자율주행, 멈출 때까지 계속 돈다 (바퀴마다 랩타임). 속도: ./team6.sh drive v_max:=0.8
#   ./team6.sh stop    ③ 아무 터미널: 차 멈추기 (주행만 끔, SLAM 은 그대로 → 다시 drive 가능)
#
#   보조: ./team6.sh stop all (전부 끄기) / race (비상: 출발 자리에서 SLAM 새로 + 바로 주행)
#         check (상태 확인) / status (control_mode) / teleop (키보드 조종만)
#   PRO 는 map 뒤에 rviz:=true → RViz 도 같이 (리모 화면 또는 ssh -X 접속일 때)
#   주행 값: ./team6.sh drive v_max:=0.8 laps:=3 extra:="-p v_avoid:=0.6"   (laps 안 쓰면 계속)

HERE=$(cd "$(dirname "$0")" && pwd)
LAUNCH_REL=launch/team6.launch.py
DOMAIN='export ROS_DOMAIN_ID=6; export ROS_LOCALHOST_ONLY=0;'
PKILL_PAT='ros2 launch|slam_toolbox|build_raceline_real|raceline_pursuit_real|teleop_twist_keyboard|scan_fix.py|cmd_vel_to_ack.py|limo_base|ydlidar|ekf_node|component_container|robot_state_publisher|joint_state_publisher|static_transform_publisher'

if [ "$(whoami)" = "agilex" ]; then
  # ---------------- LIMO1: 도커 컨테이너 안에서 실행 ----------------
  ROBOT=LIMO1
  C=limo_humble_team6
  IMG=yspark98/limo1_humble:latest
  R=/home/agilex/Documents/team6/limo_team6/real
  OUTPUT=twist
  ENV="source /opt/ros/humble/setup.bash; source /home/agilex/Documents/limo_basic_ws/install/setup.bash; $DOMAIN"
  PKGS="libgeographic19 ros-humble-geographic-msgs ros-humble-slam-toolbox ros-humble-ackermann-msgs ros-humble-teleop-twist-keyboard"
  run()    { sudo docker exec -it "$C" bash -c "$ENV $1"; }      # 화면에 보이게
  q()      { sudo docker exec "$C" bash -c "$ENV $1"; }          # 조용히
  pgrep_() { sudo docker exec "$C" pgrep -f "$1" >/dev/null; }
  pkill_() { sudo docker exec "$C" pkill -INT -f "$1"; }
  pkillT_(){ sudo docker exec "$C" pkill -TERM -f "$1"; }
  prepare() {
    if ! sudo docker ps -a --format '{{.Names}}' | grep -qx "$C"; then
      echo "[*] 컨테이너 $C 가 없어서 만듦"
      for d in /dev/ttyTHS1 /dev/ttyUSB0; do [ -e "$d" ] || { echo "[X] $d 없음"; exit 1; }; done
      sudo docker run -dit --name "$C" --network host --privileged \
        --device=/dev/ttyTHS1:/dev/ttyTHS1 --device=/dev/ttyUSB0:/dev/ttyUSB0 \
        -v /dev/bus/usb:/dev/bus/usb -v /home/agilex/Documents:/home/agilex/Documents \
        "$IMG" bash >/dev/null || exit 1
    fi
    sudo docker start "$C" >/dev/null || exit 1
    # EKF용 두 개는 이미지에 빠져 있음 → 없으면 odom TF 가 안 나와서 SLAM 이 안 됨
    missing=$(q "for p in $PKGS; do dpkg -s \$p >/dev/null 2>&1 || echo \$p; done")
    if [ -n "$missing" ]; then
      echo "[*] 설치: $missing"
      q "apt update && apt install -y $missing" || { echo "[X] 설치 실패 (와이파이 확인)"; exit 1; }
    fi
  }
else
  # ---------------- LIMO2 PRO: 본체에서 바로 실행 ----------------
  ROBOT=PRO
  R=$HERE
  OUTPUT=ackermann
  ENV="command -v ros2 >/dev/null || source /opt/ros/humble/setup.bash; $DOMAIN"   # 로그인 셸 환경(wego 포함)을 그대로 씀
  run()    { bash -c "$ENV $1"; }
  q()      { bash -c "$ENV $1"; }
  pgrep_() { pgrep -f "$1" >/dev/null; }
  pkill_() { pkill -INT -f "$1"; }
  pkillT_(){ pkill -TERM -f "$1"; }
  prepare() {
    command -v ros2 >/dev/null || [ -f /opt/ros/humble/setup.bash ] || { echo "[X] ROS 2 가 없음"; exit 1; }
    q "ros2 pkg list" | grep -qx wego || echo "[!] wego 패키지가 안 보임 → 이 터미널에서 'ros2 launch wego teleop_launch.py' 가 되는지 먼저 확인"
  }
fi

[ -f "$R/$LAUNCH_REL" ] || { echo "[X] $R/$LAUNCH_REL 없음 → git clone / git pull 먼저"; exit 1; }

find_display() {   # RViz 를 띄울 화면 찾기 (PRO)
  if [ -z "$DISPLAY" ]; then   # 리모 화면 터미널이나 ssh -X 면 이미 있음
    for s in /tmp/.X11-unix/X*; do [ -e "$s" ] && { export DISPLAY=":${s##*/X}"; break; }; done
    for a in "/run/user/$(id -u)/gdm/Xauthority" "$HOME/.Xauthority"; do [ -f "$a" ] && { export XAUTHORITY="$a"; break; }; done
  fi
  if [ -n "$DISPLAY" ]; then echo "[*] RViz 화면: DISPLAY=$DISPLAY"; else echo "[!] 화면을 못 찾음 → RViz 는 안 뜨고 나머지는 그대로 진행"; fi
}


build_args() {   # $1 = mode, 나머지 = launch 인자 → ARGS
  mode=$1; shift
  if printf '%s\n' "$@" | grep -qx 'rviz:=true'; then
    if [ "$mode" = drive ]; then
      kept=(); for a in "$@"; do [ "$a" = 'rviz:=true' ] || kept+=("$a"); done; set -- "${kept[@]}"
    elif [ "$ROBOT" = LIMO1 ]; then
      echo "[!] LIMO1 은 컨테이너에 화면이 연결돼 있지 않아 RViz 를 못 띄움 → rviz 빼고 진행 (결과는 q1_raceline_real.png 로 확인)"
      kept=(); for a in "$@"; do [ "$a" = 'rviz:=true' ] || kept+=("$a"); done; set -- "${kept[@]}"
    else
      find_display
    fi
  fi
  # 주행은 laps 를 안 주면 계속 돈다 (laps:=0)
  if [ "$mode" != map ] && ! printf '%s\n' "$@" | grep -q '^laps:='; then set -- "$@" 'laps:=0'; fi
  b=true
  if [ "$mode" = drive ]; then b=false
  elif pgrep_ 'lib/limo_base/limo_base'; then
    echo "[*] bringup 이 이미 떠 있음 → 그대로 사용 (두 개 띄우면 시리얼 checksum 에러)"; b=false
  fi
  ARGS="mode:=$mode bringup:=$b output:=$OUTPUT"
  for a in "$@"; do ARGS="$ARGS $(printf '%q' "$a")"; done
}

run_launch() {   # 화면에 보이게 (Ctrl+C 로 끔)
  build_args "$@"
  echo "[*] $ROBOT: ros2 launch $LAUNCH_REL $ARGS"
  run "ros2 launch $R/$LAUNCH_REL $ARGS"
}

# ---------------- ① map: 매핑 → teleop(자동 종료) → 글로벌 패스 → 켜 둔 채 대기 ----------------
map_cleanup() {
  [ -n "$WATCH_PID" ] && kill "$WATCH_PID" 2>/dev/null
  [ -n "$SUDO_PID" ] && kill "$SUDO_PID" 2>/dev/null
  echo; echo "[*] 매핑(SLAM) 끄는 중... (주행 중이었다면 주행도 멈춤)"
  OURS='raceline_pursuit_real|teleop_twist_keyboard|team6.launch.py|scan_fix.py|cmd_vel_to_ack.py|slam_toolbox|build_raceline_real|rviz2'
  [ "$MAP_BRINGUP" = true ] && OURS="$OURS|teleop_launch.py|limo_base|ydlidar|ekf_node|component_container|robot_state_publisher|joint_state_publisher|static_transform_publisher"
  pkill_ 'raceline_pursuit_real|teleop_twist_keyboard'
  pkill_ 'team6.launch.py'
  sleep 4
  pgrep_ "$OURS" && { pkillT_ "$OURS"; sleep 2; }
  if [ "$MAP_BRINGUP" = true ]; then echo "[OK] 다 꺼짐"; else echo "[OK] 끝. bringup 은 원래 떠 있던 거라 그대로 둠 (전부 끄려면 ./team6.sh stop all)"; fi
}

do_map() {
  prepare
  if pgrep_ 'slam_toolbox'; then
    echo "[X] SLAM 이 이미 켜져 있음 (다른 터미널의 map/race?). 다시 매핑하려면 ./team6.sh stop all 후 다시"; exit 1
  fi
  use_teleop=true
  kept=(); for a in "$@"; do case "$a" in teleop:=false) use_teleop=false ;; *) kept+=("$a") ;; esac; done; set -- "${kept[@]}"
  CSV="$R/q1_raceline_real.csv"
  LOG=/tmp/team6_map.log
  [ "$ROBOT" = LIMO1 ] && { sudo -v || exit 1; ( while true; do sudo -n true; sleep 50; done ) 2>/dev/null & SUDO_PID=$!; }
  T0=$(date +%s)
  trap 'map_cleanup; exit 0' EXIT
  trap 'exit 0' INT TERM HUP

  # 1) 매핑을 뒤에서 켜기
  build_args map "$@"
  MAP_BRINGUP=$b
  echo "[1/4] 매핑 켜는 중 (bringup + 스캔 고정 + SLAM + 경로 기록). 로그: tail -f $LOG"
  if [ "$ROBOT" = LIMO1 ]; then
    sudo docker exec "$C" bash -c "$ENV ros2 launch $R/$LAUNCH_REL $ARGS" > "$LOG" 2>&1 &
  else
    bash -c "$ENV ros2 launch $R/$LAUNCH_REL $ARGS" > "$LOG" 2>&1 &
  fi
  MAP_PID=$!

  # 2) SLAM 이 스캔을 받기 시작할 때까지
  echo -n "[2/4] SLAM 준비 기다리는 중"
  ok=""
  for i in $(seq 90); do
    grep -q 'Registering sensor' "$LOG" 2>/dev/null && { ok=1; break; }
    grep -qE 'process has died.*(limo_base|ydlidar|slam)' "$LOG" 2>/dev/null && break
    echo -n "."; sleep 1
  done
  echo
  if [ -z "$ok" ]; then
    echo "[X] 90초 안에 SLAM 이 시작되지 않음. 로그 마지막 부분:"; tail -15 "$LOG"
    echo "    → './team6.sh check' 로 odom TF / /scan_fixed 확인"; exit 1
  fi
  sleep 3
  grep -q 'expected' "$LOG" && echo "[!] 'expected ...' 경고가 있음 → 스캔 개수 문제일 수 있음 (check 로 /scan_fixed 확인)"
  echo "[OK] SLAM 준비됨. 지금부터 기록돼요."

  # 3) 한 바퀴: teleop (기록되면 자동 종료) 또는 리모컨
  lap_done() { [ -f "$CSV" ] && [ "$(stat -c %Y "$CSV")" -ge "$T0" ]; }
  if [ "$use_teleop" = true ]; then
    ( while true; do
        if lap_done; then sleep 1; pkill_ 'teleop_twist_keyboard'; sleep 2; pkillT_ 'teleop_twist_keyboard'; exit 0; fi
        sleep 1
      done ) &
    WATCH_PID=$!
    while true; do
      echo
      echo "[3/4] teleop: x 를 몇 번 눌러 속도 0.2~0.3 → 천천히 한 바퀴 → 출발점 1m 안에서 멈춤"
      echo "      (PRO 는 control_mode 1 이어야 함. 한 바퀴가 기록되면 teleop 이 자동으로 꺼져요)"
      run "ros2 run teleop_twist_keyboard teleop_twist_keyboard"
      lap_done && break
      echo; echo "[!] 아직 한 바퀴가 기록되지 않았어요."
      read -r -p "    Enter = teleop 다시 켜기 / q = 전부 끄고 나가기 : " a
      [ "$a" = q ] && exit 0
    done
    kill "$WATCH_PID" 2>/dev/null; WATCH_PID=""
  else
    echo
    echo "[3/4] 리모컨으로 천천히 한 바퀴 → 출발점 1m 안에서 멈춤 (control_mode 3). 기록되면 다음으로 넘어가요."
    until lap_done; do sleep 1; done
  fi
  grep '완료' "$LOG" | tail -1
  echo "[4/4] 글로벌 패스 저장됨: $CSV  (그림: q1_raceline_real.png)"
  echo
  echo "=============================================================="
  echo " 매핑 끝. 이 터미널은 켜 두세요 (여기서 SLAM 이 돌아요)."
  echo " 다른 터미널에서:  ./team6.sh drive      (멈추기: Ctrl+C 또는 ./team6.sh stop)"
  echo " PRO 는 주행 전에 control_mode 1 (리모컨 스위치)"
  echo " 매핑을 끝내려면 이 터미널에서 Ctrl+C"
  echo "=============================================================="
  wait "$MAP_PID"
  echo "[!] 매핑(SLAM)이 스스로 꺼졌어요. 로그: tail -30 $LOG"
}

# ---------------- ③ stop: 차만 멈추기 ----------------
do_stop() {
  if pgrep_ 'raceline_pursuit_real|mode:=drive'; then
    pkill_ 'raceline_pursuit_real|mode:=drive'   # 주행 코드가 꺼지면서 정지 명령을 보냄 (drive 터미널도 같이 끝남)
    sleep 2
    pgrep_ 'raceline_pursuit_real|mode:=drive' && pkillT_ 'raceline_pursuit_real|mode:=drive'
  fi
  # 혹시 몰라 정지 명령을 직접 몇 번 더
  if [ "$OUTPUT" = twist ]; then
    q "timeout 5 ros2 topic pub --times 5 -r 10 /cmd_vel geometry_msgs/msg/Twist '{}'" >/dev/null 2>&1
  else
    q "timeout 5 ros2 topic pub --times 5 -r 10 /limo/ack_cmd ackermann_msgs/msg/AckermannDrive '{speed: 0.0, steering_angle: 0.0}'" >/dev/null 2>&1
  fi
  echo "[OK] 정지. SLAM 은 그대로라 ./team6.sh drive 로 다시 달릴 수 있어요 (전부 끄기: ./team6.sh stop all)"
}

cmd=$1; shift
case "$cmd" in
  map)
    do_map "$@" ;;
  drive)
    prepare
    [ -f "$R/q1_raceline_real.csv" ] || { echo "[X] q1_raceline_real.csv 없음 → 먼저 ./team6.sh map"; exit 1; }
    pgrep_ 'slam_toolbox' || { echo "[X] SLAM 이 꺼져 있음 → 터미널 1의 ./team6.sh map 이 켜져 있어야 해요 (비상시: 출발 자리에서 ./team6.sh race)"; exit 1; }
    pgrep_ 'raceline_pursuit_real' && { echo "[X] 이미 주행 중 → 먼저 ./team6.sh stop"; exit 1; }
    echo "[*] 차를 트랙에 두고 주변을 비우세요. PRO 는 control_mode 1, 리모컨 담당 대기."
    read -r -p "    Enter = 출발 / q = 취소 : " a
    [ "$a" = q ] && exit 0
    run_launch drive "$@" ;;
  stop)
    if [ "$1" = all ]; then
      pkill_ "$PKILL_PAT"
      sleep 3
      if pgrep_ "$PKILL_PAT"; then
        echo "[!] 아직 남은 게 있음 → 한 번 더 ./team6.sh stop all"
        [ "$ROBOT" = LIMO1 ] && echo "    그래도 남으면 sudo docker restart $C"
      else
        echo "[OK] 다 꺼짐"
      fi
    else
      do_stop
    fi ;;
  race)
    prepare
    pgrep_ 'slam_toolbox' && { echo "[X] SLAM 이 이미 켜져 있음 → 그냥 ./team6.sh drive 를 쓰거나, ./team6.sh stop all 후 race"; exit 1; }
    [ -f "$R/q1_raceline_real.csv" ] || { echo "[X] q1_raceline_real.csv 없음 → 먼저 ./team6.sh map"; exit 1; }
    echo "[!] 비상 재시작: 차를 매핑 때 출발한 자리·같은 방향에 두세요 (새 SLAM 은 켠 자리가 원점)"
    read -r -p "    Enter = 출발 / q = 취소 : " a
    [ "$a" = q ] && exit 0
    run_launch race "$@" ;;
  loc)
    prepare; run_launch loc "$@" ;;
  teleop)
    prepare
    echo "[*] x 를 몇 번 눌러 속도 0.2~0.3 으로. i 전진, u/o 전진하며 좌우, k 정지 (PRO 는 control_mode 1 이어야 함)"
    run "ros2 run teleop_twist_keyboard teleop_twist_keyboard" ;;
  status)
    prepare
    q "ros2 topic echo /limo_status --once" ;;
  check)
    prepare
    q "echo '--- 노드'; ros2 node list;
       echo '--- EKF'; ros2 node list | grep -i ekf || echo '  EKF 없음! (LIMO1: ./team6.sh map 이 패키지 설치함)';
       echo '--- odom TF'; timeout 5 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | grep -m1 Translation || echo '  odom→base_link 없음';
       echo '--- map TF'; timeout 5 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep -m1 Translation || echo '  map 없음 (SLAM 안 켜졌거나 스캔을 못 받음)';
       echo '--- 스캔'; timeout 4 ros2 topic hz /scan_fixed 2>&1 | grep -m1 'average rate' || echo '  /scan_fixed 없음';
       echo '--- 명령 토픽 (Subscription 1 인 쪽을 로봇이 들음)';
       echo -n '  /cmd_vel: '; ros2 topic info /cmd_vel 2>/dev/null | grep Subscription || echo 없음;
       echo -n '  /limo/ack_cmd: '; ros2 topic info /limo/ack_cmd 2>/dev/null | grep Subscription || echo 없음;
       echo '--- 모드'; timeout 3 ros2 topic echo /limo_status --once 2>/dev/null | grep -E 'control_mode|battery' || echo '  /limo_status 없음 (bringup 안 켜짐)';
       echo '--- 파일'; ls -l $R/q1_raceline_real.csv $R/maps 2>&1" ;;
  *)
    sed -n '2,15p' "$0"; exit 1 ;;
esac
