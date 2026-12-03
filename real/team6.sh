#!/bin/bash
# 팀6 LIMO 한 줄 실행 — LIMO1(agilex, 도커) / LIMO2 PRO(wego, 도커 없음) 자동 구분
# 리모에 SSH 로 들어가서 (LIMO1 은 컨테이너 밖) real 폴더에서:
#
#   ./team6.sh q1         ★ Q1 한 번에: 매핑 → teleop 한 바퀴(기록되면 자동 종료) → Enter → 주행 → 다시/속도 변경
#   ./team6.sh q2         ★ Q2: race 와 같음 (매핑 때 출발 자리·방향에 두고 시작)
#                         뒤에 rviz:=true → RViz 도 같이 (PRO 만, 리모 화면 또는 ssh -X 접속일 때)
#   ./team6.sh map        bringup + SLAM + 레이싱 라인 기록 (Q1 매핑만). 다른 터미널에서 ./team6.sh teleop
#   ./team6.sh drive      map 을 켜 둔 채 새 터미널에서 주행 (Q1 주행)
#   ./team6.sh race       새로 켜서 바로 주행 (Q2). 매핑 때 출발 자리·방향에 두고 시작
#   ./team6.sh loc        race 와 같지만 저장한 지도로 위치추정
#   ./team6.sh teleop     키보드 조종 (한 명만)
#   ./team6.sh status     /limo_status (control_mode 1 = 코드 명령, 3 = 리모컨)
#   ./team6.sh check      상태 확인 (노드, EKF, odom TF, 명령 토픽, 스캔)
#   ./team6.sh stop       ROS 전부 끄기 (팀원이 쓰는 중인지 먼저 확인)
#
# 뒤에 launch 인자를 붙일 수 있음:  ./team6.sh race v_max:=0.8 laps:=3 extra:="-p v_avoid:=0.6"
# 끄기: 그 터미널에서 Ctrl+C 한 번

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

build_args() {   # $1 = mode, 나머지 = launch 인자 → ARGS 에 launch 인자 문자열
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

# ---------------- q1: 매핑 → teleop(자동 종료) → Enter → 주행 ----------------
q1_cleanup() {
  [ -n "$WATCH_PID" ] && kill "$WATCH_PID" 2>/dev/null
  [ -n "$SUDO_PID" ] && kill "$SUDO_PID" 2>/dev/null
  echo; echo "[*] 매핑/주행 끄는 중..."
  OURS='raceline_pursuit_real|teleop_twist_keyboard|team6.launch.py|scan_fix.py|cmd_vel_to_ack.py|slam_toolbox|build_raceline_real|rviz2'
  [ "$MAP_BRINGUP" = true ] && OURS="$OURS|teleop_launch.py|limo_base|ydlidar|ekf_node|component_container|robot_state_publisher|joint_state_publisher|static_transform_publisher"
  pkill_ 'raceline_pursuit_real|teleop_twist_keyboard'
  pkill_ 'team6.launch.py'
  sleep 4
  pgrep_ "$OURS" && { pkillT_ "$OURS"; sleep 2; }
  if [ "$MAP_BRINGUP" = true ]; then echo "[OK] 다 꺼짐"; else echo "[OK] 끝. bringup 은 원래 떠 있던 거라 그대로 둠 (전부 끄려면 ./team6.sh stop)"; fi
}

q1() {
  prepare
  CSV="$R/q1_raceline_real.csv"
  LOG=/tmp/team6_q1_map.log
  [ "$ROBOT" = LIMO1 ] && { sudo -v || exit 1; ( while true; do sudo -n true; sleep 50; done ) 2>/dev/null & SUDO_PID=$!; }
  T0=$(date +%s)
  trap 'q1_cleanup; exit 0' EXIT
  trap 'exit 0' INT TERM

  # 1) 매핑을 뒤에서 켜기 (로그는 $LOG)
  build_args map "$@"
  MAP_BRINGUP=$b
  echo "[1/4] 매핑 켜는 중 (bringup + 스캔 고정 + SLAM + 레이싱 라인 기록). 로그: tail -f $LOG"
  if [ "$ROBOT" = LIMO1 ]; then
    sudo docker exec "$C" bash -c "$ENV ros2 launch $R/$LAUNCH_REL $ARGS" > "$LOG" 2>&1 &
  else
    bash -c "$ENV ros2 launch $R/$LAUNCH_REL $ARGS" > "$LOG" 2>&1 &
  fi

  # 2) SLAM 이 스캔을 받기 시작할 때까지 기다리기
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

  # 3) teleop: 한 바퀴 끝나서 레이싱 라인이 저장되면 자동으로 꺼짐
  ( while true; do
      if [ -f "$CSV" ] && [ "$(stat -c %Y "$CSV")" -ge "$T0" ]; then
        sleep 1; pkill_ 'teleop_twist_keyboard'; sleep 2; pkillT_ 'teleop_twist_keyboard'; exit 0
      fi
      sleep 1
    done ) &
  WATCH_PID=$!
  while true; do
    echo
    echo "[3/4] teleop: x 를 몇 번 눌러 속도 0.2~0.3 → 천천히 한 바퀴 → 출발점 1m 안에서 멈춤"
    echo "      (PRO 는 control_mode 1 이어야 함. 한 바퀴가 기록되면 teleop 이 자동으로 꺼져요)"
    run "ros2 run teleop_twist_keyboard teleop_twist_keyboard"
    if [ -f "$CSV" ] && [ "$(stat -c %Y "$CSV")" -ge "$T0" ]; then break; fi
    echo; echo "[!] 아직 한 바퀴가 기록되지 않았어요."
    read -r -p "    Enter = teleop 다시 켜기 / q = 전부 끄고 나가기 : " a
    [ "$a" = q ] && exit 0
  done
  kill "$WATCH_PID" 2>/dev/null; WATCH_PID=""
  grep '완료' "$LOG" | tail -1
  echo "[OK] 레이싱 라인 저장됨: $CSV  (그림: q1_raceline_real.png)"

  # 4) Enter 를 눌러야 주행 시작. 끝나면 다시 달리거나 속도를 바꿀 수 있음
  drive_args=("$@")
  while true; do
    echo
    echo "[4/4] 차를 트랙에 두고 손을 떼고 주변을 비우세요. 모드가 1인지 확인 (PRO 는 리모컨 담당 대기)."
    read -r -p "      Enter = 주행 시작 / q = 끝내기 : " a
    [ "$a" = q ] && exit 0
    trap 'true' INT          # 주행 중 Ctrl+C 는 주행만 멈추고 메뉴로 (SLAM 은 유지)
    build_args drive "${drive_args[@]}"
    echo "[*] 주행: $ARGS   (멈추려면 Ctrl+C)"
    run "ros2 launch $R/$LAUNCH_REL $ARGS"
    trap 'exit 0' INT TERM
    echo
    read -r -p "주행 끝. Enter = 같은 설정으로 다시 / 새 속도 숫자(예: 0.8) / q = 끝내기 : " a
    case "$a" in
      q) exit 0 ;;
      "") ;;
      *[!0-9.]*) echo "[!] 숫자만 넣어요. 같은 설정으로 다시 갑니다." ;;
      *) kept=(); for x in "${drive_args[@]}"; do case "$x" in v_max:=*) ;; *) kept+=("$x") ;; esac; done
         drive_args=("${kept[@]}" "v_max:=$a"); echo "[*] v_max:=$a 로 바꿈" ;;
    esac
  done
}

cmd=$1; shift
case "$cmd" in
  q1)
    q1 "$@" ;;
  q2)
    prepare; run_launch race "$@" ;;
  map|race|loc)
    prepare; run_launch "$cmd" "$@" ;;
  drive)
    prepare
    [ -f "$R/q1_raceline_real.csv" ] || { echo "[X] q1_raceline_real.csv 없음 → ./team6.sh map 으로 먼저 매핑"; exit 1; }
    run_launch drive "$@" ;;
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
  stop)
    pkill_ "$PKILL_PAT"
    sleep 3
    if pgrep_ "$PKILL_PAT"; then
      echo "[!] 아직 남은 게 있음 → 한 번 더 ./team6.sh stop"
      [ "$ROBOT" = LIMO1 ] && echo "    그래도 남으면 sudo docker restart $C"
    else
      echo "[OK] 다 꺼짐"
    fi ;;
  *)
    sed -n '2,19p' "$0"; exit 1 ;;
esac
