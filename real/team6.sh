#!/bin/bash
# 팀6 LIMO1(도커) 한 줄 실행 — 리모 본체(agilex@agilex, 컨테이너 밖)에서
#
#   ./team6.sh map        bringup + SLAM + 레이싱 라인 기록 (Q1 매핑). 다른 터미널에서 ./team6.sh teleop
#   ./team6.sh drive      map 을 켜 둔 채 새 터미널에서 주행 (Q1 주행)
#   ./team6.sh race       새로 켜서 바로 주행 (Q2). 매핑 때 출발 자리·방향에 두고 시작
#   ./team6.sh loc        race 와 같지만 저장한 지도로 위치추정
#   ./team6.sh teleop     키보드 조종 (한 명만)
#   ./team6.sh check      상태 확인 (노드, odom TF, 명령 토픽)
#   ./team6.sh stop       컨테이너 안 ROS 전부 끄기 (팀원이 쓰는 중인지 먼저 확인)
#
# 뒤에 launch 인자를 붙일 수 있음:  ./team6.sh race v_max:=0.8 laps:=3 extra:="-p v_avoid:=0.6"
# 끄기: 그 터미널에서 Ctrl+C 한 번

C=limo_humble_team6
IMG=yspark98/limo1_humble:latest
R=/home/agilex/Documents/team6/limo_team6/real
ENV='source /opt/ros/humble/setup.bash; source /home/agilex/Documents/limo_basic_ws/install/setup.bash; export ROS_DOMAIN_ID=6; export ROS_LOCALHOST_ONLY=0;'
PKGS="libgeographic19 ros-humble-geographic-msgs ros-humble-slam-toolbox ros-humble-ackermann-msgs ros-humble-teleop-twist-keyboard"

in_c() { sudo docker exec "$C" bash -c "$1"; }

ensure_container() {
  if ! sudo docker ps -a --format '{{.Names}}' | grep -qx "$C"; then
    echo "[*] 컨테이너 $C 가 없어서 만듦"
    for d in /dev/ttyTHS1 /dev/ttyUSB0; do
      [ -e "$d" ] || { echo "[X] $d 없음 (라이다/베이스 연결 확인)"; exit 1; }
    done
    sudo docker run -dit --name "$C" --network host --privileged \
      --device=/dev/ttyTHS1:/dev/ttyTHS1 --device=/dev/ttyUSB0:/dev/ttyUSB0 \
      -v /dev/bus/usb:/dev/bus/usb -v /home/agilex/Documents:/home/agilex/Documents \
      "$IMG" bash >/dev/null || exit 1
  fi
  sudo docker start "$C" >/dev/null || exit 1
  [ -f "$R/launch/team6.launch.py" ] || { echo "[X] $R/launch/team6.launch.py 없음 → git clone / git pull 먼저"; exit 1; }
}

ensure_packages() {
  # 없는 것만 골라서 설치 (EKF용 두 개는 이미지에 빠져 있음 → 없으면 odom TF 가 안 나와서 SLAM 이 안 됨)
  missing=$(in_c "for p in $PKGS; do dpkg -s \$p >/dev/null 2>&1 || echo \$p; done")
  if [ -n "$missing" ]; then
    echo "[*] 설치: $missing"
    in_c "apt update && apt install -y $missing" || { echo "[X] 설치 실패 (와이파이 확인)"; exit 1; }
  fi
}

bringup_flag() {
  if sudo docker exec "$C" pgrep -f 'lib/limo_base/limo_base' >/dev/null; then
    echo "[*] bringup 이 이미 떠 있음 → 그대로 사용 (두 개 띄우면 시리얼 checksum 에러)" >&2
    echo false
  else
    echo true
  fi
}

run_launch() {   # $1 = mode, 나머지 = launch 인자
  mode=$1; shift
  b=$( [ "$mode" = drive ] && echo false || bringup_flag )
  args="mode:=$mode bringup:=$b output:=twist"
  for a in "$@"; do args="$args $(printf '%q' "$a")"; done
  sudo docker exec -it "$C" bash -c "$ENV ros2 launch $R/launch/team6.launch.py $args"
}

cmd=$1; shift
case "$cmd" in
  map|race|loc)
    ensure_container; ensure_packages; run_launch "$cmd" "$@" ;;
  drive)
    ensure_container
    [ -f "$R/q1_raceline_real.csv" ] || { echo "[X] q1_raceline_real.csv 없음 → ./team6.sh map 으로 먼저 매핑"; exit 1; }
    run_launch drive "$@" ;;
  teleop)
    ensure_container
    sudo docker exec -it "$C" bash -c "$ENV ros2 run teleop_twist_keyboard teleop_twist_keyboard" ;;
  check)
    ensure_container
    in_c "$ENV echo '--- 노드'; ros2 node list; echo '--- EKF'; ros2 node list | grep ekf || echo '  EKF 없음!';
          echo '--- odom TF'; timeout 4 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | grep -m1 -E 'Translation|does not exist';
          echo '--- 명령 토픽'; ros2 topic info /cmd_vel 2>/dev/null | grep Subscription; ros2 topic info /limo/ack_cmd 2>/dev/null | grep Subscription;
          echo '--- 파일'; ls -l $R/q1_raceline_real.csv $R/maps 2>&1" ;;
  stop)
    sudo docker exec "$C" pkill -INT -f 'ros2 launch|slam_toolbox|build_raceline_real|raceline_pursuit_real|teleop_twist_keyboard|limo_base|ydlidar|ekf_node|component_container|robot_state_publisher|joint_state_publisher|static_transform_publisher'
    sleep 3
    in_c "ps aux | grep -E 'ros2|limo_base|slam|ekf|ydlidar|pursuit|build_raceline' | grep -v grep" && echo "[!] 아직 남은 게 있음 → 한 번 더 ./team6.sh stop, 그래도 남으면 sudo docker restart $C" || echo "[OK] 다 꺼짐" ;;
  *)
    sed -n '2,15p' "$0"; exit 1 ;;
esac
