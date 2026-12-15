#!/bin/bash
# 팀6 LIMO2 PRO 실행 (어느 폴더에서 쳐도 됨)
#
#   start    ★ 시험용 (12/09): 조교님 지도(real/given_map/*.pgm·yaml)로 매핑 없이
#              → 글로벌 패스 자동 생성 → bringup + 위치추정(localizer.py) → 차가 놓인 자리·방향을 지도에서 찾음
#              → 조향 보정(처음 리모만) → Enter → 자율주행 (주행 방향 = 처음 차가 보는 방향)
#              → Ctrl+C 로 멈추면 손으로 차를 고쳐 놓고 Enter 다시 / 숫자로 속도 / q 끝
#              리모 화면 RViz 기본 켜짐 (start·mapstart·map·race 모두, 끄기: rviz:=false)
#              위치추정은 계속 켜져 있어 손으로 조금 옮겨도 따라감. Enter 때 한 번 더 확인하고 안 맞으면 자동으로 다시 찾음
#   mapstart 예전 방식: bringup + SLAM → teleop 한 바퀴 → 글로벌 패스 → Enter → 주행 (연습 지도 maps/practice_map.* 도 저장
#              → 조교님 지도가 없을 때 start 가 이걸 씀). 저장된 경로가 있으면 묻는다: Enter = 새로 매핑 / o = 저장된 맵으로
#   build    [대회 규칙] 도커 이미지(team6_limo) 만들기 (리모에서 처음 한 번, 와이파이 필요) → 이후 start 는 자동으로 도커 안에서
#            (bringup 만 본체). 이미지가 없으면 예전처럼 본체에서. 도커 안 쓰려면 T6_NODOCKER=1 start
#   clean    [대회 규칙] 경기 끝나고 5분 안에: 노드 끄고 도커 이미지·컨테이너와 ~/Documents/team6 삭제 (y 확인)
#   stop     다른 터미널에서 차만 멈추기 (start 화면은 메뉴로 돌아감)
#   stopall  전부 끄기
#
#   따로 쓸 때: map (매핑만, 켜 둠) → 다른 터미널 drive (주행만) / race (비상: 출발 자리에서 SLAM 새로 + 주행)
#   조향 보정: 리모마다 calib 결과를 ~/Documents/team6/steer_calib_<리모번호>.txt 에 저장, start/drive/race 가 자동 적용 (처음이면 start 가 잴지 물음)
#   확인: t6check (상태) / t6status (control_mode 1 = 코드, 3 = 리모컨) / track (주행 중 경로 이탈 cm, 다른 터미널) / calib (조향 보정값 측정, 다른 터미널에서)
#   값: start v_max:=0.8   (주행 명령은 /cmd_vel 과 /limo/ack_cmd 둘 다로 보냄 → 어느 리모든 그대로)
#   (alias 없이: ./team6.sh start / stop / stop all / map / drive / race / check / status / teleop)

HERE=$(cd "$(dirname "$0")" && pwd)
LAUNCH_REL=launch/team6.launch.py
DOMAIN='export ROS_DOMAIN_ID=6; export ROS_LOCALHOST_ONLY=0;'
PKILL_PAT='ros2 launch|slam_toolbox|localizer.py|build_raceline_real|raceline_pursuit_real|teleop_twist_keyboard|scan_fix.py|cmd_vel_to_ack.py|limo_base|ydlidar|ekf_node|component_container|robot_state_publisher|joint_state_publisher|static_transform_publisher'

IMG6=team6_limo:latest      # [12/12 대회 규칙] 우리 도커 이미지 (docker/Dockerfile)
C6=team6_run                # start 때 띄우는 컨테이너
if docker info >/dev/null 2>&1; then DK=docker; else DK="sudo docker"; fi

# ---------------- LIMO2 PRO: 본체에서 바로 실행 ----------------
  ROBOT=PRO
  R=$HERE
  OUTPUT=both     # /cmd_vel 과 /limo/ack_cmd 둘 다 (12/04 PRO 는 /cmd_vel 만 들었음)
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
  # ---- [12/12 대회 규칙] 도커: 이미지가 있으면 start/drive/calib/track 은 도커 안, bringup(wego)만 본체 ----
  #   리모의 ~/Documents/team6 를 같은 경로로 연결 → 최신 코드·조교님 지도·조향 보정값을 그대로 씀.
  #   같은 사용자 번호(--user)로 돌려서 본체에서 pgrep/pkill 이 되고, 만든 파일도 내 것 (clean 으로 지울 수 있음).
  #   --network host --ipc host: 본체 bringup 과 ROS 통신 (ipc 를 안 나누면 같은 컴퓨터끼리 공유메모리 통신이 끊김)
  if [ -z "$T6_NODOCKER" ] && case "$1" in start|drive|calib|track) true ;; *) false ;; esac \
     && $DK image inspect "$IMG6" >/dev/null 2>&1; then
    DOCKER=1
    T6DIR="$(dirname "$(dirname "$R")")"
    HOSTENV="$ENV"
    ENV="source /opt/ros/humble/setup.bash; $DOMAIN"
    dk_up() {
      [ "$($DK inspect -f '{{.State.Running}}' "$C6" 2>/dev/null)" = true ] && return 0
      $DK rm -f "$C6" >/dev/null 2>&1
      $DK run -d --name "$C6" --network host --ipc host --user "$(id -u):$(id -g)" -e HOME=/tmp \
        -v "$T6DIR:$T6DIR" -w "$R" "$IMG6" sleep infinity >/dev/null \
        || { echo "[X] 도커 컨테이너를 못 띄움 → T6_NODOCKER=1 start 로 본체에서"; exit 1; }
    }
    run()    { dk_up; if [ -t 0 ]; then $DK exec -it "$C6" bash -c "cd $R; $ENV $1"; else $DK exec -i "$C6" bash -c "cd $R; $ENV $1"; fi; }   # 터미널이면 -t (Ctrl+C 가 안으로 감)
    q()      { dk_up; $DK exec "$C6" bash -c "$ENV $1"; }
    prepare() {
      command -v ros2 >/dev/null || [ -f /opt/ros/humble/setup.bash ] || { echo "[X] 본체에 ROS 2 가 없음 (bringup 용)"; exit 1; }
      bash -c "$HOSTENV ros2 pkg list" | grep -qx wego || echo "[!] 본체에 wego 패키지가 안 보임 → bringup 확인"
      echo "[도커] 우리 프로그램은 도커($IMG6) 안에서, bringup 만 본체에서 (도커 안 쓰려면 T6_NODOCKER=1)"
      if [ "$DK" != docker ]; then
        # [12/12] 이 리모는 도커에 sudo 가 필요 → 비밀번호를 지금 한 번 묻고, 끝날 때까지 안 풀리게 유지
        #   (예전: 뒤에서 켜는 위치추정이 비밀번호를 물을 화면이 없어 'sudo: a password is required' 로 안 켜짐)
        echo "[도커] 도커에 관리자 권한이 필요해요 → 리모 비밀번호 한 번만 입력"
        sudo -v || { echo "[X] 비밀번호 실패 → T6_NODOCKER=1 start 로 도커 없이"; exit 1; }
        ( while true; do sudo -n true 2>/dev/null; sleep 50; done ) & SUDO_PID=$!
        trap 'kill $SUDO_PID 2>/dev/null' EXIT       # drive/calib 등 (start 는 자기 정리에서 끔)
      fi
      dk_up
    }
    host_bringup() {   # bringup 은 본체에서 (드라이버·라이다가 본체에 설치돼 있음)
      if pgrep -f 'lib/limo_base/limo_base' >/dev/null; then
        echo "[*] bringup 이 이미 떠 있음 → 그대로 사용"; return 0
      fi
      (cd "$R" && setsid bash -c "$HOSTENV ros2 launch wego teleop_launch.py" > /tmp/team6_bringup.log 2>&1 &)
      MAP_BRINGUP=true
      echo "[*] 본체 bringup 켬 (로그: /tmp/team6_bringup.log), 8초 기다림"; sleep 8
    }
  fi

[ -f "$R/$LAUNCH_REL" ] || { echo "[X] $R/$LAUNCH_REL 없음 → git clone / git pull 먼저"; exit 1; }

# ---------------- 리모별 조향 보정값 (calib 결과를 저장해 두고 자동 적용) ----------------
# 리모마다 조향이 덜 꺾이는 정도가 달라서(12/07 팀 PRO 0.41, 다른 팀 PRO 0.725) 리모 고유 번호(/etc/machine-id)로 구분해 저장.
# 파일은 저장소 밖(~/Documents/team6)이라 git pull 에 안 지워짐.
RID=$(cut -c1-12 /etc/machine-id 2>/dev/null || hostname)
CALF="$(dirname "$(dirname "$R")")/steer_calib_$RID.txt"
calib_extra() {   # 저장값이 있으면 "-p steer_scale:=.. -p steer_trim:=.." (없으면 빈 문자열 → 코드 기본값 0.41)
  [ -f "$CALF" ] || return 0
  awk '$1=="steer_scale"{s=$2} $1=="steer_trim"{t=$2} END{if(s!="") printf "-p steer_scale:=%s -p steer_trim:=%s", s, t}' "$CALF"
}
ensure_calib() {  # start: 저장값이 없으면 지금 잴지 묻는다 (매핑이 끝난 뒤 = SLAM 이 켜져 있을 때가 정확)
  if [ -f "$CALF" ]; then
    echo "[*] 조향 보정: 이 리모 저장값 사용 ($(calib_extra), $(awk '$1=="measured"{print $2, $3}' "$CALF") 측정)"
    return 0
  fi
  echo
  echo "[보정] 이 리모($RID)의 조향 보정값이 아직 없어요. 한 번 재 두면 다음부터 start 가 자동으로 씁니다."
  echo "       차가 왼쪽·오른쪽으로 4초씩 돕니다 (0.25 m/s). 차 앞 1.5 m·옆 1 m 를 비우고, 한 명은 리모컨(비상정지) 대기."
  read -r -p "       Enter = 측정 / s = 건너뛰기(기본값 0.41 로 주행) : " a
  [ "$a" = s ] && { echo "[*] 측정 건너뜀 → 코드 기본값(0.41 / 0.0237) 사용"; return 0; }
  run "python3 $R/calib_steer.py --output $OUTPUT --save $CALF"
  [ -f "$CALF" ] && echo "[OK] 저장됨: $CALF" || echo "[!] 저장 안 됨 → 기본값으로 주행 (나중에 다른 터미널에서 ./team6.sh calib 로 다시)"
  echo "[*] 차를 경로(트랙 가운데) 위에 다시 두세요."
}
# 어느 폴더에서 쳐도 되게: 홈 폴더에 'wego' 폴더가 있으면 ros2 launch wego ... 가 그걸 파일로 착각해서 bringup 이 안 켜짐 (12/04 PRO)
cd "$HERE" 2>/dev/null

find_display() {   # RViz 를 띄울 화면 찾기 (PRO)
  if [ -z "$DISPLAY" ]; then   # 리모 화면 터미널이나 ssh -X 면 이미 있음
    for s in /tmp/.X11-unix/X*; do [ -e "$s" ] && { export DISPLAY=":${s##*/X}"; break; }; done
    for a in "/run/user/$(id -u)/gdm/Xauthority" "$HOME/.Xauthority"; do [ -f "$a" ] && { export XAUTHORITY="$a"; break; }; done
  fi
  if [ -n "$DISPLAY" ]; then echo "[*] RViz 화면: DISPLAY=$DISPLAY"; else echo "[!] 화면을 못 찾음 → RViz 는 안 뜨고 나머지는 그대로 진행"; fi
}


build_args() {   # $1 = mode, 나머지 = launch 인자 → ARGS
  mode=$1; shift
  # [12/12] 리모 화면 RViz 기본 켜짐 (start·mapstart·map·race 모두). 끄려면 rviz:=false. drive 는 RViz 를 안 띄움
  printf '%s\n' "$@" | grep -q '^rviz:=' || set -- "$@" rviz:=true
  if printf '%s\n' "$@" | grep -qx 'rviz:=true'; then
    if [ "$mode" = drive ]; then
      kept=(); for a in "$@"; do [ "$a" = 'rviz:=true' ] || kept+=("$a"); done; set -- "${kept[@]}"
    else
      find_display
    fi
  fi
  # 주행은 laps 를 안 주면 계속 돈다 (laps:=0)
  if [ "$mode" != map ] && ! printf '%s\n' "$@" | grep -q '^laps:='; then set -- "$@" 'laps:=0'; fi
  b=true
  if [ "$mode" = drive ] || [ -n "$DOCKER" ]; then b=false
  elif pgrep_ 'lib/limo_base/limo_base'; then
    echo "[*] bringup 이 이미 떠 있음 → 그대로 사용 (두 개 띄우면 시리얼 checksum 에러)"; b=false
  fi
  # 주행(drive/race/loc): 이 리모의 저장된 조향 보정값을 extra 에 자동으로 (사용자가 extra 로 steer_scale 을 주면 그걸 우선)
  if [ "$mode" != map ]; then
    ce=$(calib_extra)
    if [ -n "$ce" ] && ! printf '%s\n' "$@" | grep -q 'steer_scale'; then
      kept=(); found=""
      for a in "$@"; do case "$a" in extra:=*) kept+=("$a $ce"); found=1 ;; *) kept+=("$a") ;; esac; done
      [ -z "$found" ] && kept+=("extra:=$ce")
      set -- "${kept[@]}"
    fi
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
  echo; echo "[*] 끄는 중 (SLAM·위치추정, 주행 중이었다면 주행도 멈춤)..."
  OURS='raceline_pursuit_real|teleop_twist_keyboard|team6.launch.py|scan_fix.py|cmd_vel_to_ack.py|slam_toolbox|localizer.py|build_raceline_real|rviz2'
  [ "$MAP_BRINGUP" = true ] && OURS="$OURS|teleop_launch.py|limo_base|ydlidar|ekf_node|component_container|robot_state_publisher|joint_state_publisher|static_transform_publisher"
  pkill_ 'raceline_pursuit_real|teleop_twist_keyboard'
  pkill_ 'team6.launch.py'
  sleep 4
  pgrep_ "$OURS" && { pkillT_ "$OURS"; sleep 2; }
  [ -n "$DOCKER" ] && $DK rm -f "$C6" >/dev/null 2>&1
  if [ "$MAP_BRINGUP" = true ]; then echo "[OK] 다 꺼짐"; else echo "[OK] 끝. bringup 은 원래 떠 있던 거라 그대로 둠 (전부 끄려면 ./team6.sh stop all)"; fi
}

do_map() {
  prepare
  if pgrep_ 'slam_toolbox|localizer.py'; then
    echo "[X] SLAM/위치추정이 이미 켜져 있음 (다른 터미널의 map/race?). 다시 매핑하려면 ./team6.sh stop all 후 다시"; exit 1
  fi
  use_teleop=true; use_loc=false; reuse=""
  kept=(); for a in "$@"; do case "$a" in teleop:=false) use_teleop=false ;; loc:=true) use_loc=true ;; loc:=false) ;;
    map:=old) reuse=true ;; map:=new) reuse=false ;; *) kept+=("$a") ;; esac; done; set -- "${kept[@]}"
  DRIVE_ARGS=("$@")
  CSV="$R/q1_raceline_real.csv"

  # ---- start: 저장된 맵(글로벌 패스 + 벽 지도)이 있으면 새로 매핑할지, 그걸로 바로 달릴지 ----
  # 저장된 맵으로 달릴 때도 SLAM 은 새로 켠다(위치추정 loc 은 12/06 시험에서 오차 18 cm~1 m 로 더 나빴음).
  # 새 SLAM 은 켠 자리가 원점이라, 차를 처음 매핑을 시작한 자리·방향에 두면 저장된 경로 좌표와 맞는다 (race 와 같은 원리).
  if [ "$AUTO_DRIVE" = true ] && [ "$reuse" != false ]; then
    if [ -f "$CSV" ] && [ -f "$R/maps/q1_grid.npz" ]; then
      if [ -z "$reuse" ]; then
        echo "[맵] 저장된 맵이 있어요: $(date -d @"$(stat -c %Y "$CSV")" '+%m/%d %H:%M') 에 만든 경로 ($CSV)"
        read -r -p "     Enter = 새로 매핑 (한 바퀴 teleop) / o = 저장된 맵으로 바로 주행 : " a
        [ "$a" = o ] && reuse=true || reuse=false
      fi
    elif [ "$reuse" = true ]; then
      echo "[X] 저장된 맵이 없음 ($CSV 또는 maps/q1_grid.npz) → map:=old 빼고 start 로 새로 매핑"; exit 1
    fi
  fi
  if [ "$reuse" = true ]; then
    echo
    echo "[!] 저장된 맵으로 주행: 차를 '처음 매핑을 시작한 자리'에 '같은 방향'으로 두세요."
    echo "    (SLAM 은 켠 자리를 원점으로 잡아서, 자리가 다르면 경로가 통째로 어긋나요. 매핑이 끝나 멈춘 자리 말고 출발점)"
    read -r -p "    놓았으면 Enter / q = 취소 : " a
    [ "$a" = q ] && exit 0
  fi
  LOG=/tmp/team6_map.log
  T0=$(date +%s)
  trap 'map_cleanup; exit 0' EXIT
  trap 'exit 0' INT TERM HUP

  # 1) 매핑을 뒤에서 켜기 (저장된 맵으로 달릴 땐 경로 기록 없이 SLAM 만)
  if [ "$reuse" = true ]; then
    build_args slam "$@"
    echo "[1/2] SLAM 켜는 중 (bringup + 스캔 고정 + SLAM, 경로는 저장된 것 사용). 로그: tail -f $LOG"
  else
    build_args map "$@"
    echo "[1/4] 매핑 켜는 중 (bringup + 스캔 고정 + SLAM + 경로 기록). 로그: tail -f $LOG"
  fi
  MAP_BRINGUP=$b
  echo "      노트북에서 지도·경로 보기 (노트북 터미널): bash ~/Documents/team6/limo_team6/real/laptop_rviz.sh"
  # 별도 세션(setsid): 주행 중 Ctrl+C 가 매핑 쪽 ROS 노드(SLAM 등)까지 가서 같이 꺼지던 문제 (12/07 PRO).
  # ros2 launch 자체는 Ctrl+C 를 무시하지만 그 안의 노드들은 Ctrl+C 를 직접 받아 종료한다 (진짜 rclpy 노드로 재현 확인)
  setsid bash -c "$ENV ros2 launch $R/$LAUNCH_REL $ARGS" > "$LOG" 2>&1 &
  MAP_PID=$!

  # 2) SLAM 이 스캔을 받기 시작할 때까지
  [ "$reuse" = true ] && STEP="[1/2]" || STEP="[2/4]"
  echo -n "$STEP SLAM 준비 기다리는 중"
  ok=""
  odom_ok=""
  for i in $(seq 90); do
    grep -q 'Registering sensor' "$LOG" 2>/dev/null && { ok=1; break; }
    grep -qE 'process has died.*(limo_base|ydlidar|slam)' "$LOG" 2>/dev/null && break
    if [ -z "$odom_ok" ] && [ "$i" -ge 20 ] && [ $((i % 10)) -eq 0 ]; then
      # 바닥 보드 데이터가 오는지 (12/04: 포트는 열리는데 보드가 데이터를 안 보내서 SLAM 이 영원히 대기)
      if q "timeout 4 ros2 topic echo /odom --once" 2>/dev/null | grep -q 'pose'; then
        odom_ok=1
      elif [ "$i" -ge 30 ]; then
        echo; echo "[X] 바닥 보드 데이터(/odom)가 안 들어와요. 바퀴 정보가 없어서 SLAM 이 지도를 못 만들어요."
        echo "    1) 리모 전원 완전히 껐다 켜기  2) 배터리 교체  3) 그래도 안 되면 조교님께 리모 교체 요청"
        echo "    (조교님께: 'limo_base 는 /dev/ttylimo 를 여는데 /odom, /limo_status 가 안 나와요')"
        exit 1
      fi
    fi
    echo -n "."; sleep 1
  done
  echo
  if [ -z "$ok" ]; then
    echo "[X] 90초 안에 SLAM 이 시작되지 않음. 로그 마지막 부분:"; tail -15 "$LOG"
    echo "    → './team6.sh check' 로 odom TF / /scan_fixed 확인"; exit 1
  fi
  sleep 3
  grep -q 'expected' "$LOG" && echo "[!] 'expected ...' 경고가 있음 → 스캔 개수 문제일 수 있음 (check 로 /scan_fixed 확인)"
  if [ "$reuse" = true ]; then echo "[OK] SLAM 준비됨."; else echo "[OK] SLAM 준비됨. 지금부터 기록돼요."; fi

  # 3) 한 바퀴: teleop (기록되면 자동 종료) 또는 리모컨 — 저장된 맵으로 달릴 땐 건너뜀
  if [ "$reuse" = true ]; then
    echo "[2/2] 저장된 경로로 주행 준비됨: $CSV"
    echo "      노트북 RViz: 주행을 시작하면 저장된 경로(파란 선)가 뜸 → 라이다 점이 트랙 벽과 맞게 경로가 놓였는지 확인"
  else
  lap_done() { [ -f "$CSV" ] && [ "$(stat -c %Y "$CSV")" -ge "$T0" ]; }
  if [ "$use_teleop" = true ]; then
    ( while true; do
        if lap_done; then sleep 1; pkill_ 'teleop_twist_keyboard'; sleep 2; pkillT_ 'teleop_twist_keyboard'; exit 0; fi
        sleep 1
      done ) &
    WATCH_PID=$!
    TTY_SAVED=$(stty -g 2>/dev/null)      # teleop 이 강제로 꺼지면 터미널 설정이 안 돌아와 Enter 가 안 먹음 (12/04) → 저장해 두고 복원
    while true; do
      echo
      echo "[3/4] teleop: x 를 몇 번 눌러 속도 0.2~0.3 → 천천히 한 바퀴 → 출발점 1m 안에서 멈춤"
      echo "      (PRO 는 control_mode 1 이어야 함. 한 바퀴가 기록되면 teleop 이 자동으로 꺼져요)"
      run "ros2 run teleop_twist_keyboard teleop_twist_keyboard"
      stty "$TTY_SAVED" 2>/dev/null || stty sane 2>/dev/null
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
  fi
  if [ "$AUTO_DRIVE" != true ]; then
    echo
    echo "=============================================================="
    echo " 매핑 끝. 이 터미널은 켜 두세요 (여기서 SLAM 이 돌아요)."
    echo " 다른 터미널에서:  drive      (멈추기: Ctrl+C 또는 stop)"
    echo " 매핑을 끝내려면 이 터미널에서 Ctrl+C"
    echo "=============================================================="
    wait "$MAP_PID"
    echo "[!] 매핑(SLAM)이 스스로 꺼졌어요. 로그: tail -30 $LOG"
    return
  fi

  # ---- start: 이 리모 조향 보정값 (없으면 지금 잴지 묻기) ----
  ensure_calib

  # ---- start loc:=true: 매핑 SLAM 을 끄고 저장한 지도로 위치추정만 (지도 고정) ----
  if [ "$use_loc" = true ]; then switch_to_loc || exit 1; fi

  # ---- start: 이어서 주행 (Enter 한 번). 끝나면 다시 / 속도 바꾸기 / q ----
  while true; do
    echo
    echo "[주행] 차를 트랙에 두고 손을 떼고 주변을 비우세요. PRO 는 control_mode 1, 리모컨 담당 대기."
    read -r -p "       Enter = 출발 / q = 끝내기 : " a
    [ "$a" = q ] && exit 0
    # 감싼 프로세스(MAP_PID)가 아니라 실제 SLAM 이 살아 있는지로 판단 (12/07 PRO: SLAM 은 살아 있는데 '꺼져 있어요'로 다 꺼버림)
    pgrep_ 'slam_toolbox' || { echo "[X] 매핑(SLAM)이 꺼져 있어요. 로그: tail -30 $LOG  (차를 출발 자리·방향에 두고 race 로 다시 달릴 수 있음)"; exit 1; }
    trap 'true' INT          # 주행 중 Ctrl+C 는 주행만 멈추고 여기로 (SLAM 은 유지)
    build_args drive "${DRIVE_ARGS[@]}"
    echo "[*] 주행 시작 (멈추기: Ctrl+C, 또는 다른 터미널에서 stop)"
    run "ros2 launch $R/$LAUNCH_REL $ARGS"
    trap 'exit 0' INT TERM HUP
    echo
    read -r -p "주행 멈춤. Enter = 다시 / 새 속도 숫자(예: 0.8) / q = 끝내기 : " a
    case "$a" in
      q) exit 0 ;;
      "") ;;
      *[!0-9.]*) echo "[!] 숫자만 넣어요. 같은 설정으로 다시 갑니다." ;;
      *) kept=(); for x in "${DRIVE_ARGS[@]}"; do case "$x" in v_max:=*) ;; *) kept+=("$x") ;; esac; done
         DRIVE_ARGS=("${kept[@]}" "v_max:=$a"); echo "[*] v_max:=$a 로 바꿈" ;;
    esac
  done
}

# ---------------- start loc:=true: 매핑이 끝나면 위치추정 모드로 (지도 고정) ----------------
# 매핑 SLAM 을 주행 중에도 켜 두면 사람·다른 리모가 지도에 섞이고 위치가 튈 수 있다.
# → 지금 위치(map 기준)를 시작 자세로 넣고, 저장한 포즈그래프(maps/q1_map)로 slam_toolbox 위치추정 노드를 띄운다.
switch_to_loc() {
  local base="$R/maps/q1_map" pose ok=""
  [ -f "$base.posegraph" ] || { echo "[!] 지도 파일($base.posegraph)이 없어 위치추정 전환 안 함 → 매핑 SLAM 그대로 주행"; return 0; }
  pose=$(q "timeout 6 ros2 run tf2_ros tf2_echo map base_link 2>/dev/null" | awk '
    /Translation/ { gsub(/[\[\],]/, " "); tx = $3; ty = $4 }
    /RPY \(radian\)/ { gsub(/[\[\],]/, " "); if (tx != "") { print tx "," ty "," $8; exit } }')
  [ -n "$pose" ] || { echo "[X] 지금 위치(map→base_link)를 못 읽음 → 위치추정 전환 실패. stopall 후 race 로 다시"; return 1; }
  echo "[*] 위치추정 모드로 전환: 매핑 SLAM 끄고 지도 고정 (시작 자세 $pose)"
  pkill_ 'async_slam_toolbox_node'; sleep 2
  local cmd="ros2 run slam_toolbox localization_slam_toolbox_node --ros-args --params-file $R/mapper_params_localization.yaml -p scan_topic:=/scan_fixed -p map_file_name:=$base -p map_start_pose:=[$pose] -p use_sim_time:=false"
  bash -c "$ENV $cmd" > /tmp/team6_loc.log 2>&1 &
  echo -n "[*] 위치추정 준비 기다리는 중"
  for i in $(seq 15); do
    sleep 2; echo -n "."
    if q "timeout 3 ros2 run tf2_ros tf2_echo map odom 2>/dev/null" | grep -q Translation; then ok=1; break; fi
  done
  echo
  [ -n "$ok" ] || { echo "[X] 30초 안에 위치추정(map→odom)이 안 나옴. 로그: tail -30 /tmp/team6_loc.log → stopall 후 start(loc 없이) 또는 race"; return 1; }
  echo "[OK] 위치추정 모드. RViz 에서 라이다가 지도 벽과 겹치는지 보고 출발하세요."
}

# ---------------- start (12/09 시험): 조교님 지도 → 위치추정 → 조향 보정 → Enter → 주행 ----------------
loc_said() { grep -c "$1" "$LOG" 2>/dev/null; }
loc_last() { grep "$1" "$LOG" | tail -1 | sed 's/.*\[loc\]/  [위치]/'; }
# 출발 전 위치 확인 ($1 = check | ready)
#   ready (첫 Enter): start 를 출발선이 아닌 곳에서 쳤어도 되게, 출발 자리에서 무조건 지도 전체로 다시 찾고 주행 방향을 정함
#   check (그 뒤):   지금 위치가 라이다와 맞으면 그대로, 안 맞으면(손으로 많이 옮김) 지도 전체에서 다시 찾음
loc_check() {
  local c0 n0 line
  c0=$(loc_said '\[loc\] 위치 확인: 그대로'); n0=$(loc_said '\[loc\] 위치 찾음 #\|위치를 확실히 못 찾음')
  q "ros2 topic pub --once /team6/${1:-check} std_msgs/msg/Empty '{}'" >/dev/null 2>&1
  for _ in $(seq 40); do
    [ "$(loc_said '\[loc\] 위치 확인: 그대로')" -gt "$c0" ] && { loc_last '\[loc\] 위치 확인: 그대로'; return 0; }
    if [ "$(loc_said '\[loc\] 위치 찾음 #\|위치를 확실히 못 찾음')" -gt "$n0" ]; then
      line=$(loc_last '\[loc\] 위치 찾음 #\|위치를 확실히 못 찾음'); echo "$line"
      echo "$line" | grep -q '애매\|못 찾음' && return 1
      return 0
    fi
    sleep 0.5
  done
  echo "  [!] 위치추정이 20초 동안 답이 없음 (로그: tail -30 $LOG)"; return 1
}

pursuit_cmd() {   # DRIVE_ARGS(v_max:= laps:= extra:=) → 주행 코드 직접 실행 명령 (출발 대기 wait_go)
  local v=1.2 l=0 ex="" a     # [12/12] 기본 최고 1.2 m/s (가짜 차 실차 지도 3/3 안 닿음). 더 빠르게: start v_max:=1.5
  for a in "${DRIVE_ARGS[@]}"; do
    case "$a" in v_max:=*) v=${a#v_max:=} ;; laps:=*) l=${a#laps:=} ;; extra:=*) ex=${a#extra:=} ;; esac
  done
  case "$v" in *.*) ;; *) v="$v.0" ;; esac
  printf '%s' "$ex" | grep -q steer_scale || ex="$ex $(calib_extra)"
  echo "cd $R && python3 -u $R/raceline_pursuit_real.py --ros-args -p output:=$OUTPUT -p v_max:=$v -p laps:=$l -p wait_go:=true $ex"
}

do_given() {
  prepare
  # [12/12] 대회 때 리모 화면에서 지도·경로를 보고 2D Pose Estimate 도 쓸 수 있게 RViz 기본 켜짐 (끄기: start rviz:=false)
  printf '%s\n' "$@" | grep -q '^rviz:=' || set -- "$@" rviz:=true
  if pgrep_ 'slam_toolbox|localizer.py'; then
    echo "[X] SLAM/위치추정이 이미 켜져 있음 (다른 터미널의 start/map?) → ./team6.sh stop all 후 다시"; exit 1
  fi
  DRIVE_ARGS=("$@")
  CSV="$R/q1_raceline_real.csv"
  LOG=/tmp/team6_given.log
  [ -n "$DOCKER" ] && LOG="$T6DIR/team6_given.log"    # 컨테이너 안에서 쓰고 본체에서 읽음 (같은 폴더가 연결돼 있음)
  # 1) 지도: real/given_map/ 의 yaml (조교님 지도). 없으면 mapstart 로 만든 연습 지도
  #   [12/15] 시험 준비 시간에 USB 로 받은 지도를 확실히 고르게: 연습 지도(practice_map)는 다른 지도가 없을 때만.
  #   수정 시각(mtime)은 USB 에서 복사하면 옛 시각이 유지돼 연습 지도가 뽑힐 수 있음 → 이 리모에 들어온 시각(ctime) 순
  newest() { find "$R/given_map" \( -name '*.yaml' -o -name '*.yml' \) "$@" -printf '%C@\t%p\n' 2>/dev/null | sort -rn | cut -f2-; }
  Y=$(newest ! -name 'practice_map.*' | head -1)
  if [ -n "$Y" ]; then
    [ "$(newest ! -name 'practice_map.*' | wc -l)" -gt 1 ] && echo "[!] 조교님 지도가 여러 개 → 가장 나중에 넣은 것 사용"
  else
    Y=$(newest | head -1)
    [ -n "$Y" ] && echo "[!!] 연습 지도로 달립니다! 시험이면 USB 의 pgm·yaml 을 real/given_map/ 에 복사하고 start 다시"
  fi
  if [ -z "$Y" ] && [ -f "$R/maps/practice_map.yaml" ]; then
    Y="$R/maps/practice_map.yaml"; echo "[!] real/given_map/ 에 조교님 지도가 없어 연습 지도(mapstart 로 만든 것)를 씀"
  fi
  if [ -z "$Y" ]; then
    echo "[X] 지도가 없음: USB 의 조교님 pgm·yaml 을 real/given_map/ 에 복사"
    echo "    (연습: mapstart 로 한 바퀴 매핑하면 연습 지도가 생겨서 start 가 그걸 씀)"; exit 1
  fi
  echo "[1/4] 지도: $Y"
  # 2) 글로벌 패스: 지도나 코드가 바뀌었을 때만 새로 만든다
  SRC="$(dirname "$(dirname "$R")")/.given_src"
  # [12/12] 경로가 이 리모의 실제 조향 한계(최소 회전반경)를 넘지 않게: 조향 보정값(저장값, 없으면 0.41/0.0237)으로
  #   실제 최대 조향 = (명령 상한 0.51 - |trim|) × scale → 최대 곡률 = tan(그것) / 축거 0.2 (최대 1.6)
  #   12/12 가짜 차(실차 연습 지도): 반경 0.70 m 코너 경로는 이 리모(반경 약 1 m)가 못 돌아 빠르게 하면 블록 모서리에 닿음
  #   → 이 값으로 만든 경로(반경 1.18 m)는 최고 1.2 m/s 에서도 3/3 안 닿고 랩 19.9 → 17.6 s
  KMAX=$(awk -v f="$CALF" 'BEGIN{s=0.41; t=0.0237; while((getline l < f)>0){split(l,a," "); if(a[1]=="steer_scale")s=a[2]; if(a[1]=="steer_trim")t=a[2]}
         if(t<0)t=-t; r=(0.51-t)*s; k=sin(r)/cos(r)/0.20; if(k>1.6)k=1.6; printf "%.2f", k}')
  echo "      (경로 곡률 한계 $KMAX = 이 리모 최소 회전반경 약 $(awk -v k=$KMAX 'BEGIN{printf "%.2f", 1/k}') m)"
  DIR=${T6_DIR:-cw}     # [12/15] 주행 방향: 공지대로 시계방향 (연습 때 바꾸려면 T6_DIR=ccw start / T6_DIR=any start)
  # [12/15] 파일 시각 대신 내용(지도·경로 코드)으로 비교 → 같은 이름으로 다시 복사해도 바뀐 걸 알아챔
  SIG="$Y $KMAX $DIR $(cat "$Y" "$(dirname "$Y")"/*.pgm "$R/given_map.py" "$R/build_raceline_real.py" 2>/dev/null | cksum)"
  if [ ! -f "$CSV" ] || [ ! -f "$R/maps/q1_grid.npz" ] || [ "$(cat "$SRC" 2>/dev/null)" != "$SIG" ]; then
    echo "[2/4] 지도에서 글로벌 패스 만드는 중..."
    rm -f "$SRC"
    run "python3 $R/given_map.py $(printf '%q' "$Y") --kmax $KMAX --dir $DIR" || { echo "[X] 글로벌 패스를 못 만듦 (위 메시지 확인)"; exit 1; }
    echo "$SIG" > "$SRC"
  else
    echo "[2/4] 글로벌 패스: 이미 만든 것 사용 ($CSV)"
  fi
  trap 'map_cleanup; exit 0' EXIT
  trap 'exit 0' INT TERM HUP
  # 3) bringup + 위치추정 (뒤에서, 주행 중 Ctrl+C 가 안 닿게 별도 세션)
  want_rviz=""; printf '%s\n' "$@" | grep -qx 'rviz:=true' && want_rviz=1
  if [ -n "$DOCKER" ]; then
    kept=(); for a in "$@"; do case "$a" in rviz:=*) ;; *) kept+=("$a") ;; esac; done
    build_args given "${kept[@]}" rviz:=false
  else
    build_args given "$@"
  fi
  MAP_BRINGUP=$b
  echo "[3/4] bringup + 위치추정 켜는 중. 로그: tail -f $LOG"
  if [ -n "$DOCKER" ]; then
    host_bringup
    # 컨테이너 안에서 바로 뒤로 실행(-d): 본체 쪽 sudo·터미널과 상관없이 돎, Ctrl+C 도 안 닿음 (예전 setsid 와 같은 효과)
    : > "$LOG"
    $DK exec -d "$C6" bash -c "$ENV ros2 launch $R/$LAUNCH_REL $ARGS > $LOG 2>&1"
    if [ -n "$want_rviz" ]; then    # RViz 는 본체에서 (리모 화면). 2D Pose Estimate 로 위치를 찍어 줄 수 있음
      find_display
      (cd "$R" && setsid bash -c "$HOSTENV rviz2 -d $R/mapping.rviz" > /tmp/team6_rviz.log 2>&1 &)
      echo "[*] 리모 화면에 RViz (끄면 부담 0, 주행엔 영향 없게 따로 돎)"
    fi
  else
    setsid bash -c "$ENV ros2 launch $R/$LAUNCH_REL $ARGS" > "$LOG" 2>&1 &
  fi
  echo -n "      위치추정 켜는 중 (start 는 아무 데서나 쳐도 됨. 출발선에 놓고 Enter(준비) 때 다시 찾고 주행 방향도 그때 정함)"
  ok=""
  shown=""
  for i in $(seq 120); do
    grep -q '\[loc\] 위치 찾음 #1\|위치를 확실히 못 찾음' "$LOG" 2>/dev/null && { ok=1; break; }
    grep -qE 'process has died.*(limo_base|ydlidar|localizer)' "$LOG" 2>/dev/null && break
    # 무엇을 기다리는지 (위치추정이 2초마다 알림) → 바뀌면 화면에
    w=$(grep '\[loc\] 대기:' "$LOG" 2>/dev/null | tail -1 | sed 's/.*\[loc\] 대기: //; s/ ([0-9]* s째.*//')
    if [ -n "$w" ] && [ "$w" != "$shown" ]; then echo; echo "      ($i s) $w"; shown="$w"; fi
    echo -n "."; sleep 1
  done
  echo
  if [ -z "$ok" ]; then
    echo "[X] 위치추정이 시작되지 않음. 로그 마지막 부분:"; tail -15 "$LOG"
    echo "    → 라이다(/scan)·odom 이 나오는지 ./team6.sh check"; exit 1
  fi
  echo "  [위치] 위치추정 켜짐 (지금 자리: $(loc_last '\[loc\] 위치 찾음 #1\|위치를 확실히 못 찾음' | sed 's/^ *\[위치\] //' | cut -c1-60)…)"
  READY_DONE=""
  # 4) 조향 보정 (이 리모 처음일 때만 물어봄)
  ensure_calib
  # 5) 주행 (Enter). 멈추면 손으로 고쳐 놓고 Enter
  while true; do
    echo
    echo "[4/4 주행] 차를 트랙에 두고 손을 떼고 주변을 비우세요. PRO 는 control_mode 1, 리모컨 담당 대기."
    read -r -p "       Enter = 준비 (위치 확인 → 출발 대기) / q = 끝내기 : " a
    [ "$a" = q ] && exit 0
    pgrep_ 'localizer.py' || { echo "[X] 위치추정이 꺼져 있어요. 로그: tail -30 $LOG → q 로 끄고 start 다시"; exit 1; }
    if [ -z "$READY_DONE" ]; then
      echo "[*] 출발 자리에서 위치 찾는 중 (차를 움직이지 마세요, 1~몇 초)..."
      o0=$(loc_said '\[loc\] 글로벌 패스 방향\|\[loc\] 차가 경로 반대')
      if loc_check ready; then READY_DONE=1; ok_loc=1; else ok_loc=""; fi
      [ "$(loc_said '\[loc\] 글로벌 패스 방향\|\[loc\] 차가 경로 반대')" -gt "$o0" ] && \
        loc_last '\[loc\] 글로벌 패스 방향\|\[loc\] 차가 경로 반대'
    else
      echo "[*] 위치 확인..."
      o0=$(loc_said '\[loc\] 글로벌 패스 방향\|\[loc\] 차가 경로 반대')
      if loc_check check; then ok_loc=1; else ok_loc=""; fi
    fi
    # [12/15] 시계방향 경기인데 차가 반대로 놓였으면 출발하지 않고 다시
    if [ "$(loc_said '\[loc\] 글로벌 패스 방향\|\[loc\] 차가 경로 반대')" -gt "$o0" ] && \
       loc_last '\[loc\] 글로벌 패스 방향\|\[loc\] 차가 경로 반대' | grep -q '돌려 놓으세요'; then
      echo "[X] 차가 반대 방향이에요 → 180도 돌려 놓고 (가운데 섬이 차의 오른쪽) 다시 Enter"
      continue
    fi
    if [ -z "$ok_loc" ]; then
      echo "       → 차를 직선 구간 트랙 가운데에 진행 방향으로 두면 더 확실해요"
      read -r -p "       Enter = 그래도 출발 / q = 다시 놓고 처음부터 : " a
      [ "$a" = q ] && continue
    fi
    trap 'true' INT          # 주행 중 Ctrl+C 는 주행만 멈추고 여기로 (위치추정은 유지)
    echo "[*] 주행 코드 켜는 중 → '[출발 대기] 준비 완료' 가 나오면 조교님 '출발' 에 맞춰 Enter (멈추기: Ctrl+C)"
    # [12/12 대회 규정] launch 를 거치지 않고 직접 켬: 키보드 Enter 가 주행 코드에 바로 들어가서 즉시 출발
    run "$(pursuit_cmd)"
    trap 'exit 0' INT TERM HUP
    echo
    read -r -p "주행 멈춤. 손으로 차를 고쳐 놓고 Enter = 다시 / 새 속도 숫자(예: 0.6) / q = 끝내기 : " a
    case "$a" in
      q) exit 0 ;;
      "") ;;
      *[!0-9.]*) echo "[!] 숫자만 넣어요. 같은 설정으로 다시 갑니다." ;;
      *) kept=(); for x in "${DRIVE_ARGS[@]}"; do case "$x" in v_max:=*) ;; *) kept+=("$x") ;; esac; done
         DRIVE_ARGS=("${kept[@]}" "v_max:=$a"); echo "[*] v_max:=$a 로 바꿈" ;;
    esac
  done
}

# ---------------- ③ stop: 차만 멈추기 ----------------
do_stop() {
  if pgrep_ 'raceline_pursuit_real|mode:=drive'; then
    pkill_ 'raceline_pursuit_real|mode:=drive'   # 주행 코드가 꺼지면서 정지 명령을 보냄 (drive 터미널도 같이 끝남)
    sleep 2
    pgrep_ 'raceline_pursuit_real|mode:=drive' && pkillT_ 'raceline_pursuit_real|mode:=drive'
  fi
  # 혹시 몰라 정지 명령을 두 토픽에 직접 몇 번 더
  q "timeout 5 ros2 topic pub --times 5 -r 10 /cmd_vel geometry_msgs/msg/Twist '{}'" >/dev/null 2>&1 &
  q "timeout 5 ros2 topic pub --times 5 -r 10 /limo/ack_cmd ackermann_msgs/msg/AckermannDrive '{speed: 0.0, steering_angle: 0.0}'" >/dev/null 2>&1
  wait
  echo "[OK] 정지. SLAM 은 그대로라 ./team6.sh drive 로 다시 달릴 수 있어요 (전부 끄기: ./team6.sh stop all)"
}

cmd=$1; shift
case "$cmd" in
  start)
    do_given "$@" ;;
  mapstart)
    AUTO_DRIVE=true do_map "$@" ;;
  map)
    do_map "$@" ;;
  drive)
    prepare
    [ -f "$R/q1_raceline_real.csv" ] || { echo "[X] q1_raceline_real.csv 없음 → 먼저 ./team6.sh map"; exit 1; }
    pgrep_ 'slam_toolbox|localizer.py' || { echo "[X] SLAM/위치추정이 꺼져 있음 → 터미널 1의 start 또는 map 이 켜져 있어야 해요 (비상시: 출발 자리에서 ./team6.sh race)"; exit 1; }
    pgrep_ 'raceline_pursuit_real' && { echo "[X] 이미 주행 중 → 먼저 ./team6.sh stop"; exit 1; }
    echo "[*] 차를 트랙에 두고 주변을 비우세요. PRO 는 control_mode 1, 리모컨 담당 대기."
    read -r -p "    Enter = 출발 / q = 취소 : " a
    [ "$a" = q ] && exit 0
    run_launch drive "$@" ;;
  stop)
    if [ "$1" = all ]; then
      $DK rm -f "$C6" >/dev/null 2>&1
      pkill_ "$PKILL_PAT"
      sleep 3
      if pgrep_ "$PKILL_PAT"; then
        echo "[!] 아직 남은 게 있음 → 한 번 더 ./team6.sh stop all"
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
  calib)   # 조향 보정값 측정 (SLAM 이 켜져 있어야 정확: map 또는 start 의 매핑 끝난 상태에서, 다른 터미널)
    prepare
    pgrep_ 'raceline_pursuit_real' && { echo "[X] 주행 중 → 먼저 stop"; exit 1; }
    pgrep_ 'slam_toolbox|localizer.py' || echo "[!] SLAM/위치추정이 꺼져 있음 → 바퀴 odom 으로 재서 덜 정확 (map 을 켜 두고 하는 걸 추천)"
    pgrep_ 'teleop_twist_keyboard' && { echo "[X] 키보드 조종(teleop)이 켜져 있음 → 끄고 다시"; exit 1; }
    cargs=""; for x in "$@"; do cargs="$cargs $(printf '%q' "$x")"; done
    run "python3 $R/calib_steer.py --output $OUTPUT --save $CALF$cargs" ;;
  build)   # [대회 규칙] 도커 이미지 만들기 (리모에서 처음 한 번, 와이파이 필요, 5~15분)
    REPO="$(dirname "$R")"
    [ -f "$REPO/docker/Dockerfile" ] || { echo "[X] $REPO/docker/Dockerfile 없음 → t6pull"; exit 1; }
    echo "[*] 도커 이미지 $IMG6 만드는 중 (ROS 2 Humble 기본 이미지 받기 + 패키지 설치, 와이파이 필요)..."
    $DK build -t "$IMG6" -f "$REPO/docker/Dockerfile" "$REPO" || { echo "[X] 이미지 만들기 실패 (와이파이 확인)"; exit 1; }
    $DK run --rm "$IMG6" bash -c "source /opt/ros/humble/setup.bash && python3 -c 'import numpy, yaml, rclpy, tf2_ros, ackermann_msgs.msg, nav_msgs.msg; print(\"[OK] 이미지 안 패키지 확인\")'" \
      || { echo "[X] 이미지 안 확인 실패"; exit 1; }
    $DK images "$IMG6"
    echo "[OK] 이제 start 가 자동으로 도커 안에서 돌아요 (와이파이 없어도 됨). 제출용 파일: docker/실행방법.md 참고" ;;
  clean)   # [대회 규칙] 경기 끝나고 5분 안에 도커와 코드 삭제
    T6DIR="$(dirname "$(dirname "$R")")"
    case "$T6DIR" in */Documents/team6) ;; *) echo "[X] 지울 폴더가 이상함: $T6DIR (안 지움)"; exit 1 ;; esac
    echo "[!] 지울 것: 실행 중인 우리 노드·bringup, 도커 컨테이너($C6)·이미지($IMG6), 폴더 $T6DIR, ~/.bashrc 의 alias 줄"
    read -r -p "    정말 지울까요? y = 지우기 / 그 외 = 취소 : " a
    [ "$a" = y ] || { echo "취소"; exit 0; }
    pkill -INT -f "$PKILL_PAT" 2>/dev/null; sleep 3; pkill -TERM -f "$PKILL_PAT" 2>/dev/null
    $DK rm -f "$C6" >/dev/null 2>&1
    $DK rmi -f "$IMG6" >/dev/null 2>&1 && echo "[OK] 도커 이미지 $IMG6 삭제" || echo "[*] 도커 이미지 $IMG6 없음"
    sed -i '/limo_team6\/real\/aliases.sh/d' "$HOME/.bashrc" 2>/dev/null
    rm -f /tmp/team6_*.log
    cd / && rm -rf "$T6DIR" 2>/dev/null || sudo rm -rf "$T6DIR"
    [ -e "$T6DIR" ] && echo "[X] $T6DIR 가 남아 있음 → sudo rm -rf $T6DIR" || echo "[OK] $T6DIR 삭제"
    $DK image inspect "$IMG6" >/dev/null 2>&1 && echo "[X] 이미지가 남아 있음 → $DK rmi -f $IMG6" \
      || echo "[OK] 끝. (ros:humble-ros-base 기본 이미지는 다른 팀도 쓸 수 있어 남겨 둠. 지우려면: $DK rmi ros:humble-ros-base)"
    echo "    이 터미널의 alias(start 등)는 터미널을 닫으면 사라져요." ;;
  track)   # 글로벌 패스를 얼마나 잘 따라가는지 숫자로 (주행 중 다른 터미널에서, 보기만 함)
    prepare
    run "python3 $R/track_check.py" ;;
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
       echo '--- EKF'; ros2 node list | grep -i ekf || echo '  EKF 없음! (bringup 확인)';
       echo '--- odom TF'; timeout 5 ros2 run tf2_ros tf2_echo odom base_link 2>&1 | grep -m1 Translation || echo '  odom→base_link 없음';
       echo '--- map TF'; timeout 5 ros2 run tf2_ros tf2_echo map odom 2>&1 | grep -m1 Translation || echo '  map 없음 (SLAM 안 켜졌거나 스캔을 못 받음)';
       echo '--- 스캔'; timeout 4 ros2 topic hz /scan_fixed 2>&1 | grep -m1 'average rate' || echo '  /scan_fixed 없음';
       echo '--- 명령 토픽 (Subscription 1 인 쪽을 로봇이 들음)';
       echo -n '  /cmd_vel: '; ros2 topic info /cmd_vel 2>/dev/null | grep Subscription || echo 없음;
       echo -n '  /limo/ack_cmd: '; ros2 topic info /limo/ack_cmd 2>/dev/null | grep Subscription || echo 없음;
       echo '--- 모드'; timeout 3 ros2 topic echo /limo_status --once 2>/dev/null | grep -E 'control_mode|battery' || echo '  /limo_status 없음 (bringup 안 켜짐)';
       echo '--- 파일'; ls -l $R/q1_raceline_real.csv $R/maps 2>&1" ;;
  *)
    sed -n '2,20p' "$0"; exit 1 ;;
esac
