#!/bin/bash
# [노트북에서] 리모의 지도·라이다·글로벌 패스·로컬 패스를 노트북 RViz 로 본다.
#   리모에서 start(또는 map)를 켜기 전이든 뒤든 실행해 두면, 리모 지도(/map)가 보이는 순간 RViz 가 자동으로 뜬다.
#
#   (노트북) bash ~/Documents/team6/limo_team6/real/laptop_rviz.sh
#   저장소가 노트북에 없으면:  curl -fsSL https://raw.githubusercontent.com/LEESEEHOON/limo_team6/main/real/laptop_rviz.sh | bash
#
# 조건: 노트북과 리모가 같은 와이파이(또는 핫스팟), 노트북에 ROS 2 Humble + rviz2.
# 와이파이가 느리면 화면이 늦게 따라온다. 리모 화면에도 RViz 를 띄울 필요가 없으면 리모에서 start rviz:=false (리모 계산 여유).
DOMAIN=${T6_DOMAIN:-6}
WAIT=${T6_WAIT:-600}                     # 지도를 최대 몇 초 기다릴지

if [ -f /opt/ros/humble/setup.bash ]; then
  source /opt/ros/humble/setup.bash
else
  echo "[X] 노트북에 ROS 2 Humble 이 없음 (/opt/ros/humble)"; exit 1
fi
command -v rviz2 >/dev/null || { echo "[X] rviz2 가 없음 → sudo apt install ros-humble-rviz2"; exit 1; }
export ROS_DOMAIN_ID=$DOMAIN ROS_LOCALHOST_ONLY=0

# RViz 설정: 저장소의 real/mapping.rviz (없으면 GitHub 에서 받아 둠)
HERE=$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" 2>/dev/null && pwd)
CFG="$HERE/mapping.rviz"
if [ ! -f "$CFG" ]; then
  CFG="$HOME/.cache/team6_mapping.rviz"
  mkdir -p "$(dirname "$CFG")"
  curl -fsSL https://raw.githubusercontent.com/LEESEEHOON/limo_team6/main/real/mapping.rviz -o "$CFG" \
    || { echo "[!] RViz 설정을 못 받음 → 기본 화면으로 (Fixed Frame 을 map 으로, Map·LaserScan·Path(/plan) 추가)"; CFG=""; }
fi

ros2 daemon stop >/dev/null 2>&1          # 예전 목록 지우고 새로 찾기
echo "[*] 리모 지도(/map) 기다리는 중 (도메인 $DOMAIN, 최대 ${WAIT}초). 리모에서 start 를 켜면 RViz 가 뜹니다..."
t0=$(date +%s)
until ros2 topic list 2>/dev/null | grep -qx /map; do
  if [ $(( $(date +%s) - t0 )) -ge "$WAIT" ]; then
    echo "[X] ${WAIT}초 동안 /map 이 안 보임."
    echo "    - 리모에서 start/map 이 [OK] SLAM 준비됨 까지 갔는지"
    echo "    - 노트북과 리모가 같은 와이파이인지 (ping <리모IP>)"
    echo "    - 노트북에서 ros2 topic list 에 /scan 이 보이는지 (안 보이면 공유기가 기기 간 통신을 막는 것 → 핫스팟)"
    exit 1
  fi
  sleep 2
done
echo "[OK] 리모 지도가 보임 → RViz 를 엽니다. 글로벌 패스(파란 선)는 한 바퀴 매핑이 끝나면, 로컬 패스(초록)는 주행 중에 보여요."
[ -n "$T6_TEST" ] && { echo "(시험 모드: RViz 는 안 띄움)"; exit 0; }
if [ -n "$CFG" ]; then exec rviz2 -d "$CFG"; else exec rviz2; fi
