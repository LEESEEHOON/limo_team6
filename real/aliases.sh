# 팀6 LIMO 단축 명령 — 어느 폴더에서든 바로 사용 (LIMO1 은 컨테이너 밖, PRO 는 그냥)
#   새 리모: curl -fsSL https://raw.githubusercontent.com/LEESEEHOON/limo_team6/main/real/setup.sh | bash && . ~/Documents/team6/limo_team6/real/aliases.sh
T6="$HOME/Documents/team6/limo_team6/real"

alias start="$T6/team6.sh start"      # ★ 시험: 조교님 지도(given_map/) → 위치 찾기 → 조향 보정 → Enter → 주행
alias mapstart="$T6/team6.sh mapstart" # 예전 방식: 매핑 → 경로 → Enter → 주행 (연습 지도도 저장)
alias map="$T6/team6.sh map"          # (따로) 매핑만, 끝나도 켜 둠
alias drive="$T6/team6.sh drive"      # (따로) map 켜 둔 채 주행만
alias stop="$T6/team6.sh stop"        # 차만 멈춤 (SLAM 유지)
alias stopall="$T6/team6.sh stop all" # 전부 끄기
alias race="$T6/team6.sh race"        # 비상 재시작 (출발 자리·방향에서)
alias t6check="$T6/team6.sh check"    # 상태 확인
alias t6status="$T6/team6.sh status"  # control_mode (1 = 코드, 3 = 리모컨)
alias t6track="$T6/team6.sh track"    # 주행 중 글로벌 패스 이탈(cm) 보기 (다른 터미널)
alias t6build="$T6/team6.sh build"    # [대회] 도커 이미지 만들기 (처음 한 번, 와이파이 필요)
alias t6clean="$T6/team6.sh clean"    # [대회] 경기 끝나고 5분 안에: 노드 끄고 도커·코드 삭제 (y 확인)
alias t6calib="$T6/team6.sh calib"    # 조향 보정값 측정 (map/start 를 켜 둔 채 다른 터미널에서)
alias t6pull="git -C $HOME/Documents/team6/limo_team6 pull"   # 코드 최신으로
