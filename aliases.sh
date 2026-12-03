# 팀6 LIMO 단축 명령 — 어느 폴더에서든 바로 사용 (LIMO1 은 컨테이너 밖, PRO 는 그냥)
#   처음 한 번:  . ~/Documents/team6/limo_team6/real/aliases.sh && echo '. ~/Documents/team6/limo_team6/real/aliases.sh' >> ~/.bashrc
T6="$HOME/Documents/team6/limo_team6/real"

alias map="$T6/team6.sh map"          # ① 터미널 1: 매핑 + 글로벌 패스 (끝나도 켜 둠)
alias drive="$T6/team6.sh drive"      # ② 터미널 2: 자율주행, 멈출 때까지 계속  (예: drive v_max:=0.8)
alias stop="$T6/team6.sh stop"        # ③ 차만 멈춤 (SLAM 유지 → 다시 drive)
alias stopall="$T6/team6.sh stop all" # 전부 끄기
alias race="$T6/team6.sh race"        # 비상 재시작 (출발 자리·방향에서)
alias t6check="$T6/team6.sh check"    # 상태 확인
alias t6status="$T6/team6.sh status"  # control_mode (1 = 코드, 3 = 리모컨)
alias t6pull="git -C $HOME/Documents/team6/limo_team6 pull"   # 코드 최신으로
