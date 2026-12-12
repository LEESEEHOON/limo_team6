#!/bin/bash
# 새 리모 준비 (코드 받기/최신화 + alias 설정). 여러 번 실행해도 안전 — 지워졌으면 다시 실행하면 됨.
# 리모에서 (LIMO1 은 컨테이너 밖) 한 줄 (끝의 '; bash' = 새 셸을 열어 alias 를 바로 씀):
#   curl -fsSL is.gd/limoteam6 | bash; bash
#   (단축 주소가 안 되면) curl -fsSL https://raw.githubusercontent.com/LEESEEHOON/limo_team6/main/real/setup.sh | bash; bash

D="$HOME/Documents/team6"
REPO="$D/limo_team6"
R="$REPO/real"
mkdir -p "$D" || exit 1

if [ -d "$REPO/.git" ]; then
  echo "[*] 코드가 이미 있음 → 최신으로 (git pull)"
  git -C "$REPO" pull --ff-only || echo "[!] git pull 실패 → 와이파이 확인. 리모에서 파일을 고쳤다면: git -C $REPO stash 후 다시"
else
  echo "[*] 코드 받는 중 (git clone)"
  git clone https://github.com/LEESEEHOON/limo_team6.git "$REPO" || { echo "[X] git clone 실패 → 와이파이 확인"; exit 1; }
fi

chmod +x "$R/team6.sh" 2>/dev/null
for f in team6.sh aliases.sh launch/team6.launch.py scan_fix.py cmd_vel_to_ack.py; do
  [ -f "$R/$f" ] || { echo "[X] $R/$f 없음 → 저장소 확인"; exit 1; }
done

if grep -q 'limo_team6/real/aliases.sh' "$HOME/.bashrc" 2>/dev/null; then
  echo "[*] alias 는 이미 설정돼 있음"
else
  echo '. ~/Documents/team6/limo_team6/real/aliases.sh' >> "$HOME/.bashrc"
  echo "[*] alias 설정함 (다음 접속부터 자동)"
fi

echo
echo "[OK] 준비 끝 ($(whoami)@$(hostname), 최신 커밋: $(git -C "$REPO" log -1 --format='%h %s' 2>/dev/null))"
echo "     (설치 명령 끝의 '; bash' 가 새 셸을 열어 start 등 단축 명령이 바로 됨. 메뉴가 뜨면 1)"
echo "     다음: start  (처음이면 t6build 로 도커 이미지 먼저)"
