#!/bin/bash
# [노트북에서] 리모 접속 + 코드 받기/최신화 + alias 설정을 한 번에. 끝나면 리모 터미널이 열려 있어서 바로 start.
#
#   limo 172.20.10.9        LIMO2 PRO (wego) — 기본
#   limo 172.20.10.9 1      LIMO1 (agilex)
#   limo                    지난번 IP·종류 그대로 (다른 터미널을 하나 더 열 때도 이것)
#   limo 172.20.10.9 x      코드 받기 없이 접속만
#
# 노트북에 설치 (한 번만, 노트북 터미널):
#   mkdir -p ~/.local/bin && curl -fsSL https://raw.githubusercontent.com/LEESEEHOON/limo_team6/main/real/limo.sh -o ~/.local/bin/limo && chmod +x ~/.local/bin/limo
#   → 새 터미널부터 limo 명령 사용 (안 되면 한 번 로그아웃/로그인, 또는 bash ~/.local/bin/limo <IP>)
SETUP_URL=https://raw.githubusercontent.com/LEESEEHOON/limo_team6/main/real/setup.sh
LAST="$HOME/.cache/team6_limo_last"
mkdir -p "$(dirname "$LAST")"

IP=$1; KIND=$2; SKIP=""
for a in "$@"; do [ "$a" = x ] && SKIP=1; done
[ "$KIND" = x ] && KIND=""
if [ -z "$IP" ]; then
  [ -f "$LAST" ] || { sed -n '2,10p' "$0"; exit 1; }
  read -r IP KIND < "$LAST"
  echo "[*] 지난번 리모로: $IP ($([ "$KIND" = 1 ] && echo LIMO1 || echo PRO))"
fi
case "$KIND" in 1|limo1|LIMO1|agilex) KIND=1; U=agilex; NAME=LIMO1 ;; *) KIND=pro; U=wego; NAME="LIMO2 PRO" ;; esac
echo "$IP $KIND" > "$LAST"

# 1) 연결 확인
echo -n "[1/3] $IP 연결 확인"
ok=""
for i in 1 2 3 4 5; do
  ping -c1 -W1 "$IP" >/dev/null 2>&1 && { ok=1; break; }; echo -n "."
done
echo
if [ -z "$ok" ]; then
  echo "[X] $IP 에 연결 안 됨."
  echo "    - 노트북과 리모가 같은 와이파이(핫스팟)인지"
  echo "    - IP 가 맞는지: 리모 화면 터미널에서 ip -4 -o a → wl 로 시작하는 줄의 inet 주소"
  echo "    - 리모 부팅이 끝났는지 (켜고 1~2분)"
  exit 1
fi

# 같은 IP 에 예전에 다른 리모가 있었으면 ssh 가 'HOST IDENTIFICATION HAS CHANGED' 로 막힘 (핫스팟에서 흔함)
SSHOPT=(-o StrictHostKeyChecking=accept-new -o ConnectTimeout=8)
if ssh "${SSHOPT[@]}" -o BatchMode=yes "$U@$IP" true 2>&1 | grep -q 'HOST IDENTIFICATION HAS CHANGED'; then
  echo "[!] 이 IP 에 예전에 다른 리모가 연결된 적이 있어 ssh 가 막혀요 (같은 IP 를 다른 리모가 받음)."
  read -r -p "    예전 기록을 지우고 접속할까요? Enter = 예 / q = 취소 : " a
  [ "$a" = q ] && exit 0
  ssh-keygen -R "$IP" >/dev/null 2>&1
fi

# 2) 접속 + 코드 받기 + alias → 3) 리모 터미널 그대로
echo "[2/3] $NAME 접속: ssh $U@$IP  (비밀번호를 물으면 리모 비밀번호)"
if [ -n "$SKIP" ]; then
  REMOTE="exec bash -i"
else
  REMOTE="echo '[3/3] 코드 받기/최신화 + alias'; curl -fsSL $SETUP_URL | bash; echo; echo '[*] 메뉴가 뜨면 1'; exec bash -i"
fi
exec ssh -t "${SSHOPT[@]}" "$U@$IP" "$REMOTE"
