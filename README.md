# limo_team6

팀6 실물 LIMO(LIMO2 PRO) 레이싱 코드. 기말 대회(12/16) 방식: 조교님 지도(pgm·yaml)로 매핑 없이, 리모 화면만 사용.

## 리모 받으면 (리모 화면 터미널)

```bash
curl -fsSL is.gd/limoteam6 | bash; bash
# 단축 주소가 안 되면: curl -fsSL https://raw.githubusercontent.com/LEESEEHOON/limo_team6/main/real/setup.sh | bash; bash
t6build          # 도커 이미지 (처음 한 번, 와이파이 필요)
start            # 지도 → 경로 → 위치 찾기 → (처음이면 조향 보정) → Enter 준비 → Enter 출발
t6clean          # 경기 끝나고 5분 안에: 도커·코드 삭제 (y)
```

자세한 순서: [`real/실습_순서.md`](real/실습_순서.md) · 명령 모음: [`real/README_launch.md`](real/README_launch.md) · 도커 제출용: [`docker/실행방법.md`](docker/실행방법.md)

```
real/              코드 전부 (team6.sh 가 본체, start/t6build/t6clean 등)
real/given_map/    조교님 지도(*.pgm, *.yaml)를 넣는 곳 → 대회 전날 push
docker/            Dockerfile, 실행방법.md (대회 규칙: 이미지·실행 방법 제출)
docs/              실습 기록 (12/02 LIMO2 PRO 손으로 켜는 가이드)
```

예전 방식 코드(real_backup/)는 12/12 에 지움 (git 기록에 남아 있음: `git show 070f4d7:real_backup/...`).
