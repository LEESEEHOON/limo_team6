# 한 줄로 켜기 (team6.launch.py, team6.sh) — LIMO1 / PRO 공통

터미널마다 export, cd, source 하던 걸 하나로 묶었다. 예전 방식(터미널 여러 개)도 그대로 쓸 수 있다.

## LIMO1 (도커, `ssh agilex@IP`) — 컨테이너 밖에서 (PRO 도 명령은 같음)

```bash
cd ~/Documents/team6/limo_team6 && git pull
cd real && chmod +x team6.sh
. ./aliases.sh && grep -q aliases.sh ~/.bashrc || echo '. ~/Documents/team6/limo_team6/real/aliases.sh' >> ~/.bashrc
```

alias 설정 후에는 어느 폴더에서든 `map` / `drive` / `stop` / `stopall` / `race` / `t6check` / `t6status` / `t6pull`.

| 할 일 | 명령 |
| --- | --- |
| **★ 시험 (이것 하나)** | 조교님 지도를 `real/given_map/` 에 넣어 두고 `start` → 지도에서 경로 생성 → 위치 찾기(맵 어디서든) → 조향 보정(처음 리모만) → Enter → 주행 → Ctrl+C 로 멈추면 손으로 고쳐 놓고 Enter / 속도 숫자 / q |
| 예전 방식 (매핑) | `mapstart` → 매핑 → teleop 한 바퀴(자동 종료) → 경로 자동 생성 → Enter → 계속 주행 (연습 지도도 저장) |
| **저장된 맵으로 다시** | `mapstart` → `o` (또는 `mapstart map:=old`). 차를 처음 매핑을 시작한 자리·같은 방향에 두면 매핑 없이 바로 주행 |
| 대회 규칙: 도커 | `t6build` (이미지 만들기, 처음 한 번) → 이후 `start` 는 도커 안에서 / 경기 후 `t6clean` (y → 도커·코드 삭제). `docker/실행방법.md` |
| 차만 멈추기 / 전부 끄기 | `stop` / `stopall` (다른 터미널에서) |
| 따로 하기 | 터미널 1 `map`, 터미널 2 `drive` |
| 비상 재시작 | `race` (출발 자리·방향에서) |
| 상태 확인 | `t6check`, `t6status` |
| 새 리모 준비 | `curl -fsSL is.gd/limoteam6 \| bash; bash` (안 되면 `curl -fsSL https://raw.githubusercontent.com/LEESEEHOON/limo_team6/main/real/setup.sh \| bash; bash`) |

- 컨테이너가 없으면 만들고, 빠진 패키지(EKF용 `libgeographic19`, `ros-humble-geographic-msgs` 등)는 알아서 설치한다.
- 누가 bringup 을 이미 띄웠으면 새로 띄우지 않고 그걸 쓴다 (두 개 띄우면 `Check sum failed`).
- 주행 명령은 `/cmd_vel` 과 `/limo/ack_cmd` 둘 다로 보낸다 (`output:=both`, 리모마다 듣는 토픽이 달라서). 리모 화면 RViz 는 기본으로 꺼져 있음(`rviz:=true` 로 켬). 노트북에서는 `laptop_rviz.sh`.
- 값 바꾸기: `./team6.sh race v_max:=0.8 laps:=3 extra:="-p v_avoid:=0.6 -p steer_fast:=false"`
- 끄기: 주행은 Ctrl+C 또는 `./team6.sh stop`, 전부는 `./team6.sh stop all` (안 끄면 다음 bringup 과 충돌).

## LIMO2 PRO (`ssh wego@IP`, 도커 없음)

LIMO1 과 **똑같이** `./team6.sh map / drive / stop` (리모 종류는 `whoami`로 자동 구분).
PRO 는 `/limo/ack_cmd` 를 들어서 `output:=ackermann` 이 붙고, 키보드 teleop 변환(`cmd_vel_to_ack.py`)이 같이 켜진다.
teleop/자율주행은 `control_mode: 1` 일 때만 먹는다 (`./team6.sh status`, 3 이면 리모컨 스위치로 바꾸기).

## 같이 켜지는 보조 프로그램

| 파일 | 하는 일 | 왜 |
| --- | --- | --- |
| `scan_fix.py` | `/scan` 점 개수를 첫 스캔 개수로 고정해 `/scan_fixed` 로 냄 (SLAM 이 이걸 봄) | 248/249 처럼 개수가 바뀌면 slam_toolbox 가 스캔을 버려서 지도가 안 생김 (12/02 PRO) |
| `cmd_vel_to_ack.py` | `/cmd_vel`(Twist) → `/limo/ack_cmd`(Ackermann), PRO 만 | PRO 는 키보드 teleop 명령을 못 들음 |

## 모드

| mode | 켜지는 것 | 주의 |
| --- | --- | --- |
| `map` | bringup + SLAM(매핑) + `build_raceline_real.py` | 출발점에 두고 시작. 끝나도 끄지 말고 바로 `drive` (SLAM 을 다시 켜면 지도 기준이 바뀜) |
| `drive` | `raceline_pursuit_real.py` 만 (team6.sh 는 laps 안 주면 계속) | `map`/`race` 가 켜져 있을 때 |
| `race` | bringup + SLAM(매핑) + 주행 | 새 SLAM 은 켠 자리가 원점 → **매핑 때와 같은 자리·방향**에서 켜야 레이싱 라인이 맞음. `build_raceline` 은 안 켬 (Q1 결과 보존) |
| `loc` | bringup + SLAM(위치추정, `maps/q1_map`) + 주행 | `race` 와 같은 조건. 지도 경로는 자동 |

인자: `bringup`(true), `output`(ackermann), `v_max`(0.5), `laps`(1), `extra`(""), `slam_delay`(8.0 s), `relay`(true), `rviz`(false)

RViz 같이 켜기: `./team6.sh map rviz:=true` (PRO 만. 리모 화면 터미널, 또는 노트북에서 `ssh -X wego@IP` 로 접속하면 노트북에 뜸. LIMO1 컨테이너는 화면이 없어 안 됨)
