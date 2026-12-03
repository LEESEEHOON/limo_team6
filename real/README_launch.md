# 한 줄로 켜기 (team6.launch.py, team6.sh) — LIMO1 / PRO 공통

터미널마다 export, cd, source 하던 걸 하나로 묶었다. 예전 방식(터미널 여러 개)도 그대로 쓸 수 있다.

## LIMO1 (도커, `ssh agilex@IP`) — 컨테이너 밖에서 (PRO 도 명령은 같음)

```bash
cd ~/Documents/team6/limo_team6 && git pull
cd real && chmod +x team6.sh
```

| 할 일 | 명령 |
| --- | --- |
| **Q1 전부** | `./team6.sh q1` → 매핑 → teleop 한 바퀴(기록되면 자동 종료) → Enter → 주행 → Enter/속도/q |
| **Q2** | `./team6.sh q2` (매핑 때 출발 자리·방향에 두고) |
| Q1 따로 | 터미널 1 `./team6.sh map`, 터미널 2 `./team6.sh teleop` → `./team6.sh drive` |
| 상태 확인 | `./team6.sh check`, `./team6.sh status` |
| 다 끄기 | `./team6.sh stop` |
| RViz 도 | 뒤에 `rviz:=true` (PRO 만) |

- 컨테이너가 없으면 만들고, 빠진 패키지(EKF용 `libgeographic19`, `ros-humble-geographic-msgs` 등)는 알아서 설치한다.
- 누가 bringup 을 이미 띄웠으면 새로 띄우지 않고 그걸 쓴다 (두 개 띄우면 `Check sum failed`).
- LIMO1 은 `/cmd_vel` 을 들어서 `output:=twist` 가 자동으로 붙는다.
- 값 바꾸기: `./team6.sh race v_max:=0.8 laps:=3 extra:="-p v_avoid:=0.6 -p steer_fast:=false"`
- 끄기: 그 터미널에서 Ctrl+C. SSH 가 끊겼으면 다시 접속해서 `./team6.sh stop` (안 끄면 다음 bringup 과 충돌).

## LIMO2 PRO (`ssh wego@IP`, 도커 없음)

LIMO1 과 **똑같이** `./team6.sh map / teleop / drive / race` (리모 종류는 `whoami`로 자동 구분).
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
| `drive` | `raceline_pursuit_real.py` 만 | `map`/`race` 가 켜져 있을 때 |
| `race` | bringup + SLAM(매핑) + 주행 | 새 SLAM 은 켠 자리가 원점 → **매핑 때와 같은 자리·방향**에서 켜야 레이싱 라인이 맞음. `build_raceline` 은 안 켬 (Q1 결과 보존) |
| `loc` | bringup + SLAM(위치추정, `maps/q1_map`) + 주행 | `race` 와 같은 조건. 지도 경로는 자동 |

인자: `bringup`(true), `output`(ackermann), `v_max`(0.5), `laps`(1), `extra`(""), `slam_delay`(8.0 s), `relay`(true), `rviz`(false)

RViz 같이 켜기: `./team6.sh map rviz:=true` (PRO 만. 리모 화면 터미널, 또는 노트북에서 `ssh -X wego@IP` 로 접속하면 노트북에 뜸. LIMO1 컨테이너는 화면이 없어 안 됨)
