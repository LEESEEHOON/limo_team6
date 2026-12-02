# 한 줄로 켜기 (team6.launch.py, team6.sh)

터미널마다 export, cd, source 하던 걸 하나로 묶었다. 예전 방식(터미널 여러 개)도 그대로 쓸 수 있다.

## LIMO1 (도커, `ssh agilex@IP`) — 컨테이너 밖에서

```bash
cd ~/Documents/team6/limo_team6 && git pull
cd real && chmod +x team6.sh
```

| 할 일 | 터미널 1 | 터미널 2 |
| --- | --- | --- |
| Q1 매핑 | `./team6.sh map` | `./team6.sh teleop` → 천천히 한 바퀴, 터미널 1에 `완료` 나오면 teleop Ctrl+C |
| Q1 주행 | (map 켜 둔 채) | `./team6.sh drive` |
| Q2 주행 | `./team6.sh race` (매핑 때 출발 자리·방향에 두고) | |
| 상태 확인 | `./team6.sh check` | |
| 다 끄기 | `./team6.sh stop` | |

- 컨테이너가 없으면 만들고, 빠진 패키지(EKF용 `libgeographic19`, `ros-humble-geographic-msgs` 등)는 알아서 설치한다.
- 누가 bringup 을 이미 띄웠으면 새로 띄우지 않고 그걸 쓴다 (두 개 띄우면 `Check sum failed`).
- LIMO1 은 `/cmd_vel` 을 들어서 `output:=twist` 가 자동으로 붙는다.
- 값 바꾸기: `./team6.sh race v_max:=0.8 laps:=3 extra:="-p v_avoid:=0.6 -p steer_fast:=false"`
- 끄기: 그 터미널에서 Ctrl+C. SSH 가 끊겼으면 다시 접속해서 `./team6.sh stop` (안 끄면 다음 bringup 과 충돌).

## LIMO2 PRO (`ssh wego@IP`, 도커 없음)

```bash
export ROS_DOMAIN_ID=6; export ROS_LOCALHOST_ONLY=0
ros2 launch ~/Documents/team6/limo_team6/real/launch/team6.launch.py mode:=map        # Q1 매핑 (조종은 리모컨)
ros2 launch ~/Documents/team6/limo_team6/real/launch/team6.launch.py mode:=drive      # Q1 주행 (새 터미널, map 켜 둔 채)
ros2 launch ~/Documents/team6/limo_team6/real/launch/team6.launch.py mode:=race       # Q2
```
PRO 는 `/limo/ack_cmd` 를 들으므로 `output` 기본값(ackermann) 그대로.

## 모드

| mode | 켜지는 것 | 주의 |
| --- | --- | --- |
| `map` | bringup + SLAM(매핑) + `build_raceline_real.py` | 출발점에 두고 시작. 끝나도 끄지 말고 바로 `drive` (SLAM 을 다시 켜면 지도 기준이 바뀜) |
| `drive` | `raceline_pursuit_real.py` 만 | `map`/`race` 가 켜져 있을 때 |
| `race` | bringup + SLAM(매핑) + 주행 | 새 SLAM 은 켠 자리가 원점 → **매핑 때와 같은 자리·방향**에서 켜야 레이싱 라인이 맞음. `build_raceline` 은 안 켬 (Q1 결과 보존) |
| `loc` | bringup + SLAM(위치추정, `maps/q1_map`) + 주행 | `race` 와 같은 조건. 지도 경로는 자동 |

인자: `bringup`(true), `output`(ackermann), `v_max`(0.5), `laps`(1), `extra`(""), `slam_delay`(8.0 s)
