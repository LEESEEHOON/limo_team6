# 실물 LIMO용 코드 (팀6)

시뮬 코드(`ws_limo_humble/src/limo_ros2/limo_slam/scripts/`)는 그대로 두고, 실물용은 이 폴더에 복사본으로 따로 만들었습니다.

| 파일 | 시뮬 원본 | 바꾼 점 |
| --- | --- | --- |
| `raceline_pursuit_real.py` | `raceline_pursuit.py` | 출력 `/limo/ack_cmd`(AckermannDrive), `use_sim_time` 끔, 라이다 토픽·경로 파일을 옵션으로, 실물 속도·축거(0.20 m), 라이다가 끊기면 정지, **[A] 지도 기반 장애물 구분, [D] 속도 결정 정리** (아래 참고) |
| `build_raceline_real.py` | `build_raceline.py` | 경로를 이 폴더에 저장(`q1_raceline_real.csv`), 최적화 도구가 없으면 중앙선으로 저장, 로컬라이제이션용 지도 저장(`maps/q1_map`), 장애물 구분용 벽 지도 저장(`maps/q1_grid.npz`), 출발점 근처 통과/정지도 한 바퀴로 판정, `use_sim_time` 끔 |
| `mapper_params_online_async.yaml` | 같은 이름 | `use_sim_time: false` |
| `mapper_params_localization.yaml` | 같은 이름 | `use_sim_time: false`, 지도 경로와 시작 자리는 아래 참고 |

## 추가 알고리즘 (2026-11-20, 시뮬 검증)

- **[A] 지도 기반 장애물 구분**: 매핑 때 저장한 벽 지도(`maps/q1_grid.npz`)에서 벽 근처(12 cm)의 라이다 점은 벽, 나머지는 장애물로 본다.
  충돌 검사와 경로 비용은 벽+장애물 모두 보고, **장애물 옆 감속에만 장애물 점을 쓴다** (벽 옆에서 감속하지 않게). 매핑할 때 트랙이 비어 있어야 한다. 끄기: `-p use_wall_map:=false`
- **[D] 속도 결정 정리**: v = min(레이싱 라인 속도, local path 곡률 제한, 장애물 옆 간격 제한(그 지점까지 감속 가능한 속도), 조향 횡가속도 제한). 가속만 `a_long_max`로 제한.
  예전의 "레이싱 라인에 장애물이 보이면 무조건 감속", "핸들 각도 비례 감속"은 뺐다.
- 새 파라미터: `v_gap_min`(장애물 바로 옆 속도, 0.15), `gap_full`(이 간격 이상이면 장애물 감속 없음, 0.20 m), `a_brake`(0.4), `wall_tol`(0.12 m), `use_wall_map`(true)
- 시뮬 끼임 줄이기 (2026-11-21, 맵마다 3~5회): 장애물이 급커브 정점에 있으면 차가 바깥으로 밀린 뒤 급하게 라인으로 돌아오다 장애물 모서리에 걸렸다.
  비켜 가는 최소 길이 `transition_min` 1.2→1.8 m, 장애물·벽과 가까운 경로를 더 싫어하게 `clear_pref` 0.15→0.25 m, `w_clear` 0.6→1.2로 바꿔 **장애물3 평균 58.8 s(5회 중 4회 끼임) → 47.2 s(끼임 0)**, 장애물1 약 50 s, 장애물 없음 44.2 s. 세 값 모두 거리·비용 값이라 실물 기본값에도 적용.
- 시뮬 파라미터 비교 (2026-11-21): 코너 속도·브레이크·장애물 옆 감속을 **같이** 올린 조합(`a_lat_max 1.0, a_long_max 0.8, a_brake 1.0, v_gap_min 0.6, gap_full 0.20`)이 장애물1 48.8/48.9 s, 장애물3 46.6 s로 가장 빠르고 끼임 없음. 하나만 올리면 장애물 앞에서 끼어 오히려 느려짐. 실물 기본값은 `gap_full`만 0.20으로 바꾸고 나머지는 실물에서 맞춤.
- 시뮬 비교 (맵마다 2회, v_max 1.0): 장애물 없음 48.6→46.9 s, 장애물1 59.3→51.8 s, 장애물3 74.9→55.7 s (평균). 장애물과 차체 최소 간격 0 cm(스침)→2.7~9.4 cm. 제어 계산 평균 5~8 ms / 최대 35 ms (주기 50 ms)

## 추가 기능 2 (2026-11-21): TTC 비상 브레이크, 다른 리모 추적, B

| 기능 | 기본 | 내용 | 시뮬 결과 |
| --- | --- | --- | --- |
| TTC 비상 브레이크 (`use_ttc`, `a_emerg`) | **켬** | 지금 명령(속도, 조향)대로 굴려서 차체가 닿는 거리 s_c를 구하고 v ≤ √(2·a_emerg·(s_c − 5 cm))로 제한 | 고정 장애물 맵 18판에서 헛브레이크 0회. 플래너가 틀렸을 때의 마지막 안전장치 |
| 다른 리모 추적 (`use_tracking`) | 끔 | 장애물 점을 덩어리로 묶고 점별 이동량 중앙값으로 속도 추정, 4프레임 연속 일정하면 움직임으로 보고 경로 검사 때 예상 위치로 옮김 | 움직이는 상자는 0.35 m/s로 맞게 추정. 하지만 지나가며 보는 멈춘 장애물을 움직인다고 착각해 6판 중 1판에서 끼임(82 s) → 기본 끔 |
| B: 비켜 가는 모양 여러 개 (`trans_scales`, `local_length_max`, `w_speed`) | 끔 | 옆으로 옮기는 길이 3종류, 속도 비례 시야, '낼 수 있는 속도' 비용 | 랩타임 이득 없음, 계산 2배(최대 52 ms > 주기 50 ms) → 기본 끔 |

- 움직이는 상자 시나리오(같은 방향 0.35 m/s, 다가오며 후진 0.3 m/s, 1.2 m 앞에서 급정거 후 0.4 m/s 후진): 추적 없이도 모두 간격 10~27 cm로 추월/회피.
- 주의: 시뮬을 켠 직후 첫 판은 SLAM 지도가 덜 맞아 장애물을 스치는 경우가 많았다. 실물에서도 SLAM을 켠 뒤 한 바퀴 돌고 나서 기록을 재는 게 좋다.
- 시뮬 테스트 값: `-p a_lat_max:=1.0 -p a_long_max:=0.8 -p a_brake:=1.0 -p v_gap_min:=0.6 -p a_emerg:=1.5` (v_max 1.0)

## 추가 기능 3 (2026-11-28): 레이싱용 (11/25 실물 조건 반영)

11/25 실물 실습 결과(`../docs/실습기록_1125.md`)를 기본값에 넣고, 다른 팀 리모와 레이싱하는 상황에 맞췄다.

- 기본값: `v_max` 1.0, `v_avoid` 0.6, `local_length` 2.0, 장애물 옆 감속 끔(`use_gap_speed` false). 실물에서 31.2 s 나온 설정이라 `python3 raceline_pursuit_real.py`만 치면 된다.
- 늦은 브레이크: 끝까지 빈 경로가 없어도 '가장 멀리까지 빈' 경로를 따라가며 막힌 곳 `stop_gap`(30 cm) 앞에서 설 수 있는 속도로만 줄인다.
- 급회피(`steer_trigger` 2.0 m, `steer_hold` 0.7 m): 막힌 곳이 2 m 안이면 S자 조향 궤적으로 비켜 가고, 한 번 시작하면 앞이 트일 때까지 유지한다.
  0.8 m로 줄여 봤더니 움직이는 앞차 뒤를 따라가며 TTC 브레이크를 밟다가 뒤차에 받혀서 2.0으로 정했다.
- 후진 최소화: 앞 장애물이 `reverse_dist`(10 cm) 안이거나, 실제로 걸렸거나, `wait_max`(3 s) 기다려도 안 풀릴 때만 후진. 그 전엔 멈춰서 기다린다.
- F1식 선택: 피하던 방향을 반대로 바꾸지 않기(`w_side`), 다가오는 코너 안쪽으로 추월하기(`w_inside`).

시뮬 결과 (v_max 1.0, `../simul/real_test/rtest13~18.sh`, 판마다 랩타임):

| 상황 | 이번 주 실물 설정 (이전 코드) | 지금 코드 |
| --- | --- | --- |
| 장애물 없음 | 44.3 s | 44.2 s |
| 장애물 1 | 48.1 s | 47.7 / 47.2 s (한 판은 SLAM 위치 튐으로 83 s) |
| 장애물 3 | 47.2 / 47.5 s | 47.5 / 47.2 s |
| 움직이는 상자 (급정거 / 따라가기 / 후진) | 44.2~44.3 s | 44.2~44.3 s |
| 상대 리모 4대 레이싱 (`rtest17.sh`) | 48.3 / 47.4 s | 47.6 / 47.5 / 47.6 s, 끼임 0, TTC 0 |

레이싱 상대(`race_mover.py`)는 우리를 피하지 않는다: 느린 차 0.4 m/s, 옆 차선 0.55 m/s, 우리 쪽으로 차선을 바꿔 막는 차, 급정거 후 후진하는 차.
막는 차·후진하는 차와는 두 코드 모두 옆으로 스치는 접촉이 있었다(상대가 우리 쪽으로 들어옴).

### 베르스타펜식 옵션 A·B·C (2026-11-28, 기본은 모두 꺼짐)

| 옵션 | 내용 | 켜는 법 |
| --- | --- | --- |
| A | 코너 안에서는 따라가다가 출구·직선에서 추월 | `-p corner_follow:=true` |
| B | 장애물 옆을 지날 때 6 cm 더 띄움 | `-p pass_margin:=0.06` |
| C | 급회피 중에도 옆이 넉넉하면 레이싱 라인 속도까지 | `-p steer_fast:=true` |

시뮬 상황 7가지(`../simul/real_test/rtest19.sh`, 상대는 우리를 피하지 않음), 랩타임:

| 상황 | 모두 끔 (기본) | B·C | A·B·C |
| --- | --- | --- | --- |
| 동시 출발 (옆, 뒤) | 44.4 s | 44.4 s | 44.4 s |
| 빠른 뒤차 + 느린 앞차 | **45.1 s** | 64.2 s (끼임 2) | 51.3 s |
| 코너 직전 느린 차 | 45.6 s | 45.6 s | 45.7 s |
| 코너 출구 고장 차 | 44.3 s | 44.6 s | 44.4 s |
| 좌우로 흔드는 차 | **44.5 s** | 45.4 s | 46.2 s |
| 나란히 막는 2대 | **45.8 s** | 57.2 s | 62.0 s |
| 2바퀴 트래픽 | **89.9 s** | 90.4 s | 90.4 s |

B는 넓은 곳에선 간격을 늘렸지만(고장 차 9 → 21 cm) 좁은 틈은 못 지나간다고 봐서 추월을 포기했고, A는 막는 차 뒤에서 느렸다.
모두 끈 쪽이 7가지 중 어느 상황에서도 가장 느리지 않아서 기본값으로 했다. 흔드는 차·막는 차와의 접촉은 세 설정 모두 있었다.

## 실물에서 처음 확인할 것 (순서대로)

터미널마다 `export ROS_DOMAIN_ID=6`, `export ROS_LOCALHOST_ONLY=0` 을 먼저 입력합니다. (조교님 번호 확인 후 변경)

1. bringup (기말실습공지 방식): 도커 `yspark98/limo1_humble` 컨테이너 안에서 `ros2 launch wego teleop_launch.py`
   - tf, 라이다 `/scan`, `/imu`, `/odom`, EKF `/odom/filtered`가 한 번에 켜집니다. LIMO1(Jetson Nano)은 카메라를 끄는 게 좋습니다.
   - 패키지 설치는 컨테이너 안에서만, 코드는 `~/Documents` 안에만 둡니다.
2. 명령 토픽 확인: `ros2 topic list`에서 `/cmd_vel`(Twist)인지 `/limo/ack_cmd`(AckermannDrive)인지 봅니다.
   - `/cmd_vel`이면 주행할 때 `-p output:=twist`, `/limo/ack_cmd`면 기본값 그대로.
3. 토픽 확인: `ros2 topic list` → `/scan`(또는 다른 이름), `/odom`, `/tf`, `/limo/ack_cmd`
   - 라이다 토픽 이름이 `/scan`이 아니면 `mapper_params_*.yaml`의 `scan_topic`과 주행 옵션 `-p scan_topic:=이름`을 바꿉니다.
4. TF 확인: `ros2 run tf2_ros tf2_echo odom base_link` (나오면 정상), `ros2 run tf2_ros tf2_echo base_link <라이다 프레임>`
   - 라이다 프레임이 base_link와 연결돼 있지 않으면 슬램이 안 됩니다. 정적 TF를 추가해야 합니다.
5. 명령 방향 확인 (바퀴를 띄우거나 넓은 곳에서, 주변을 비우고):
   ```bash
   ros2 topic pub --once /limo/ack_cmd ackermann_msgs/msg/AckermannDrive "{speed: 0.1, steering_angle: 0.2}"
   ```
   앞으로 가고 **왼쪽**으로 꺾이면 정상(조향각 + = 왼쪽). 오른쪽이면 `steering_angle` 부호를 반대로 해야 합니다. 안 움직이면 단위나 모드를 확인합니다.

## 매핑 테스트 (Q1)

```bash
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=<이 폴더>/mapper_params_online_async.yaml
python3 <이 폴더>/build_raceline_real.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard        # 천천히 한 바퀴 돌아 출발점 근처로 돌아오기
```
- 10 m 이상 달린 뒤 출발점 1 m 안으로 들어오거나, 2 m 안을 스쳐 지나가거나, 2 m 안에서 3초 이상 멈추면 한 바퀴로 판정합니다. 한 바퀴를 넘게 돌았으면 첫 한 바퀴만 씁니다.
- `완료 [...]`가 나오면 `q1_raceline_real.csv`(경로)와 `maps/q1_map.posegraph/.data`(지도)가 이 폴더에 생깁니다.
- 지도가 찌그러지지 않았는지 `q1_raceline_real.png`로 확인합니다. (파란 선 = 중앙선, 빨간 선 = 최종 경로)
- 리모에는 최적화 도구(Raceline-Optimization)가 없을 가능성이 높아서 중앙선이 저장됩니다. 노트북 도커에서 같은 지도로 최적 라인을 만들 수도 있습니다.

## 로컬라이제이션 테스트 (Q2)

`mapper_params_localization.yaml`에서 두 줄을 실제 값으로 바꿉니다.
- `map_file_name`: 지도 저장 로그에 나온 경로(확장자 없이). 예: `/home/wego/Documents/team6/limo_team6/real/maps/q1_map` (LIMO1 컨테이너는 `/home/agilex/Documents/...`)
- `map_start_pose`: 지도를 만들기 시작한 자리. bringup 직후 그 자리에서 매핑을 시작했다면 `[0.0, 0.0, 0.0]`. **로컬라이제이션도 같은 자리, 같은 방향에서 bringup 후 시작해야 합니다.**

```bash
ros2 launch slam_toolbox localization_launch.py slam_params_file:=<이 폴더>/mapper_params_localization.yaml
```
RViz에서 로봇 위치가 지도 위 실제 위치와 맞는지 확인합니다. 로봇을 손으로 조금 옮겨 봐도 위치가 따라와야 합니다.

## 주행

```bash
python3 <이 폴더>/raceline_pursuit_real.py                              # 기본 v_max 0.4 m/s
python3 <이 폴더>/raceline_pursuit_real.py --ros-args -p v_max:=0.25    # 더 천천히
```
- 처음에는 장애물 없이 낮은 속도로, 주변을 비우고 시작합니다.
- 라이다 데이터가 0.5 s 이상 끊기면 멈춥니다. 시작 전에 라이다가 안 들어오면 `라이다 수신 없음 → 정지 대기`가 나옵니다.
- Ctrl+C로 멈추면 정지 명령(속도 0)을 내보냅니다.

## 아직 확인되지 않은 것 (실물 테스트 필요)
- 라이다 토픽 이름과 프레임, base_link와의 TF
- `steering_angle`의 단위(rad 가정)와 부호
- 리모 odom 품질 (바퀴 오도메트리 + IMU). 매핑이 찌그러지면 속도를 더 낮춥니다.
- 실물 최고 속도와 가감속, 코너 속도 (`v_max`, `a_lat_max`는 보수적으로 잡은 첫 값)
