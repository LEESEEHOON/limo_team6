# 시뮬 기록 (Gazebo, Q1·Q2)

시뮬 시험(Q1·Q2) 때 쓰던 코드와 파일을 **기록용으로 그대로** 모아 둔 폴더다.
`scripts/`의 두 파일은 `ws_limo_humble/src/limo_ros2/limo_slam/scripts/` 원본과 같은 파일이다(마지막 수정 10/21, 내용 그대로 복사).
실물 리모용 코드는 이 폴더가 아니라 `../real/`에 있다.

## 폴더 구성

| 폴더 | 내용 |
| --- | --- |
| `scripts/` | 시뮬 주행 코드 `raceline_pursuit.py`, 매핑하며 레이싱 라인 만드는 `build_raceline.py` |
| `config/` | slam_toolbox 설정 (매핑 `mapper_params_online_async.yaml`, 위치추정 `mapper_params_localization.yaml`), RViz 설정, nav2 설정 |
| `raceline/` | 시뮬에서 만든 레이싱 라인 `q1_raceline.csv`와 그림 |
| `raceline_tool/Raceline-Optimization/` | 레이싱 라인 최적화 도구 (최소 곡률). 시험 때 쓰던 그대로 (`params/f110.ini`, `main_globaltraj_f110.py` 수정본 포함) |
| `docker/` | 시뮬 컨테이너 만들기·실행 스크립트 (`docker.sh`, `run_sim.sh`, `sim.sh`, `teleop.sh`, `auto_start.sh`) |
| `launch/` | `sim.launch.py` |
| `worlds/` | 시뮬 맵: `ifac_roboracer`(장애물 없음), `ifac_roboracer_obstacles_1`, `ifac_roboracer_obstacles_3`, 연습용 `practice3_q1/q2` |
| `commands/` | 시험 대비 명령어 메모 (`Q1Q2_명령어.txt`, `Q1_대비_연습.txt`) |
| `tools/` | 시뮬 테스트 도구 (위치 기록 `pose_rec.py`, 장애물 간격 `min_gap.py`, 오프라인 시뮬, 그래프, 연습 트랙 생성, 자동 실행 스크립트, 예전 버전 `*_old`, `raceline_pursuit_narrowtry.py`) |
| `real_test/` | 실물용 코드(`../real/`)를 시뮬에서 검증할 때 쓴 스크립트 (움직이는 상자 `mover.py`/`mover.sdf`, 간격 측정 `mg.py`/`mgmove.py`, 자동 비교 `rtest*.sh`) |

실행 로그, 주행 궤적 기록, 그림, 매핑 결과 지도, 최적화 실행 결과(`outputs/`)는 기록이라 넣지 않았다.

### 레이싱 라인 최적화 도구 쓰기
- `build_raceline.py`는 `limo_slam/raceline_tool/Raceline-Optimization`(원래 위치)에서 이 도구를 찾고,
  시뮬 컨테이너의 파이썬 환경 `/opt/raceline/venv/bin/python`으로 실행한다.
- 새 컴퓨터에서는 `raceline_tool/Raceline-Optimization`을 원래 위치에 두고,
  `python3 -m venv /opt/raceline/venv` 후 `/opt/raceline/venv/bin/pip install -r requirements.txt`로 환경을 만든다.
- 실물 리모에는 이 도구가 없어서 `real/build_raceline_real.py`는 중앙선으로 대체해 저장한다(정상).
  최적 라인이 필요하면 노트북에서 만들어 csv만 리모로 옮긴다.

## 시뮬 실행 (원래 쓰던 순서)

도커 컨테이너 `limo_gazebo_humble` 안, `ws_limo_humble` 폴더에서 터미널마다:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

**Q1 (매핑 → 레이싱 라인 → 주행)**

```bash
# 터미널 1: 시뮬
ros2 launch limo_car roboracer_sim.launch.py world:=src/limo_ros2/limo_car/worlds/roboracer/ifac_roboracer.world
# 터미널 2: SLAM 매핑
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=src/limo_ros2/limo_slam/config/mapper_params_online_async.yaml use_sim_time:=true
# 터미널 3: 경로 기록 + 레이싱 라인 생성
python3 src/limo_ros2/limo_slam/scripts/build_raceline.py
# 터미널 4: 키보드로 한 바퀴 ("완료" 뜨면 Ctrl+C) → 자율주행
ros2 run teleop_twist_keyboard teleop_twist_keyboard
python3 src/limo_ros2/limo_slam/scripts/raceline_pursuit.py
```

**Q2 (장애물 맵 주행)**: 터미널 1의 world만 `ifac_roboracer_obstacles_1.world`로 바꾸고, `build_raceline.py`는 실행하지 않는다(Q1 레이싱 라인을 덮어씀).

자세한 메모는 `commands/Q1Q2_명령어.txt`.

## 실물 코드 시뮬 검증 결과 (11/21, `real_test/rtest12.sh`)

실물용 `../real/raceline_pursuit_real.py`(TTC 켬)를 시뮬 v_max 1.0으로 맵마다 3판 돌린 결과.

| 맵 | 랩타임 | 비고 |
| --- | --- | --- |
| 장애물 1 | 49.0 / 49.7 / 49.1 s | 끼임 없음, 장애물과 간격 2.5~7.3 cm |
| 장애물 3 | 47.2 / 46.9 / 47.6 s | 끼임 없음, 장애물과 간격 5.4~5.9 cm |
| 움직이는 상자 (같은 방향, 급정거 후 후진) | 약 44.3 s | 모두 추월·회피, 간격 12~22 cm |

`real_test/` 스크립트는 컨테이너 안 `/tmp/rtest2`에서 돌리던 것이다(경로가 그 기준).
