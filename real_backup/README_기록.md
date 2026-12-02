# limo_team6

팀6 실물 LIMO 레이싱 코드.

**앞으로는 `real/` 하나만 쓴다 → [`real/README_launch.md`](real/README_launch.md) (한 줄 실행), 자세한 순서는 [`real/실습_순서.md`](real/실습_순서.md).**

```
real/                       ← 지금 쓰는 것 (가윤님 통합본: 한 줄 실행)
  team6.sh                  LIMO1(도커): ./team6.sh map / teleop / drive / race / loc / check / stop
  launch/team6.launch.py    LIMO2 PRO: ros2 launch .../team6.launch.py mode:=map|drive|race|loc
  README_launch.md          한 줄 실행 설명
  실습_순서.md              실습·시험 순서, 막혔을 때, 수동 실행
  build_raceline_real.py    매핑하며 한 바퀴 → 레이싱 라인 + 벽 지도
  raceline_pursuit_real.py  자율주행 (레이싱 라인 + 장애물 회피·추월)
  mapper_params_*.yaml      SLAM 설정 (매핑 / 위치추정)
  mapping.rviz              노트북 RViz (선택)
real_backup/                ← 예전 방식(터미널 여러 개로 따로 켜기) 그대로 보관 + 기능 설명 README_real.md
리모_실습_명령어.txt        ← 12/02까지 손으로 친 명령어 (기록용, 이 폴더)
```

시뮬, 레이싱 라인 최적화 도구, 11/25 기록, 문제해결 문서는 git 기록(커밋 `8132f72` 이전)에 남아 있다.

---

## 실습 기록

### 11/25 (LIMO2 PRO)
- 구동 → 매핑 → 레이싱 라인 → 자율주행 성공. v_max 1.0에서 랩타임 43.5 s → **31.2 s**.
- 그때 올린 속도 값은 주행 코드 기본값에 넣음.

### 12/02 (LIMO1, 도커)

**한 것**
- 우리 컨테이너 `limo_humble_team6` 안에서 bringup(`wego teleop_launch.py`) → SLAM → 레이싱 라인 기록 → 키보드로 한 바퀴(32 m).
- 리모컨이 연결되지 않아 매핑은 `teleop_twist_keyboard`로 함.

**알게 된 것 (LIMO1 ≠ PRO)**
| 항목 | LIMO1 | 대응 |
| --- | --- | --- |
| 주행 명령 토픽 | `/cmd_vel` (`/limo/ack_cmd` 없음) | 주행 코드에 `-p output:=twist` (`team6.sh`가 자동) |
| 패키지 | `slam_toolbox`만 있고 `ackermann_msgs`, EKF용 `libgeographic19`·`ros-humble-geographic-msgs` 없음 | 컨테이너 안에서 `apt install` (`team6.sh`가 자동) |
| `/limo_status` | `limo_basic_ws` source 안 하면 메시지 타입 에러 | `source /home/agilex/Documents/limo_basic_ws/install/setup.bash` (cd 필요 없음) |
| 키보드 조종 | `/cmd_vel`을 들어서 키보드로 매핑 가능 | 회전 속도 `e`/`c`, 앞+회전 `u`/`o` |

**막힌 것**
- `build_raceline_real.py`가 "한 바퀴 완료" 뒤 지도(`/map`)를 7분 동안 한 번도 못 받음 → Ctrl+C → `기록이 부족해요 (32.0 m, 지도 없음)` → 레이싱 라인 파일이 안 생겨서 자율주행 못 함.
- 원인: 이미지에 EKF용 패키지가 빠져 EKF가 죽음 → odom TF가 없어 SLAM이 지도를 제대로 못 냄 (가윤님 정리, `real/실습_순서.md` 7번).
- 해결: 가윤님 통합본 `team6.sh`가 패키지를 알아서 설치하고 bringup부터 한 번에 켬. 다음 실습은 `./team6.sh check`로 EKF·odom TF 먼저 확인.

**다음에**
1. `cd ~/Documents/team6/limo_team6 && git pull` → `cd real`
2. `./team6.sh check` → EKF, odom TF 확인
3. `./team6.sh map` + 다른 터미널 `./team6.sh teleop` → 한 바퀴 → `완료` 확인
4. `./team6.sh drive` (v_max 0.5) → 괜찮으면 `v_max:=0.8`, `1.0`
5. 조교님께 여쭤볼 것: 후진 허용, 대회 전 매핑 시간, 출발 자리 고정 여부
