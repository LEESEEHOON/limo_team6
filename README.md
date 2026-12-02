# limo_team6

팀6 실물 LIMO 레이싱 코드. **실습 때는 [`실습_순서.md`](실습_순서.md) 하나만 보면 된다.**

```
실습_순서.md                       실습·시험 순서, 막혔을 때, 수동 실행
real/
  team6.sh                         LIMO1(도커) 한 줄 실행: map / drive / race / loc / teleop / check / stop
  launch/team6.launch.py           한 번에 켜기 (LIMO2 PRO는 ros2 launch 로 직접)
  build_raceline_real.py           매핑하며 한 바퀴 → 레이싱 라인(q1_raceline_real.csv) + 벽 지도 + 지도 저장
  raceline_pursuit_real.py         자율주행 (레이싱 라인 + 장애물 회피/추월)
  mapper_params_online_async.yaml  SLAM 매핑 설정
  mapper_params_localization.yaml  SLAM 위치추정 설정 (loc 모드)
  mapping.rviz                     노트북 RViz 설정 (선택)
```

시뮬, 최적화 도구, 예전 기록은 git 기록(이 커밋 전)에 남아 있다.
