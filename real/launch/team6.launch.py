"""팀6 실물 LIMO 한 번에 켜기.

  ros2 launch <limo_team6>/real/launch/team6.launch.py mode:=<모드> [인자:=값 ...]

모드
  map    bringup + SLAM(매핑) + build_raceline_real.py        → 한 바퀴 돌면 레이싱 라인/지도 저장 (Q1 앞부분)
  drive  raceline_pursuit_real.py 만                          → map 을 켜 둔 채 다른 터미널에서 (Q1 주행)
  race   bringup + SLAM(매핑) + raceline_pursuit_real.py      → 새로 켜서 바로 주행 (Q2). 매핑 때 출발한 자리·방향에 두고 시작
  loc    bringup + SLAM(위치추정, maps/q1_map) + 주행          → race 와 같지만 저장한 지도를 씀. 역시 같은 자리·방향에서 시작
  given  bringup + 위치추정(localizer.py, 조교님 지도 → given_map.py 로 만든 maps/q1_grid.npz) → start 기본 (시험)
  slam   bringup + SLAM(매핑)만                               → start 에서 '저장된 맵으로 주행'을 고를 때 (경로 기록 안 함, 주행은 drive 로)

인자 (기본값)
  bringup:=true     false 면 wego teleop_launch.py 를 안 띄움 (이미 누가 띄웠을 때)
  output:=both      both → /limo/ack_cmd 와 /cmd_vel 둘 다 (리모마다 듣는 토픽이 달라서 기본), ackermann / twist 는 한쪽만
  v_max:=1.0        주행 최고 속도 [m/s] (12/09 요청으로 1.0. 12/07 실차에서 잘 된 값은 0.4)
  laps:=1           주행 바퀴 수 (0 = 계속)
  extra:=""         주행 코드에 더 넘길 값, 예: extra:="-p v_avoid:=0.6 -p steer_fast:=false"
  slam_delay:=8.0   bringup 뒤 SLAM 을 켜기까지 기다리는 시간 [s] (EKF/odom TF 가 뜰 시간)
  relay:=true       output 이 twist 가 아니면 키보드 teleop(/cmd_vel) → /limo/ack_cmd 변환을 같이 켬
  rviz:=false       true 면 RViz(real/mapping.rviz)도 켬. 리모에 화면이 있어야 함 (LIMO1 컨테이너는 안 됨)

같이 켜지는 보조 프로그램 (map/race/loc): scan_fix.py (라이다 점 개수 고정 → /scan_fixed, SLAM 이 이걸 봄),
  cmd_vel_to_ack.py (PRO 만)

끄기: Ctrl+C 한 번 → 이 launch 로 켠 것이 모두 꺼짐. 주행 코드는 꺼질 때 정지 명령을 보냄.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

REAL = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # .../limo_team6/real
MODES = ('map', 'drive', 'race', 'loc', 'slam', 'given')


def _float_str(s):
    """'1' → '1.0' (주행 코드는 실수형 파라미터라 정수를 넣으면 에러)."""
    float(s)
    return s if ('.' in s or 'e' in s.lower()) else s + '.0'


def _setup(context):
    g = lambda k: LaunchConfiguration(k).perform(context)
    mode = g('mode')
    if mode not in MODES:
        raise RuntimeError(f"mode:={mode} 는 없음. {', '.join(MODES)} 중 하나")
    bringup = g('bringup').lower() == 'true' and mode != 'drive'
    t0 = float(g('slam_delay')) if bringup else 0.0
    acts = [LogInfo(msg=f'[team6] mode={mode} bringup={bringup} output={g("output")} v_max={g("v_max")} (코드 폴더 {REAL})')]

    # 1) bringup: 라이다, 바퀴, IMU, EKF(odom TF), 카메라
    if bringup:
        # cwd 고정: 홈 폴더에 'wego' 폴더가 있으면 ros2 launch 가 그걸 파일 경로로 착각해서 실패함 (12/04 PRO)
        acts.append(ExecuteProcess(cmd=['ros2', 'launch', 'wego', 'teleop_launch.py'], cwd=REAL, output='screen'))

    # 1-1) 보조 프로그램 (12/02 PRO 에서 필요했던 것)
    if mode != 'drive':
        # 라이다 점 개수 고정 (/scan → /scan_fixed). 없으면 248/249 개수 차이로 SLAM 이 스캔을 버려서 지도가 안 생김
        acts.append(ExecuteProcess(cmd=['python3', '-u', os.path.join(REAL, 'scan_fix.py')], output='screen'))
        # 키보드 teleop(/cmd_vel) → /limo/ack_cmd. PRO(ackermann) 에서만. LIMO1 은 /cmd_vel 을 바로 들음
        if g('output') != 'twist' and g('relay').lower() == 'true':
            acts.append(ExecuteProcess(cmd=['python3', '-u', os.path.join(REAL, 'cmd_vel_to_ack.py')], output='screen'))

    # 2) SLAM (스캔은 /scan_fixed 를 봄)
    fixed = {'scan_topic': '/scan_fixed'}
    if mode in ('map', 'race', 'slam'):
        slam = Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
                    output='screen', parameters=[os.path.join(REAL, 'mapper_params_online_async.yaml'), fixed])
    elif mode == 'loc':
        slam = Node(package='slam_toolbox', executable='localization_slam_toolbox_node', name='slam_toolbox',
                    output='screen',
                    parameters=[os.path.join(REAL, 'mapper_params_localization.yaml'), fixed,
                                {'map_file_name': os.path.join(REAL, 'maps', 'q1_map')}])   # 리모마다 다른 경로 자동
    elif mode == 'given':
        slam = ExecuteProcess(   # SLAM 대신 우리 위치추정 (map→odom TF, /map)
            cmd=['python3', '-u', os.path.join(REAL, 'localizer.py')], cwd=REAL, output='screen')
    else:
        slam = None
    if slam is not None:
        acts.append(TimerAction(period=t0 + 1.0, actions=[slam]))

    # 2-1) RViz (화면이 있을 때만 뜸: PRO 화면 / team6.sh 가 DISPLAY 를 잡아 줌)
    if g('rviz').lower() == 'true' and mode != 'drive':
        cfg = os.path.join(REAL, 'mapping.rviz')                                        # Fixed Frame map, /map + /scan
        if not os.path.exists(cfg):
            cfg = os.path.join(os.path.dirname(REAL), 'simul', 'config', 'mapping.rviz')
        acts.append(TimerAction(period=t0 + 3.0, actions=[
            Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                 arguments=['-d', cfg] if os.path.exists(cfg) else [])]))

    # 3) 매핑 기록 또는 주행
    if mode == 'map':
        acts.append(TimerAction(period=t0 + 5.0, actions=[
            ExecuteProcess(cmd=['python3', '-u', os.path.join(REAL, 'build_raceline_real.py')],
                           cwd=REAL, output='screen')]))
    elif mode not in ('slam', 'given'):
        cmd = ['python3', '-u', os.path.join(REAL, 'raceline_pursuit_real.py'), '--ros-args',
               '-p', f'output:={g("output")}',
               '-p', f'v_max:={_float_str(g("v_max"))}',
               '-p', f'laps:={int(g("laps"))}'] + g('extra').split()
        delay = 0.0 if mode == 'drive' else t0 + 8.0      # SLAM 이 map 프레임을 낼 시간
        acts.append(TimerAction(period=delay, actions=[ExecuteProcess(cmd=cmd, cwd=REAL, output='screen')]))
    return acts


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='map', description=' | '.join(MODES)),
        DeclareLaunchArgument('bringup', default_value='true'),
        DeclareLaunchArgument('output', default_value='both', description='both | ackermann | twist'),
        DeclareLaunchArgument('v_max', default_value='1.0'),
        DeclareLaunchArgument('laps', default_value='1'),
        DeclareLaunchArgument('extra', default_value=''),
        DeclareLaunchArgument('slam_delay', default_value='8.0'),
        DeclareLaunchArgument('relay', default_value='true', description='PRO 에서 teleop → ack_cmd 변환'),
        DeclareLaunchArgument('rviz', default_value='false', description='true 면 RViz 도 켬 (화면이 있어야 함)'),
        OpaqueFunction(function=_setup),
    ])
