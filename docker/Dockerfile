# 팀6 LIMO 대회용 도커 이미지 (LIMO2 PRO, ROS 2 Humble)
#   만들기 (리모에서, 와이파이 필요, 처음 한 번):  t6build   (= ./real/team6.sh build)
#   bringup(wego 드라이버·라이다)은 리모 본체에서, 우리 프로그램(위치추정·주행·조향 측정)은 이 이미지 안에서 돈다.
#   start 는 리모의 ~/Documents/team6 를 연결해서 쓴다(최신 코드·조교님 지도·조향 보정값).
#   아래 COPY 는 이미지 하나만으로도 돌 수 있게 넣어 둔 사본 (제출용, 실행방법.md 참고).
FROM ros:humble-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-numpy python3-yaml python3-scipy \
        ros-humble-ackermann-msgs ros-humble-tf2-ros ros-humble-nav-msgs \
        ros-humble-sensor-msgs ros-humble-geometry-msgs ros-humble-std-msgs \
    && rm -rf /var/lib/apt/lists/*

COPY real /opt/team6/limo_team6/real
ENV ROS_DOMAIN_ID=6 \
    ROS_LOCALHOST_ONLY=0 \
    HOME=/tmp
WORKDIR /opt/team6/limo_team6/real
CMD ["bash"]
