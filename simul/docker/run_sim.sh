#!/bin/bash
docker rm -f limo_gazebo_humble 2>/dev/null
xhost +local:root
docker run -it \
  --name limo_gazebo_humble \
  --net=host \
  --ipc=host \
  --privileged \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -e DISPLAY=$DISPLAY \
  -v /dev/dri:/dev/dri \
  -v ~/Documents/ws_limo_humble:/home/seehoon/Documents/ws_limo_humble \
  -w /home/seehoon/Documents/ws_limo_humble \
  yspark98/limo:gazebo_humble \
  bash -c "./sim.sh; exec bash"
