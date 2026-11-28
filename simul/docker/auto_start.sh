#!/bin/bash
if [ ! -f /tmp/sim_started ]; then
    touch /tmp/sim_started
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    ./sim.sh
fi
