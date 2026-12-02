#!/bin/bash
# run a listen-only tool with the SAME ROS network settings as the robot's terminals (since 2026-11-28)
# usage: rosenv.sh python3 TOOL.py ARGS...
source /opt/ros/jazzy/setup.bash; source ~/vesc_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file:///home/roshan/vesc_ws/cyclone_lo.xml
unset ROS_DOMAIN_ID ROS_AUTOMATIC_DISCOVERY_RANGE
exec "$@"
