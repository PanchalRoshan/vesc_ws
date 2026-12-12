#!/bin/bash
# run a listen-only tool with the SAME ROS network settings as the robot's terminals (since 2026-11-28)
# usage: rosenv.sh python3 TOOL.py ARGS...
source /opt/ros/jazzy/setup.bash; source ~/vesc_ws/install/setup.bash
# 2026-12-11: robot runs Fast DDS on domain 27 (was Cyclone) - same settings as the NUC/laptop .bashrc
unset RMW_IMPLEMENTATION CYCLONEDDS_URI ROS_AUTOMATIC_DISCOVERY_RANGE
export ROS_DOMAIN_ID=27 FASTRTPS_DEFAULT_PROFILES_FILE=$HOME/vesc_ws/src/sabby_robby_hardware/ros2_vesc_drv/config/fastdds_large_shm.xml
export ROS_STATIC_PEERS=$(grep -oP '^export ROS_STATIC_PEERS=\K\S+' ~/.bashrc)   # NUC: laptop IP, laptop: NUC IP
exec "$@"
