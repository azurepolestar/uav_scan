#!/bin/bash
source install/setup.bash

gnome-terminal -t "BAG" -x bash -c "ros2 bag play ./rosbags/W4;exec bash;"
sleep 2
gnome-terminal -t "VINS" -x bash -c "ros2 run vins vins_node ./src/VINS-Fusion-ROS2/config/ACM0/realsense_stereo_imu_config.yaml;exec bash;"
sleep 2
gnome-terminal -t "lv2" -x bash -c "ros2 run lv2 lv2_node;exec bash;"

