#!/bin/bash
source install/setup.bash

ros2 run vins vins_node ./src/VINS-Fusion-ROS2/config/ACM0/realsense_stereo_imu_config.yaml

