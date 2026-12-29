#!/bin/bash
source install/setup.bash
screen -dmS rviz bash -c "ros2 launch vins visualization_rviz.launch.xml"
sleep 1
cd ./src/detection/
screen -dmS dl bash -c "python3 detection.py"
cd ../../
