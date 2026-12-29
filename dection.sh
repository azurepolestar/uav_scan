#!/bin/bash
source install/setup.bash
cd ./src/detection/
screen -dmS dl bash -c "python3 detection.py"
cd ../../
