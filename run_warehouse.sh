#!/usr/bin/env bash
set -e

cd /MRTP/Autonomous-Warehouse-Search-Robot

source /MRTP/MRTP/install/setup.bash
source install/local_setup.bash

export PYTHONPATH="/.venv/lib/python3.12/site-packages:${PYTHONPATH:-}"

python3 -c "
import numpy
import cv2
from cv_bridge import CvBridge
from ultralytics import YOLO
print('NumPy:', numpy.__version__)
print('OpenCV:', cv2.__version__)
print('YOLO dependencies ready')
"

exec ros2 launch search warehouse_search.launch.xml