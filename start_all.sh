#!/usr/bin/env bash
set -e
source /opt/ros/humble/setup.bash
source ~/Apps/hvdc_inspection_app/ros2_ws/install/setup.bash

# Start bringup
gnome-terminal -- bash -lc "source /opt/ros/humble/setup.bash; source ~/Apps/hvdc_inspection_app/ros2_ws/install/setup.bash; ros2 launch hvdc_bringup bringup.launch.py; exec bash" || true
# Start signaling
gnome-terminal -- bash -lc "source /opt/ros/humble/setup.bash; source ~/Apps/hvdc_inspection_app/ros2_ws/install/setup.bash; ros2 run hvdc_webrtc_gateway signaling_server; exec bash" || true
# Start gateway
gnome-terminal -- bash -lc "source /opt/ros/humble/setup.bash; source ~/Apps/hvdc_inspection_app/ros2_ws/install/setup.bash; ros2 run hvdc_webrtc_gateway webrtc_gateway --ros-args -p signaling_url:=http://127.0.0.1:8081/ws; exec bash" || true
