#!/usr/bin/env bash
set -e

source /opt/ros/humble/setup.bash
source ~/qnx-3d-hmi-cluster/ros2_ws/install/setup.bash

pkill -9 -f "drone_mavlink_node|drone_camera_node|drone_tof_node|tello_vision_node|drone_vision_node|drone_follow_node|rqt_image_view" 2>/dev/null || true
sleep 1

nohup ros2 run sdv_control drone_mavlink_node > /tmp/drone_mav.log 2>&1 &
nohup ros2 run sdv_control drone_camera_node > /tmp/drone_cam.log 2>&1 &
PYTHONUNBUFFERED=1 nohup ros2 run sdv_control drone_tof_node > /tmp/drone_tof.log 2>&1 &

cd ~/qnx-3d-hmi-cluster/ros2_ws
PYTHONUNBUFFERED=1 nohup ros2 run sdv_control tello_vision_node --ros-args \
  -r __node:=drone_vision_node \
  -r /tello/image_raw:=/drone/camera/image_raw \
  -r /tello/vision/debug_image:=/drone/vision/debug_image \
  -r /tello/vision/target_vel:=/drone/vision/target_vel \
  -r /tello/vision/risk_level:=/drone/vision/risk_level \
  -r /tello/vision/status:=/drone/vision/status \
  > /tmp/drone_vision.log 2>&1 &

PYTHONUNBUFFERED=1 nohup ros2 run sdv_control drone_follow_node > /tmp/drone_follow.log 2>&1 &
sleep 4

if [[ "${1:-}" != "--no-gui" ]]; then
  rm -f ~/.config/ros.org/rqt_gui.ini
  DISP=$(ps aux | grep -oP 'Xorg\s+\K:\d+' | head -n 1)
  DISP=${DISP:-:0}
  AUTH_FILE=$(ps aux | grep -oP '(?<=-auth )\S+' | head -n 1)
  if [ -n "$AUTH_FILE" ] && [ -f "$AUTH_FILE" ]; then
    sudo cp "$AUTH_FILE" /home/ubuntu/.Xauthority 2>/dev/null || true
    sudo chown ubuntu:ubuntu /home/ubuntu/.Xauthority 2>/dev/null || true
  fi
  export DISPLAY="$DISP" XAUTHORITY=/home/ubuntu/.Xauthority
  nohup ros2 run rqt_image_view rqt_image_view /drone/vision/debug_image > /tmp/rqt_cam.log 2>&1 &
  nohup ros2 run rqt_image_view rqt_image_view /drone/tof/debug_image > /tmp/rqt_tof.log 2>&1 &
  sleep 1
fi

ros2 run sdv_control drone_teleop_node
