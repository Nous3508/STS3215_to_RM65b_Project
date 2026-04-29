#!/usr/bin/env bash
set -euo pipefail

WS_SETUP="$HOME/rm_sim_ws/install/setup.bash"
ROS_SETUP="/opt/ros/humble/setup.bash"
PORT="/dev/serial/by-id/usb-1a86_USB_Serial-if00-port0"

# 1) RM65 display (robot_state_publisher + maybe RViz)
gnome-terminal --title="RM65 display" -- bash -lc "
  source '$ROS_SETUP';
  source '$WS_SETUP';
  ros2 launch rm_description rm_65_display.launch.py;
  exec bash
"

sleep 2

# 2) Serial reader (NOTE: no newgrp here; you should re-login to make dialout permanent)
gnome-terminal --title="Serial STS reader" -- bash -lc "
  source '$ROS_SETUP';
  python3 '$(pwd)/serial_sts_jointstate_node.py' --port '$PORT';
  exec bash
"

sleep 1

# 3) Bridge to /joint_states
gnome-terminal --title="Hand -> RM joint_states bridge" -- bash -lc "
  source '$ROS_SETUP';
  source '$WS_SETUP';
  python3 '$(pwd)/hand_to_rm_jointstates_node.py';
  exec bash
"

sleep 1

# 4) RViz (optional: if display launch already starts RViz, you can remove this)
gnome-terminal --title="RViz2" -- bash -lc "
  source '$ROS_SETUP';
  source '$WS_SETUP';
  rviz2;
  exec bash
"