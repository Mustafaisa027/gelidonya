#!/usr/bin/env bash

set -eo pipefail

export HOME=/home/gelidonya_2
export USER=gelidonya_2
export LOGNAME=gelidonya_2

export ROS_DOMAIN_ID=0
export PYTHONUNBUFFERED=1

export ROS_LOG_DIR=/home/gelidonya_2/.ros/log/task1
mkdir -p "$ROS_LOG_DIR"

source /opt/ros/humble/setup.bash
source /home/gelidonya_2/gelidonya/gelidonya_ws/install/setup.bash

SERIAL_PORT="/dev/serial/by-id/usb-FTDI_FT232R_USB_UART_A50285BI-if00-port0"

echo "Task 1 startup script started."
echo "User: $(whoami)"
echo "HOME: $HOME"
echo "ROS_DISTRO: ${ROS_DISTRO:-unknown}"
echo "ROS_DOMAIN_ID: ${ROS_DOMAIN_ID:-unknown}"
echo "Workspace prefix:"
ros2 pkg prefix gelidonya_bringup || true

echo "Waiting for CUAV serial port: $SERIAL_PORT"

while [ ! -e "$SERIAL_PORT" ]; do
    sleep 1
done

echo "CUAV serial port found."
echo "Starting Task 1 launch."

exec /opt/ros/humble/bin/ros2 launch \
    gelidonya_bringup \
    njord_task1_current_baseline.launch.py
