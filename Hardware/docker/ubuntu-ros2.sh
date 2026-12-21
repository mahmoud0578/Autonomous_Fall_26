#!/usr/bin/env bash
set -e

CONTAINER_NAME="ubuntu_ros2"
IMAGE_NAME="ubuntu24-ros2-jazzy:latest"

# Allow local GUI apps (RViz2, rqt) to render on the Pi's display
if command -v xhost >/dev/null 2>&1 && [ -n "$DISPLAY" ]; then
    xhost +local:root >/dev/null 2>&1 || true
fi

if ! docker ps -a --format '{{.Names}}' | grep -qx "$CONTAINER_NAME"; then
    docker run -d \
        --name "$CONTAINER_NAME" \
        --hostname ubuntu-pi5 \
        --restart unless-stopped \
        --privileged \
        --net=host \
        --ipc=host \
        -e DISPLAY="${DISPLAY:-:0}" \
        -e QT_X11_NO_MITSHM=1 \
        -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" \
        -v /dev:/dev \
        -v /sys:/sys \
        -v /tmp/.X11-unix:/tmp/.X11-unix \
        -v /home/autonomus:/home/autonomus \
        "$IMAGE_NAME" \
        sleep infinity >/dev/null
elif ! docker ps --format '{{.Names}}' | grep -qx "$CONTAINER_NAME"; then
    docker start "$CONTAINER_NAME" >/dev/null
fi

if [ $# -gt 0 ]; then
    exec docker exec -it "$CONTAINER_NAME" bash -lc "source /opt/ros/jazzy/setup.bash && $*"
else
    exec docker exec -it "$CONTAINER_NAME" bash
fi
