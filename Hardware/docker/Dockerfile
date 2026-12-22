FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=jazzy

RUN apt-get update && apt-get install -y --no-install-recommends \
        python3-pip \
        python3-opencv \
        python3-numpy \
        python3-smbus2 \
        python3-lgpio \
        python3-gpiozero \
        python3-pyqt5 \
        python3-yaml \
        python3-serial \
        i2c-tools \
        git \
        nano \
        curl \
        iputils-ping \
        ros-jazzy-cv-bridge \
        ros-jazzy-tf2-ros \
        ros-jazzy-robot-localization \
    && rm -rf /var/lib/apt/lists/*

RUN pip3 install --no-cache-dir --break-system-packages \
    'gpiod>=2.2.2,<3' \
    adafruit-blinka \
    adafruit-circuitpython-vl53l0x

RUN echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc && \
    echo 'source /opt/ros/jazzy/setup.bash' > /etc/profile.d/ros2.sh && \
    echo '[ -f /home/autonomus/autonomous_ws/install/setup.bash ] && source /home/autonomus/autonomous_ws/install/setup.bash' >> /root/.bashrc

WORKDIR /home/autonomus
CMD ["/bin/bash"]
