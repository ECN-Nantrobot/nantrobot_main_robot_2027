FROM ros:jazzy-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
    clangd \
    git \
    python3-colcon-common-extensions \
    python3-rosdep \
    ros-jazzy-foxglove-bridge \
    ros-jazzy-rosbag2-storage-mcap \
    sudo

RUN if [ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]; then rosdep init; fi

RUN useradd -m -s /bin/bash nantrobot \
    && echo 'nantrobot ALL=(ALL) NOPASSWD:ALL' > /etc/sudoers.d/nantrobot \
    && chmod 0440 /etc/sudoers.d/nantrobot

RUN echo 'source /opt/ros/jazzy/setup.bash' >> /etc/bash.bashrc \
    && echo 'if [ -f /nantrobot_ws/install/setup.bash ]; then source /nantrobot_ws/install/setup.bash; fi' >> /etc/bash.bashrc
