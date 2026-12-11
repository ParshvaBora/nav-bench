# ROS 2 Lyrical (LTS, Ubuntu 26.04) + Nav2 + Gazebo Jetty, headless.
# Works on arm64 (Apple Silicon) and amd64.
FROM ros:lyrical-ros-base

# Optional faster Ubuntu mirror, e.g. on an arm64 Mac in India:
#   docker build --build-arg UBUNTU_MIRROR=http://in.ports.ubuntu.com/ubuntu-ports .
ARG UBUNTU_MIRROR=""
RUN if [ -n "$UBUNTU_MIRROR" ]; then \
      sed -i -E "s#http://(archive|security|ports)\.ubuntu\.com/ubuntu(-ports)?/?#${UBUNTU_MIRROR}/#g" \
        /etc/apt/sources.list.d/ubuntu.sources && grep URIs /etc/apt/sources.list.d/ubuntu.sources; \
    fi

ENV DEBIAN_FRONTEND=noninteractive \
    ROS_DISTRO=lyrical \
    RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
    PYTHONUNBUFFERED=1

# Split into layers so a slow or interrupted download keeps the finished part cached.
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-lyrical-navigation2 ros-lyrical-nav2-bringup \
    && rm -rf /var/lib/apt/lists/*
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-lyrical-foxglove-bridge \
      python3-pandas python3-matplotlib python3-pytest python3-psutil python3-flake8 \
      python3-colcon-common-extensions \
    && rm -rf /var/lib/apt/lists/*
# RViz for the on-screen demo (docker compose up demo-gui) and ffmpeg for the showcase videos;
# neither is used by the headless benchmark.
RUN apt-get update && apt-get install -y --no-install-recommends ros-lyrical-rviz2 ffmpeg \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY src/ /ws/src/
RUN . /opt/ros/lyrical/setup.sh && \
    colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release

COPY scripts/ /ws/scripts/
COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh /ws/scripts/*.sh
ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
