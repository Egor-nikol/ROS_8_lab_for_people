FROM ghcr.io/shad-ros2/tasks@sha256:604b85d31cfa14366b7f4c81a6cd08110b37cfe4f3c9804f7dd14be3860b929d

USER root

RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    ros-jazzy-ros-gz \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-gz-ros2-control \
    ros-jazzy-robot-state-publisher \
    ros-jazzy-joint-state-publisher-gui \
    ros-jazzy-rviz2 ros-jazzy-xacro \
    ros-jazzy-tf2-ros ros-jazzy-tf2-tools \
    ros-jazzy-ament-cmake-pytest \
    python3-colcon-common-extensions python3-rosdep \
    python3-pytest python3-numpy \
    xvfb x11vnc novnc websockify openbox \
    x11-utils mesa-utils libegl1-mesa-dev \
    && mkdir -p /opt/course \
    && dpkg-query -W > /opt/course/day07-packages.txt \
    && rm -rf /var/lib/apt/lists/*

COPY docker/desktop.sh /usr/local/bin/course-desktop
RUN chmod +x /usr/local/bin/course-desktop

USER 1000:1000
WORKDIR /workspace
CMD ["/usr/local/bin/course-desktop"]
