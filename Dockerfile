FROM ros:humble-ros-base-jammy
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && DEBIAN_FRONTEND=noninteractive apt-get install -y --no-install-recommends \
    build-essential cmake libeigen3-dev libsimdjson-dev qtbase5-dev libopencv-dev pybind11-dev \
    python3-colcon-common-extensions python3-dev python3-numpy python3-opencv \
    python3-pyqt5 python3-pytest python3-serial python3-yaml \
    ros-humble-ament-cmake-pytest ros-humble-ament-cmake-python \
    ros-humble-ament-copyright ros-humble-ament-flake8 ros-humble-ament-pep257 \
    ros-humble-cv-bridge ros-humble-message-filters ros-humble-pybind11-vendor \
    ros-humble-ros2launch ros-humble-visualization-msgs \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
COPY src/ src/
COPY scripts/ scripts/
COPY tools/ tools/
RUN ./scripts/build.sh
ENTRYPOINT ["/ws/scripts/entrypoint.sh"]
CMD ["./scripts/test.sh"]
