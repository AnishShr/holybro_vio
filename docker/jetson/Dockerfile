# ROS 2 Humble (Ubuntu 22.04) for the Jetson Orin on JetPack 7.2.2 (Ubuntu 24.04 on the Jetson itself): ROS, Ceres,
# OpenCV and the other libraries holybro_vio builds with. No CUDA, cuDNN or TensorRT in here: the Jetson's own
# (JetPack's) are mounted at run time, read only, at the paths they have on the Jetson (compose.override.yaml, which
# jetson_humble.py mounts writes); the GPU driver comes in with the NVIDIA runtime (compose.yaml). So nothing that
# needs CUDA is built into the image: ONNX Runtime and the workspace are built in the container, against JetPack's.
# Only the files of Ubuntu are 22.04 in here; the kernel is the Jetson's.

# OSRF's Humble base (arm64 on the Jetson: the tag is multi-platform), by its tag: the newest at build time
FROM ros:humble-ros-base

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# holybro_vio's dependencies on Humble (the repository's setup.yaml apt list: keep the two in step): Ubuntu's Ceres 2.0
# and OpenCV 4.5 (the OpenCV cv_bridge is built against), Eigen, glog, Boost, the ROS packages; what builds: compilers,
# cmake, git, pip; and what librealsense and realsense2_camera build with (below): libusb, libudev, diagnostic_updater.
# No ros-humble-realsense2-camera: ROS's librealsense uses the kernel's drivers, and JetPack's kernel has no HID
# sensor drivers (CONFIG_HID_SENSOR_HUB is not set), so the D435i's IMU never shows up with it
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git python3-pip tmux pkg-config libusb-1.0-0-dev libudev-dev \
        python3-colcon-common-extensions python3-yaml python3-numpy python3-opencv python3-serial \
        python3-matplotlib python3-tk \
        libceres-dev libgoogle-glog-dev libeigen3-dev libopencv-dev \
        libboost-system-dev libboost-filesystem-dev libboost-thread-dev libboost-date-time-dev \
        ros-humble-cv-bridge ros-humble-image-transport ros-humble-message-filters ros-humble-tf2-ros \
        ros-humble-tf2-geometry-msgs ros-humble-visualization-msgs ros-humble-rosidl-default-generators \
        ros-humble-diagnostic-updater ros-humble-rosbag2 ros-humble-gps-msgs ros-humble-teleop-twist-keyboard \
 && rm -rf /var/lib/apt/lists/*

# librealsense with its RSUSB backend: it reads the camera over USB with libusb (images and IMU), not through the
# kernel's video and HID drivers. Its tools (rs-enumerate-devices, ...) without the graphical ones; no CUDA (none in
# the image at build time). Into /usr/local. The version: compose.yaml's build args
ARG LIBREALSENSE_VERSION
RUN test -n "${LIBREALSENSE_VERSION}" \
 && git clone --depth 1 --branch "${LIBREALSENSE_VERSION}" https://github.com/IntelRealSense/librealsense.git \
        /tmp/librealsense \
 && cmake -S /tmp/librealsense -B /tmp/librealsense/build -DCMAKE_BUILD_TYPE=Release -DFORCE_RSUSB_BACKEND=ON \
        -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF -DBUILD_TOOLS=ON -DBUILD_WITH_CUDA=OFF \
        -DBUILD_UNIT_TESTS=OFF -DBUILD_PYTHON_BINDINGS=OFF -DCHECK_FOR_UPDATES=OFF \
 && cmake --build /tmp/librealsense/build -j"$(nproc)" \
 && cmake --install /tmp/librealsense/build \
 && ldconfig && rm -rf /tmp/librealsense

# realsense2_camera (realsense-ros) against that librealsense, in its own workspace /opt/realsense_ws that the shells
# source on top of Humble (holybro_vio's workspace then builds on top of it)
ARG REALSENSE_ROS_VERSION
RUN test -n "${REALSENSE_ROS_VERSION}" \
 && mkdir -p /opt/realsense_ws/src \
 && git clone --depth 1 --branch "${REALSENSE_ROS_VERSION}" https://github.com/IntelRealSense/realsense-ros.git \
        /opt/realsense_ws/src/realsense-ros \
 && source /opt/ros/humble/setup.bash && cd /opt/realsense_ws \
 && colcon build --packages-up-to realsense2_camera --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
 && rm -rf build log

# CMake 3.28 or newer for holybro_vio's ONNX Runtime build (setup.yaml onnxruntime.cmake): Kitware's release, in
# /opt/cmake, not on PATH (colcon and the rest keep Ubuntu's 3.22). Its version: compose.yaml's build args
ARG CMAKE_VERSION
RUN test -n "${CMAKE_VERSION}" \
 && { command -v curl >/dev/null || { apt-get update && apt-get install -y --no-install-recommends curl \
      && rm -rf /var/lib/apt/lists/*; }; } \
 && curl -fsSL -o /tmp/cmake.tar.gz "https://github.com/Kitware/CMake/releases/download/v${CMAKE_VERSION}/cmake-${CMAKE_VERSION}-linux-$(uname -m).tar.gz" \
 && mkdir -p /opt/cmake && tar -xzf /tmp/cmake.tar.gz -C /opt/cmake --strip-components 1 && rm /tmp/cmake.tar.gz \
 && /opt/cmake/bin/cmake --version | head -1

# The home the container runs in: the volume jetson_humble_home (compose.yaml), which starts as a copy of this
# folder (compose run --user: the Jetson's user; 1777 so any user can write); the repository is mounted in it. Every
# interactive shell gets Humble and realsense2_camera from /etc/bash.bashrc
RUN mkdir -p /home/jetson && chmod 1777 /home/jetson \
 && echo 'source /opt/realsense_ws/install/setup.bash' >> /etc/bash.bashrc

# The GPU for the NVIDIA runtime; JetPack's CUDA (/usr/local/cuda) once mounted; trtexec lands in /usr/bin (TensorRT
# 11) or /usr/src/tensorrt/bin (TensorRT 10).
# cuDNN and TensorRT's libraries land in /usr/lib/aarch64-linux-gnu, where the loader looks anyway
ENV NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=compute,utility \
    PATH=/usr/local/cuda/bin:/usr/src/tensorrt/bin:${PATH} \
    LD_LIBRARY_PATH=/usr/local/cuda/lib64 \
    HOME=/home/jetson

WORKDIR /home/jetson
CMD ["bash"]
