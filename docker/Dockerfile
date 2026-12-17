# holybro_vio (branch jetson_jazzy) on ROS 2 Humble, on an x86 computer with an NVIDIA GPU: builds the repository and
# replays recorded runs off the Jetson (OpenVINS, LET-VINS on the GPU, px4_offboard_tests, the uXRCE-DDS agent).
# The Jetson runs Jazzy natively (JetPack 7.2); this image stays on Humble, which the same sources build on.
# The image holds only dependencies. The repository is mounted (compose.yaml) at ~/holybro_vio and set up inside with
# setup_workspace.py, as on the Jetson: sources check ceres onnxruntime agent build (README "Docker").
#
# Nothing in it is built for the computer it's built or run on: no CUDA is compiled (no nvcc), and the workspace is
# compiled later, inside the container, with generic flags. Fixed versions, the ones the branch was built and
# replayed with: CUDA 12.8, cuDNN 9.28.1.4 and ONNX Runtime 1.22.0 (x64 GPU release; no TensorRT libraries, so
# letvins.let_device cuda or cpu here). Ubuntu's OpenCV 4.5 (setup.yaml's apt list). Ceres 2.1 is built inside, by the
# ceres step, as on the Jetson. The base image and the apt packages of the base's and ROS's repositories come in their
# newest version at build time: ROS's repository keeps no older ones.
#
# Build context: the repository (compose.yaml), of which only setup.yaml is sent (Dockerfile.dockerignore).

# The base by its tag: the newest Humble desktop at build time (OSRF rebuilds the tag). Docker reuses a base it
# already has: build --pull fetches the newest.
FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# To fetch and build: the agent step's superbuild downloads Fast-DDS, sources clones the submodules
RUN apt-get update && apt-get install -y --no-install-recommends \
        git wget ca-certificates build-essential cmake pkg-config python3-yaml \
    && rm -rf /var/lib/apt/lists/*

# CUDA 12.8 runtime libraries + cuDNN 9 for ONNX Runtime's CUDA provider (no nvcc: nothing here compiles CUDA),
# at fixed versions (NVIDIA's repository keeps them). 12.8: the first CUDA with Blackwell GPUs (RTX 50xx); older GPUs
# run it too. The host needs the NVIDIA Container Toolkit and a driver for CUDA 12.8 (570 or newer)
RUN wget -q https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2204/x86_64/cuda-keyring_1.1-1_all.deb \
 && dpkg -i cuda-keyring_1.1-1_all.deb && rm cuda-keyring_1.1-1_all.deb \
 && apt-get update && apt-get install -y --no-install-recommends \
        cuda-cudart-12-8=12.8.90-1 libcublas-12-8=12.8.5.5-1 libcufft-12-8=11.3.3.83-1 \
        libcurand-12-8=10.3.9.90-1 cuda-nvrtc-12-8=12.8.93-1 \
        libcudnn9-cuda-12=9.28.1.4-1 \
    && rm -rf /var/lib/apt/lists/*

# ONNX Runtime GPU (CUDA 12), Microsoft's x64 release (the Jetson builds 1.29.1 from source for CUDA 13: setup.yaml
# onnxruntime.tag; let_vins builds against both). let_vins links it; ~/onnxruntime below points here, so setup.yaml's
# onnxruntime.root finds it and the onnxruntime step has nothing to do.
ARG ORT_VERSION=1.22.0
ARG ORT_NAME=onnxruntime-linux-x64-gpu-${ORT_VERSION}
RUN wget -q https://github.com/microsoft/onnxruntime/releases/download/v${ORT_VERSION}/${ORT_NAME}.tgz \
 && tar -xzf ${ORT_NAME}.tgz -C /opt \
 && ln -s /opt/${ORT_NAME} /opt/onnxruntime \
 && rm ${ORT_NAME}.tgz

# Every apt package setup.yaml lists (check stops if one is missing), read from setup.yaml itself so the two can't
# differ; its {distro} is the base's ROS_DISTRO (humble). Late, so editing setup.yaml rebuilds only this layer and the
# small ones after it.
COPY setup.yaml /tmp/setup.yaml
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
        $(python3 -c "import os, yaml; print(' '.join(p.replace('{distro}', os.environ['ROS_DISTRO']) \
                      for p in yaml.safe_load(open('/tmp/setup.yaml'))['apt']))") \
    && rm -rf /var/lib/apt/lists/* /tmp/setup.yaml

# The home the container runs in (compose.yaml: --user of the host, a volume over it): ~/holybro_vio is the mounted
# repository, ~/onnxruntime the image's ONNX Runtime; the ceres and agent steps install into ~/ceres and
# ~/microxrcedds_agent. 1777: any
# user can write here. The volume is filled from this folder when it is first created.
RUN mkdir -p /home/holybro/holybro_vio \
 && ln -s /opt/onnxruntime /home/holybro/onnxruntime \
 && printf '%s\n' 'source /opt/ros/humble/setup.bash' \
        '[ -f ~/holybro_vio/ros2_ws/install/setup.bash ] && source ~/holybro_vio/ros2_ws/install/setup.bash' \
        > /home/holybro/.bashrc \
 && chmod 1777 /home/holybro

ENV HOME=/home/holybro \
    PATH=/usr/local/cuda-12.8/bin:${PATH} \
    LD_LIBRARY_PATH=/opt/onnxruntime/lib:/usr/local/cuda-12.8/lib64 \
    NVIDIA_VISIBLE_DEVICES=all \
    NVIDIA_DRIVER_CAPABILITIES=all

WORKDIR /home/holybro/holybro_vio
CMD ["bash"]
