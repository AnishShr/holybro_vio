# holybro_vio (branch jetson_x650) on ROS 2 Humble, on an x86 computer with an NVIDIA GPU: builds the repository and
# replays recorded runs off the Jetson (OpenVINS, LET-VINS on the GPU, px4_offboard_tests, the uXRCE-DDS agent).
# The image holds only dependencies. The repository is mounted (compose.yaml) at ~/holybro_vio and set up inside with
# setup_workspace.py, as on the Jetson: sources check onnxruntime agent build (JETSON_X650.md section 6).
#
# Derived from the vio_humble image the branch was first built and replayed in (the laptop's ~/vio_humble_docker,
# 2026-11-13): the same base, Ubuntu's OpenCV 4.5, CUDA 12.8 runtime, cuDNN 9 and ONNX Runtime 1.22.0 (x64 GPU
# release). Not taken over: its SuperVINS-only parts (zenoh bridge, evo, vrpn_mocap, Python ONNX Runtime) and its
# Ceres 2.1 from source: setup.yaml's apt list brings Ubuntu's Ceres 2.0, as on the Jetson.
#
# Build context: the repository (compose.yaml), of which only setup.yaml is sent (Dockerfile.dockerignore).
FROM osrf/ros:humble-desktop

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# To fetch and build: the agent step's superbuild downloads Fast-DDS, sources clones the submodules
RUN apt-get update && apt-get install -y --no-install-recommends \
        git wget ca-certificates build-essential cmake pkg-config python3-yaml \
    && rm -rf /var/lib/apt/lists/*

# CUDA 12.8 runtime libraries + cuDNN 9 for ONNX Runtime's CUDA provider (no nvcc: nothing here compiles CUDA).
# 12.8, as in vio_humble: the laptop's RTX 5060 (Blackwell) needs it; older GPUs run it too (an NVIDIA driver for
# CUDA 12 on the host).
RUN wget -q https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2204/x86_64/cuda-keyring_1.1-1_all.deb \
 && dpkg -i cuda-keyring_1.1-1_all.deb && rm cuda-keyring_1.1-1_all.deb \
 && apt-get update && apt-get install -y --no-install-recommends \
        cuda-cudart-12-8 libcublas-12-8 libcufft-12-8 libcurand-12-8 cuda-nvrtc-12-8 \
        libcudnn9-cuda-12 \
    && rm -rf /var/lib/apt/lists/*

# ONNX Runtime GPU (CUDA 12), Microsoft's x64 release: the version the Jetson builds from source (setup.yaml
# onnxruntime.tag). let_vins links it; ~/onnxruntime below points here, so setup.yaml's onnxruntime.root finds it
# and the onnxruntime step has nothing to do.
ARG ORT_VERSION=1.22.0
ARG ORT_NAME=onnxruntime-linux-x64-gpu-${ORT_VERSION}
RUN wget -q https://github.com/microsoft/onnxruntime/releases/download/v${ORT_VERSION}/${ORT_NAME}.tgz \
 && tar -xzf ${ORT_NAME}.tgz -C /opt \
 && ln -s /opt/${ORT_NAME} /opt/onnxruntime \
 && rm ${ORT_NAME}.tgz

# Every apt package setup.yaml lists (check stops if one is missing), read from setup.yaml itself so the two can't
# differ. Late, so editing setup.yaml rebuilds only this layer and the small ones after it.
COPY setup.yaml /tmp/setup.yaml
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
        $(python3 -c "import yaml; print(' '.join(yaml.safe_load(open('/tmp/setup.yaml'))['apt']))") \
    && rm -rf /var/lib/apt/lists/* /tmp/setup.yaml

# The home the container runs in (compose.yaml: --user of the host, a volume over it): ~/holybro_vio is the mounted
# repository, ~/onnxruntime the image's ONNX Runtime; the agent step installs into ~/microxrcedds_agent. 1777: any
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
