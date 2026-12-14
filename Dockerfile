# Exploration with Global Consistency (Zhang, Zhou, Wang, Shen - ICRA 2022) - replication image.
# "Exploration with Global Consistency Using Real-Time Re-integration and Active Loop Closure"
# ROS 1 Melodic (upstream-tested Ubuntu 18.04) + CUDA 11.8 for the GPU depth renderer (local_sensing).
#
# Build (from the repo root; at most 3 parallel compile jobs):
#   docker build --progress=plain -t osrr/yzhangec__exploration-with-global-consistency:demo .
# Run the headless README Quick Start (random-forest scene, drifting odometry, mock loop closure,
# exploration triggered through /exploration_node/exploration_start):
#   docker run --rm --gpus all --cpus=3 --name osrr_egc -e ROS_DOMAIN_ID=72 \
#       osrr/yzhangec__exploration-with-global-consistency:demo
# Options: -e TIMEOUT=600 (s of exploration), -e DEMO_OUT=<dir> (logs, trajectories; default: a temp dir),
#          -e REINTEGRATION=0 (ablation: loop closures still detected, map not re-integrated)
# The CUDA renderer is built for sm_86 (RTX 30xx) and sm_75 plus PTX; set CUDA_ARCH at build time
# (e.g. --build-arg CUDA_ARCH="-gencode arch=compute_61,code=sm_61") for other cards.
FROM osrf/ros:melodic-desktop-full

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# ROS apt key of the base image has expired; refresh it, then the NVIDIA CUDA repo for Ubuntu 18.04
RUN apt-key adv --keyserver hkp://keyserver.ubuntu.com:80 --recv-keys F42ED6FBAB17C654 \
    && apt-get update && apt-get install -y --no-install-recommends wget gnupg2 ca-certificates \
    && wget -qO /tmp/cuda-keyring.deb \
       https://developer.download.nvidia.com/compute/cuda/repos/ubuntu1804/x86_64/cuda-keyring_1.0-1_all.deb \
    && dpkg -i /tmp/cuda-keyring.deb && rm /tmp/cuda-keyring.deb \
    && apt-get update && apt-get install -y --no-install-recommends \
        cuda-nvcc-11-8 cuda-cudart-dev-11-8 \
        libarmadillo-dev libdw-dev ros-melodic-nlopt python-numpy python-scipy \
    && rm -rf /var/lib/apt/lists/*
ENV PATH=/usr/local/cuda-11.8/bin:${PATH} \
    LD_LIBRARY_PATH=/usr/local/cuda-11.8/lib64 \
    NVIDIA_DRIVER_CAPABILITIES=compute,utility

COPY exploration_planner /catkin_ws/src/egc/exploration_planner
COPY uav_simulator /catkin_ws/src/egc/uav_simulator

# local_sensing hard-codes "-gencode arch=compute_75,code=sm_75" (README: edit it for your card);
# replace it in the image copy only.
ARG CUDA_ARCH="-gencode arch=compute_86,code=sm_86;-gencode arch=compute_75,code=sm_75;-gencode arch=compute_86,code=compute_86"
RUN sed -i "s|-gencode arch=compute_75,code=sm_75;|${CUDA_ARCH};|" \
        /catkin_ws/src/egc/uav_simulator/local_sensing/CMakeLists.txt \
    && grep -n "gencode arch" /catkin_ws/src/egc/uav_simulator/local_sensing/CMakeLists.txt | grep -v "#"

RUN source /opt/ros/melodic/setup.bash && cd /catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j3 -l3

COPY docker /opt/demo
# The LKH TSP solver writes its problem files into $(find lkh_tsp_solver)/resource at run time
RUN useradd -m -s /bin/bash demo && chown -R demo:demo /catkin_ws/src
USER demo
ENV ROS_DOMAIN_ID=72
CMD ["/opt/demo/run_demo.sh"]
