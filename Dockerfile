# RRD-SLAM (ICRA 2017, "RRD-SLAM: Radial-distorted rolling-shutter direct SLAM")
# ROS Indigo (rosbuild) / Ubuntu 14.04 / OpenCV 2.4.8 / Ceres 1.11 / g2o, CPU only, headless.
#
# Build:  docker build --progress=plain -t osrr/jaehak__rrd_slam:demo .
# Run:    docker run --rm --cpus=3 --name osrr_rrdslam -e ROS_MASTER_PORT=11719 \
#             -v $PWD/out:/output osrr/jaehak__rrd_slam:demo
#
# The default command (docker/run_demo.bash) generates a small synthetic Radial-RS sequence
# (rolling shutter + FOV fisheye distortion, ray-traced textured room, known GT poses/depth),
# runs RRD-SLAM (_methodRollingShutter:=1) and RSD-SLAM (_methodRollingShutter:=0) on it,
# evaluates the trajectories against ground truth and prints "[demo] RESULT: PASS|FAIL".
# Env vars: NFRAMES (default 12), METHODS (default "1 0 lsd": RRD, RSD, global-shutter LSD-SLAM).

FROM ros:indigo-perception

ENV DEBIAN_FRONTEND=noninteractive

# Indigo is EOL: the base image already points at snapshots.ros.org/indigo/final.
RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-indigo-libg2o ros-indigo-dynamic-reconfigure ros-indigo-cv-bridge \
        libsuitesparse-dev libgoogle-glog-dev libgflags-dev libatlas-base-dev libeigen3-dev \
        libqglviewer-dev freeglut3-dev libx11-dev cmake build-essential \
        python-numpy python-opencv git curl ca-certificates time \
    && rm -rf /var/lib/apt/lists/*

# Ceres 1.11.0 (contemporary with the code; trusty only ships 1.8)
RUN mkdir -p /opt/src && cd /opt/src \
    && curl -fsSL -o ceres.tar.gz https://github.com/ceres-solver/ceres-solver/archive/refs/tags/1.11.0.tar.gz \
    && tar xzf ceres.tar.gz && mkdir ceres-solver-1.11.0/build && cd ceres-solver-1.11.0/build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_SHARED_LIBS=ON \
    && make -j3 && make install && ldconfig && cd / && rm -rf /opt/src

# headless X server for the OpenCV debug windows of dataset_gt
RUN apt-get update && apt-get install -y --no-install-recommends xvfb \
    && rm -rf /var/lib/apt/lists/*

# rosbuild workspace
ENV RRD_WS=/root/rosbuild_ws ROS_HOME=/root/.ros
COPY . ${RRD_WS}/rrd_slam
RUN /bin/bash ${RRD_WS}/rrd_slam/docker/build_rrd.bash

ENV ROS_MASTER_PORT=11719 NFRAMES=12 METHODS="1 0 lsd"
CMD ["/bin/bash", "/root/rosbuild_ws/rrd_slam/docker/run_demo.bash"]
