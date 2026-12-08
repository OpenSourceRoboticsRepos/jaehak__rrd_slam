#!/bin/bash
# Build lsd_slam_viewer (messages) and lsd_slam_core (RRD-SLAM) with rosbuild/rosmake.
set -e
source /opt/ros/indigo/setup.bash
export ROS_PACKAGE_PATH=${RRD_WS}/rrd_slam:${ROS_PACKAGE_PATH}
export ROS_PARALLEL_JOBS=-j3
export ROS_HOME=${ROS_HOME:-/root/.ros}
cd ${RRD_WS}/rrd_slam
# rospack (rosbuild) needs a rosdep view that knows the system keys of the
# catkin dependencies (e.g. 'python'); today's rosdistro master dropped trusty,
# so pin rosdep to a rosdistro snapshot of 2017-12-30.
RD=https://raw.githubusercontent.com/ros/rosdistro/d9fe431f240073534574870d84239aca2257999e
mkdir -p /etc/ros/rosdep/sources.list.d
rm -f /etc/ros/rosdep/sources.list.d/*.list
cat > /etc/ros/rosdep/sources.list.d/20-default.list <<EOL
yaml ${RD}/rosdep/base.yaml
yaml ${RD}/rosdep/python.yaml
yaml ${RD}/rosdep/ruby.yaml
EOL
export ROSDISTRO_INDEX_URL=${RD}/index.yaml
rosdep update
# Patches (inside the image only):
# 1) newer dynamic_reconfigure rejects quotes in parameter descriptions
sed -i "s/what's/what is/g; s/'s / /g" lsd_slam_viewer/cfg/*.cfg lsd_slam_core/cfg/*.cfg
# 2) dump the estimated camToWorld of every tracked frame at the end of a run
for p in docker/patches/*.patch; do git apply -v -p1 "$p"; done
rosmake --threads=1 lsd_slam_viewer lsd_slam_core
ls -la lsd_slam_core/bin
