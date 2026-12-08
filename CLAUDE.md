# CLAUDE.md

## What this is

RRD-SLAM (Kim, Latif, Reid, ICRA 2017, "RRD-SLAM: Radial-distorted rolling-shutter direct SLAM"):
monocular direct semi-dense SLAM for images with both rolling-shutter and radial (FOV/fisheye)
distortion. It extends RSD-SLAM (Kim, Cadena, Reid, ICRA 2016), which itself is built on
LSD-SLAM (Engel et al.). Camera trajectory = B-spline (cubic, Ceres-optimised) with one pose per
image row; depth estimation searches along generalised epipolar curves.
Both programs live in the same binary:
`_methodRollingShutter:=1` -> RRD-SLAM (radial + rolling shutter), `:=0` -> RSD-SLAM.

## Layout

- `lsd_slam_core/` - rosbuild package (directory name `lsd_slam_core`, CMake project `rrd_slam_core`).
  - `src/main_on_images_rollingshutter_BN3.cpp` -> `bin/dataset_rollingshutter_BN3` (RRD/RSD on an image list)
  - `src/main_on_images_gt.cpp` -> `bin/dataset_gt` (global-shutter LSD-SLAM with GT-depth init)
  - `src/main_on_images.cpp` -> `bin/dataset` (plain LSD-SLAM, random init, waits for key presses)
  - `src/SlamSystemForRollingShutter.*`, `src/Tracking/SE3Tracker_BN3.cpp`, `WarpResidual_BN3.*`, `Spline.*`
    (rolling-shutter tracking), `src/DepthEstimation/DepthMapForRadialRolling.*` (radial-RS stereo),
    `DepthMapForRollingShutter.*` (RSD stereo), `src/util/Undistorter.cpp` (FOV model, `distortPoint`).
- `lsd_slam_viewer/` - LSD-SLAM viewer (only needed for its messages).
- No sample data, launch files or scripts are shipped; the paper's POV-Ray sequences are not public.

## Build (native)

rosbuild on ROS Indigo / Ubuntu 14.04, OpenCV 2.4.8, Ceres (1.11 works), g2o (`ros-indigo-libg2o`),
SuiteSparse, QGLViewer. `rosmake lsd_slam_viewer lsd_slam_core` with the repo in `ROS_PACKAGE_PATH`.
Gotchas: rospack needs a populated rosdep view (pin rosdistro to an old snapshot), and the
dynamic_reconfigure `.cfg` descriptions contain apostrophes that Indigo's generator rejects.
`-march=native` is hard-coded.

## Run

```
rosrun lsd_slam_core dataset_rollingshutter_BN3 _calib:=calib.cfg _files:=images.list \
    _depthFiles:=depth0.list _depthFormat:=0 _hz:=30 _segHz:=30 _methodRollingShutter:=1
```
- calib: LSD-SLAM FOV format (`fx/w fy/h cx/w cy/h omega`, `w h`, output line, `w h`).
- `_depthFiles`: text file of whitespace-separated z depths of frame 0 on the *distorted* input grid
  (optional; otherwise random init in `[minInitDepth,maxInitDepth]`). `_readoutTime` (ms) defaults to 1/hz.
- Output: only stdout (`[REF] LastFrameToWorld...`) and per-frame `*_undist.jpg`/depth screenshots in
  the CWD; no trajectory file (the replication patch adds one, see below).
- Very slow: the paper reports ~450 s/frame.

## Docker (replication)

- `Dockerfile` - `ros:indigo-perception` + Ceres 1.11.0 from source + rosbuild build via
  `docker/build_rrd.bash` (rosdep pinned to rosdistro@2017-12-30, cfg apostrophes stripped,
  `docker/patches/01-dump-poses.patch` applied inside the image to write `poses_est.txt`
  (frameID + 3x4 Sim3 camToWorld) at the end of `dataset_rollingshutter_BN3` and `dataset_gt`;
  path from `$RRD_POSES_OUT`).
- `docker/make_synth.py` - ray-traced synthetic Radial-RS sequence (textured box room, FOV
  camera omega=1.0, 320x240, rolling shutter with readout = frame time, GT poses/depth).
- `docker/run_demo.bash` - default CMD: generate data, run RRD (1) and RSD (0) [and `lsd`],
  evaluate with `docker/eval_traj.py` (SE3/Sim3-aligned trans/rot RMSE), print `[demo] RESULT`.

```
docker build --progress=plain -t osrr/jaehak__rrd_slam:demo .
docker run --rm --cpus=3 --name osrr_rrdslam -e ROS_MASTER_PORT=11719 -v $PWD/out:/output osrr/jaehak__rrd_slam:demo
```
