---
venue: ICRA
year: 2017
repo: jaehak__rrd_slam
url: https://github.com/jaehak/rrd_slam
commit: a35760c
paper: "RRD-SLAM: Radial-distorted rolling-shutter direct SLAM"
languages: C++ (LSD-SLAM based, rosbuild), Python (cfg)
ros: ROS 1 Indigo (rosbuild)
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/build_rrd.bash, docker/patches/01-dump-poses.patch, docker/patches/02-log-rs-frame-poses.patch, docker/make_synth.py, docker/eval_traj.py, docker/run_demo.bash
base_image: ros:indigo-perception
gpu_required: "no"
data: "synthetic (docker/make_synth.py: ray-traced textured room, FOV fisheye omega=1.0, rolling shutter, 320x240, GT poses + GT depth of frame 0); the paper's POV-Ray sequences are not public"
demo: "generate a 12-frame Radial-RS sequence, run RRD-SLAM (_methodRollingShutter:=1), RSD-SLAM (:=0) and global-shutter LSD-SLAM (dataset_gt), all with GT depth init, and compare trajectories with GT"
run_command: docker build --progress=plain -t osrr/jaehak__rrd_slam:demo . && docker run --rm --cpus=3 --name osrr_rrdslam -e ROS_MASTER_PORT=11719 -v $PWD/out:/output osrr/jaehak__rrd_slam:demo
result: partial
result_detail: "builds on ROS Indigo and RRD/RSD/LSD all run headless on a 12-frame synthetic Radial-RS sequence (GT depth init); anchored trans/rot RMSE RRD 23.9 cm/6.5 deg, RSD 24.7 cm/7.0 deg, global-shutter LSD 25.9 cm/4.5 deg over a 71-78 cm path: RRD only marginally better and far from the paper's 5.34 cm/0.47 deg; ~115 s/frame; paper data not public"
fixes: "Ceres 1.11.0 built from source (trusty ships 1.8); rosdep pinned to a rosdistro snapshot of 2017-12-30 so rospack accepts the catkin deps (empty rosdep view / missing 'python' key); apostrophes removed from dynamic_reconfigure .cfg descriptions; patches to dump frame poses (no trajectory output upstream); finalize() never returns -> demo stops the process 30 s after the pose dump; output camera of the calib chosen inside the distorted image (else Spline 'u should be in [0..1]' exit)"
image_size: 1.95 GB
build_minutes: 8
work_minutes: 170
date: "2026-12-09"
---

## Summary

RRD-SLAM (radial-distorted rolling-shutter direct SLAM, built on RSD-SLAM and LSD-SLAM) was containerised on `ros:indigo-perception` (Ubuntu 14.04, OpenCV 2.4.8, rosbuild) with Ceres 1.11.0 built from source. The upstream C++ code compiles **without source changes**. Only build-environment fixes were needed: a pinned rosdep snapshot and apostrophes removed from the dynamic_reconfigure `.cfg` files.

The repository has no data, launch files, run instructions or trajectory output. The authors' project page (cs.adelaide.edu.au/~jaehak/rrd_slam) returns 404, and the paper's POV-Ray sequences are not public. I therefore wrote a synthetic Radial-RS generator (`docker/make_synth.py`): a ray-traced textured room, FOV fisheye model (omega=1.0), 320x240, rolling shutter with readout equal to the frame time, and GT poses and depth. Two small patches log the estimated frame poses.

On a 12-frame sequence (a fast loop: about 7 cm and 2.6 deg per frame), all three methods ran to the end:
- RRD-SLAM (`_methodRollingShutter:=1`)
- RSD-SLAM (`:=0`)
- global-shutter LSD-SLAM (`dataset_gt`)

All three start from the GT depth of frame 0, as in the paper's Figs. 5-7. RRD-SLAM was only marginally better than RSD-SLAM and LSD-SLAM in translation and worse than LSD-SLAM in rotation. All errors are far above the paper's Table I (RRD-SLAM 5.34 cm / 0.4698 deg). The paper's main quantitative claim could not be checked on its own data and was not reproduced on the substitute data. Result: **partial**.

## Repository

- `lsd_slam_core/` (rosbuild package, CMake project `rrd_slam_core`). It builds `dataset_rollingshutter_BN3` (RRD/RSD on an image list), `dataset_gt` (LSD-SLAM with GT-depth init), `dataset`, `dataset_undistort` and `live_slam`.
- `lsd_slam_viewer/` is the LSD-SLAM viewer; it is only needed for its messages.
- README: 6 lines. It says `_methodRollingShutter:=0` gives RSD-SLAM and `:=1` gives RRD-SLAM, and it points to the LSD-SLAM docs and `INSTALL_Ubuntu.txt`. That file only explains how to point CMake to a self-built OpenCV 2.4.8.
- Parameters are read from private ROS params: `_calib`, `_files`, `_depthFiles`, `_hz`, `_segHz` (mandatory, undocumented), `_readoutTime`, `_depthFormat`, `_methodRollingShutter`, and others.
- Single commit `a35760c` (2017).

## Steps

1. **Paper.** IEEE Xplore is closed. The accepted version came from the Adelaide DSpace REST API (`digital.library.adelaide.edu.au/server/api/core/bitstreams/db0ac02d-.../content`); the old drmc.library host no longer resolves. The only number in the paper is Table I: RRD-SLAM vs ORB-SLAM on the synthetic Radial-RS sequence, translation RMSE 5.34 vs 94.85 cm and rotation 0.4698 vs 8.9811 deg. RSD-SLAM and LSD-SLAM are compared only qualitatively (Figs. 5-7). The real GoPro sequence is shown only qualitatively (Fig. 8). The paper also reports "about 450 sec per frame".
2. **Base image.** I chose `ros:indigo-perception` because it is rosbuild-era, has OpenCV 2.4.8 (what INSTALL_Ubuntu asks for) and `ros-indigo-libg2o`. Trusty only ships Ceres 1.8, so Ceres 1.11.0 is built from the GitHub tag (`-j3`).
3. **rosmake error 1:** `rospack deps-manifests lsd_slam_viewer: the rosdep view is empty`. `rosdep update` against today's rosdistro then failed with `cv_bridge depends on non-existent package 'python'`, because trusty keys have been dropped. Fix: rosdep sources pinned to rosdistro commit `d9fe431` (2017-12-30), plus `ROSDISTRO_INDEX_URL`.
4. **rosmake error 2:** `Exception: quotes not allowed in description string "log10 of threshold on point's variance..."`. This is the known LSD-SLAM issue with Indigo's dynamic_reconfigure. Fix: `sed` removes `'s` and `what's` from the `.cfg` files inside the image.
5. **Build OK.** `lsd_slam_core` compiled in about 80 s (rosmake, `-j3`); only warnings. The 2018 failure (`Frame.cpp.o Error 1`) did not occur. `-march=native` is hard-coded, so the image is tied to the host CPU family.
6. **No output.** The programs write no trajectory file. Patch `01-dump-poses.patch` dumps `getAllPoses()` before `finalize()`. In the rolling-shutter system that list only contains frame 0, because `keyFrameGraph->addFrame` is commented out upstream. Patch `02-log-rs-frame-poses.patch` therefore prints `[OSRR] POSE id camToWorld` when a frame leaves the tracking window, next to the existing `publishTrackedFrame` call.
7. **finalize() never returns** in RRD, RSD and LSD runs; the process sits idle. `run_demo.bash` waits for the pose dump, then gives `finalize()` 30 s and stops the process. `dataset_gt` with `_hz:=0` (blocking mode) also deadlocked after frame 5 on the 12-frame sequence. With `_hz:=30` it runs. The demo also stops it after 120 s without output.
8. **First run crashed:** `Error: u should be real numbers in [0 .. 1].` and `exit(1)` in `Spline.h`. My first calibration had an output camera (`fx=130`) that saw beyond the distorted input. The rolling-shutter time of such pixels falls outside the frame. Fix: output camera `fx=fy=200`, fully inside the input. There is no check or message about this upstream.
9. **Evaluation** (`docker/eval_traj.py`). Both trajectories are anchored at frame 0 (identity in both; metric scale from the GT depth) and compared with no fitting. Positions are also compared after a Sim(3) Umeyama fit. GT is evaluated both at row-0 time and at mid-row time. A first version used SE(3) Umeyama including rotation; on short, almost straight paths that alignment is ill-conditioned (23 deg of spurious rotation error), so I replaced it with the anchored evaluation.
10. **Synthetic data.** A slow trajectory (4.4 cm and 1.3 deg per frame) gave global-shutter LSD-SLAM 0.4 cm error over 4 frames: almost no rolling-shutter effect. I doubled the speed (loop period 1 s) for the final runs.

## Result

Final demo run (default command, 12 frames, `--cpus=3`; host load average 3.3 at start and 6-10 during the run, other replications in parallel; 44.8 min wall in total):

```
[demo] RRD exit=124 wall=1400 s
[eval] RRD(row0) anchored at frame 0: frames=11 trans RMSE=23.92 cm (max 33.91) rot RMSE=6.478 deg (max 18.748)
[eval] RRD(row0) sim3-aligned positions: trans RMSE=8.47 cm scale=2.286
[eval] RRD(row0) GT path length over matched frames = 71.3 cm
[demo] RSD exit=124 wall=897 s
[eval] RSD(row0) anchored at frame 0: frames=11 trans RMSE=24.73 cm (max 36.76) rot RMSE=6.963 deg (max 20.725)
[eval] RSD(row0) sim3-aligned positions: trans RMSE=9.25 cm scale=2.589
[demo] RRD-SLAM: 11/12 frames, trans RMSE 23.92 cm, rot RMSE 6.478 deg
[demo] RESULT: FAIL
```

Global-shutter LSD-SLAM, rerun alone after the `_hz:=30` fix (`METHODS=lsd`, same deterministic data):

```
[eval] LSD(row0) anchored at frame 0: frames=12 trans RMSE=25.91 cm (max 40.85) rot RMSE=4.506 deg (max 7.079)
[eval] LSD(row0) sim3-aligned positions: trans RMSE=10.44 cm scale=0.856
```

| method (GT depth init, 12 frames, 320x240) | anchored trans RMSE | anchored rot RMSE | Sim3 trans RMSE | Sim3 scale | s/frame |
|---|---|---|---|---|---|
| RRD-SLAM (`:=1`) | 23.9 cm | 6.48 deg | 8.5 cm | 2.29 | ~115 |
| RSD-SLAM (`:=0`, Radial-RS-Undist) | 24.7 cm | 6.96 deg | 9.3 cm | 2.59 | ~77 |
| LSD-SLAM (global shutter) | 25.9 cm | 4.51 deg | 10.4 cm | 0.86 | <1 |
| Paper Table I, RRD-SLAM (own POV-Ray data) | 5.34 cm | 0.4698 deg | - | - | ~450 |

What the runs show:
- The ranking RRD < RSD < LSD in translation agrees with the paper's qualitative story, but the margins are small (3-8 %).
- RRD's rotation error is worse than global-shutter LSD.
- The RRD/RSD estimates follow the shape of the GT loop. However, they are about 2.3-2.6x too short (Sim3 scale) and lag about one frame. The RRD trajectory is printed per frame in `out/run_RRD/poses_est.txt`.

Possible causes, none resolved within the time box:
- My synthetic data or time convention differs from the authors' (row timing, depth per row pose).
- The frame pose taken from `thisToParent_raw` (set from `referenceToFrame` of the window) is not the spline pose at the frame's first row.
- Different `_segHz` / `_readoutTime` (undocumented), or the lower resolution.

The paper's sequences, which would settle this, are not available. `[demo] RESULT: FAIL` is the strict criterion I set (RRD < 5 cm / 2 deg). The pipeline itself runs end to end.

## Comparison with Try to Start It! (2018)

In "Try to Start It!" (Cervera, RA-L 2019, ref. [13]):
- `rrd_slam` was in the "partial documentation" group at the prerequisites stage (Fig. 5).
- Table I listed it as Ubuntu / C++ / OpenCV 2.4.8.
- Table V gave it as not yet working, with `[CMakeFiles/lsdslam.dir/src/DataStructures/Frame.cpp.o] Error 1`.

- **Still present:**
  - Partial documentation: no ROS distro named, no run example, no data, mandatory undocumented parameters (`_segHz`).
  - Dependence on the rosbuild / OpenCV 2.4 era: building on a modern system would mean porting.
- **Fixed / not reproduced:** the `Frame.cpp.o` compile error did not occur with `ros:indigo-perception` (OpenCV 2.4.8, Eigen 3.2.0, GCC 4.8) and Ceres 1.11. The upstream code compiles unchanged, so the 2018 failure was most likely the environment (e.g. OpenCV 3 / newer toolchain), not the code.
- **New since 2018:**
  - The author's page with the project information is gone (404).
  - rosdep for EOL Indigo has to be pinned to an old rosdistro snapshot, because today's rosdistro lacks trusty keys.
  - The dynamic_reconfigure apostrophe issue must be patched.
  - Running revealed more blockers: `finalize()` hangs, the GS `dataset_gt` deadlocks in blocking mode, there is no trajectory output (`addFrame` is commented out for RS frames), and a hard `exit(1)` occurs when the output camera exceeds the distorted image.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/jaehak__rrd_slam.git
cd jaehak__rrd_slam
docker build --progress=plain -t osrr/jaehak__rrd_slam:demo .
mkdir -p out
docker run --rm --cpus=3 --name osrr_rrdslam -e ROS_MASTER_PORT=11719 -v $PWD/out:/output osrr/jaehak__rrd_slam:demo
# options: -e NFRAMES=30 (one full loop), -e METHODS="1" (RRD only), "0" (RSD), "lsd" (global-shutter LSD-SLAM)
```

The run takes about 45 min on 3 cores (RRD ~2 min/frame, RSD ~1.3 min/frame). Outputs go to `out/`: `summary.txt`, and `run_*/poses_est.txt`, `log.txt`, `eval.txt` per method. The build takes about 8 min (Ceres ~4 min, rosmake ~1.5 min). The image is 1.95 GB.

## Limitations / notes

- **Data:** the paper's synthetic POV-Ray and GoPro sequences are not available. Results come from my own generator, whose texture, trajectory and row-timing conventions may differ from the authors'. TUM RS-VI was not used: it has no GT depth for the paper's GT-depth initialisation, and at ~2 min/frame only a few frames would have been feasible.
- **Resolution / length:** 320x240 instead of 640x480, and 12 frames, because tracking takes 1-3 min per frame on 3 cores (the paper reports 450 s/frame).
- **Pose extraction** relies on my patches. For RRD/RSD, a frame's pose is logged when it leaves the 2-frame window; the last frame is never popped, hence 11/12 frames.
- **No ORB-SLAM comparison** (the paper's only table) was run.
- `-march=native` in the upstream CMakeLists makes the image CPU-specific.
- Upstream tracked files were not modified. All patches are applied inside the image by `docker/build_rrd.bash`.
