#!/bin/bash
# Headless RRD-SLAM demo on a synthetic Radial-RS sequence (see docker/make_synth.py).
set -o pipefail
#   RRD : dataset_rollingshutter_BN3 _methodRollingShutter:=1 (radial-distorted rolling shutter)
#   RSD : dataset_rollingshutter_BN3 _methodRollingShutter:=0 (rolling shutter, rows assumed straight
#         after undistortion = the paper's "Radial-RS-Undist" input)
#   LSD : dataset_gt (global-shutter LSD-SLAM with GT depth init) on the undistorted RS images
# All start from the ground-truth depth of frame 0 (as in the paper's Figs. 5-7).
# Env: NFRAMES (12), METHODS ("1 0 lsd"; 1=RRD, 0=RSD, lsd=global-shutter LSD-SLAM),
#      ROS_MASTER_PORT (11719), OUT (/output), DATA (generated if missing)
set -u
NFRAMES=${NFRAMES:-12}
METHODS=${METHODS:-"1 0 lsd"}
PORT=${ROS_MASTER_PORT:-11719}
OUT=${OUT:-/output}
DATA=${DATA:-/work/synth}
HERE=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$OUT"

set +u; source /opt/ros/indigo/setup.bash; set -u
export ROS_PACKAGE_PATH=${RRD_WS}/rrd_slam:${ROS_PACKAGE_PATH}
export ROS_MASTER_URI=http://localhost:${PORT}
export ROS_HOME=/tmp/roshome

echo "[demo] generating synthetic Radial-RS sequence ($NFRAMES frames) in $DATA"
if [ ! -f "$DATA/gt_row0.txt" ]; then
    python "$HERE/make_synth.py" "$DATA" "$NFRAMES" | tail -1 || { echo "[demo] RESULT: FAIL (data generation)"; exit 1; }
fi
cp "$DATA/gt_row0.txt" "$DATA/gt_mid.txt" "$DATA/calib_fov.cfg" "$OUT/"
cp "$DATA/images_rs/000000.png" "$OUT/frame0_radial_rs.png"

roscore -p "$PORT" > /tmp/roscore.log 2>&1 &
RC=$!
Xvfb :99 -screen 0 1024x768x24 > /dev/null 2>&1 &
XV=$!
export DISPLAY=:99
sleep 4

BIN=${RRD_WS}/rrd_slam/lsd_slam_core/bin
summary=()
for m in $METHODS; do
    case $m in
        1) name=RRD ;;
        0) name=RSD ;;
        lsd) name=LSD ;;
        *) echo "unknown method $m"; continue ;;
    esac
    wd=$OUT/run_$name; mkdir -p "$wd"; cd "$wd"
    export RRD_POSES_OUT=$wd/poses_est.txt
    rm -f "$RRD_POSES_OUT"
    echo "[demo] running $name ..."
    t0=$(date +%s)
    if [ "$m" = "lsd" ]; then
        ( yes "" | "$BIN/dataset_gt" __name:=lsd_gt _calib:="$DATA/calib_fov.cfg" \
            _files:="$DATA/images_rs.list" _depthFiles:="$DATA/depth_rs_undist.list" \
            _depthFormat:=0 _hz:=30 > log.txt 2> err.txt ) &
    else
        "$BIN/dataset_rollingshutter_BN3" __name:=rrd_$name \
            _calib:="$DATA/calib_fov.cfg" _files:="$DATA/images_rs.list" \
            _depthFiles:="$DATA/depth_rs_dist.list" _depthFormat:=0 \
            _hz:=30 _segHz:=30 _methodRollingShutter:=$m > log.txt 2> err.txt &
    fi
    pid=$!
    # The patched binaries write poses_est.txt right before SlamSystem::finalize(), which never
    # returns in these headless runs: wait for the dump, give finalize 30 s, then stop the process.
    rc=0
    while kill -0 $pid 2>/dev/null; do
        if grep -aq "\[OSRR\] wrote" log.txt 2>/dev/null; then
            sleep 30
            if kill -0 $pid 2>/dev/null; then
                echo "[demo] $name: poses written; finalize() still running after 30 s -> stopping it"
                pkill -f "__name:=(rrd_$name|lsd_gt)" ; pkill -x yes; rc=124
            fi
            break
        fi
        # dataset_gt (LSD-SLAM) can deadlock between tracking and mapping: stop it when idle
        if [ "$m" = "lsd" ] && [ $(( $(date +%s) - $(stat -c %Y log.txt) )) -gt 120 ]; then
            echo "[demo] $name: no output for 120 s (deadlock) -> stopping it"
            pkill -f "__name:=lsd_gt"; pkill -x yes; rc=125; break
        fi
        if [ $(( $(date +%s) - t0 )) -gt ${TIMEOUT:-36000} ]; then
            echo "[demo] $name: timeout"; pkill -f "__name:=(rrd_$name|lsd_gt)"; pkill -x yes; rc=124; break
        fi
        sleep 5
    done
    wait $pid 2>/dev/null; wrc=$?; [ $rc -eq 0 ] && rc=$wrc
    t1=$(date +%s)
    rm -f "$wd"/*_undist.jpg "$wd"/*_emulDist.png
    # RRD/RSD: frame poses are logged when frames leave the tracking window (patch 02);
    # frame 0 (identity) comes from the final dump (patch 01)
    if [ "$m" != "lsd" ]; then
        grep -a "^\[OSRR\] POSE" log.txt | cut -d' ' -f3- >> "$RRD_POSES_OUT"
    fi
    echo "[demo] $name exit=$rc wall=$((t1 - t0)) s"
    grep -h "Tracking frame .* completed" err.txt | tail -3
    if [ -s "$RRD_POSES_OUT" ]; then
        python "$HERE/eval_traj.py" "$RRD_POSES_OUT" "$DATA/gt_row0.txt" "$name(row0)" | tee eval.txt
        python "$HERE/eval_traj.py" "$RRD_POSES_OUT" "$DATA/gt_mid.txt" "$name(midrow)" | tee -a eval.txt
        summary+=("$(grep SUMMARY eval.txt | head -1) wall_s=$((t1 - t0))")
    else
        summary+=("[eval] SUMMARY $name(row0) frames=0 trans_rmse_cm=nan rot_rmse_deg=nan wall_s=$((t1 - t0))")
    fi
done

kill $RC $XV 2>/dev/null
wait 2>/dev/null

echo "================ summary ================"
printf '%s\n' "${summary[@]}" | tee "$OUT/summary.txt"
echo "paper Table I (RRD-SLAM, synthetic Radial-RS, POV-Ray): trans RMSE 5.34 cm, rot RMSE 0.4698 deg"

# PASS: RRD tracked every frame and its trajectory error is small (< 5 cm, < 2 deg)
rrd=$(printf '%s\n' "${summary[@]}" | grep "RRD(row0)" || true)
if [ -n "$rrd" ]; then
    python - "$rrd" "$NFRAMES" <<'EOF'
import sys, re
s, n = sys.argv[1], int(sys.argv[2])
f = int(re.search(r'frames=(\d+)', s).group(1))
t = float(re.search(r'trans_rmse_cm=(\S+)', s).group(1))
r = float(re.search(r'rot_rmse_deg=(\S+)', s).group(1))
ok = f >= n - 1 and t < 5.0 and r < 2.0
print('[demo] RRD-SLAM: %d/%d frames, trans RMSE %.2f cm, rot RMSE %.3f deg' % (f, n, t, r))
print('[demo] RESULT: %s' % ('PASS' if ok else 'FAIL'))
EOF
else
    echo "[demo] RESULT: FAIL (RRD not run)"
fi
