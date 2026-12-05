#!/bin/bash
# Cross test on galene (Orin), no docker: galene's planner (gbplanner3, robot workspace binaries, our launch/config) on the SAME inputs the laptop
# planner was tested with (mclab_1, Alphasense cam1/cam0): the offline RAFT `realtime` clouds (/stereo/points2, frame cam1_sensor_frame) + the laptop's
# MSF odometry and MIMOSA TF recorded on the laptop. No ReAqROVIO, MIMOSA, depth node or MSF runs here: only roscore, the planner and rosbag play.
# Question: does galene's planner fail on the inputs where the laptop's planner works (entries 14, 16, 17, 22)? Run once per config:
#   run_planner_cross_galene.sh cross_galenecfg      (galene's original config)
#   G=$HOME/galene_ws/uas/launch/gbplanner_galene; PLANNER_ARGS="gbplanner_config_file:=$G/gbplanner_config_galene_v2.yaml voxblox_config_file:=$G/voxblox_config_v2.yaml z_max:=4.0" run_planner_cross_galene.sh cross_galene_v2
# Env: PORT=11323 (private master; NOT 11322, which the sim runs use: the watchdog kills everything on its port), LIMIT=300 (watchdog, s),
#   CALL_AT="61 76 124 140" (s after the first /clock message = bag time of the first cloud, as in entry 16; about 1 s late from rostopic start-up),
#   CLOUD_BAG, TF_BAG, PLANNER_ARGS (extra roslaunch args). Before each call snap_map.py saves the map + MSF pose to $RUN/snap_N.npz/.txt.
# Nothing under ~/galene_ws/{src,build,devel} is touched; outputs in ~/galene_ws/uas/runs/<run>/.
. "$(dirname "$0")/galene_common.sh" 2>/dev/null || . "$(dirname "$0")/../galene/galene_common.sh" || exit 1
PORT=${PORT:-11323}
[ "$PORT" = 11322 ] && { echo "PORT 11322 is the sim's master; use another port"; exit 1; }
export ROS_MASTER_URI=http://localhost:$PORT ROS_HOSTNAME=localhost
RUN="$UAS/runs/${1:-cross1}"
CLOUD_BAG=${CLOUD_BAG:-$HOME/ssd/uas_cross/mclab_1_raft_rt_points2.bag}
TF_BAG=${TF_BAG:-$HOME/ssd/uas_cross/mclab_1_msf_tf.bag}
CALL_AT=${CALL_AT:-"61 76 124 140"}   # last call before the bag ends (~150 s): after it /clock stops and gbplanner's global-graph timer loops forever (sim-time budget)
CAM_FRAME=cam1_sensor_frame
CAM_TF="0.0482375 -0.0617646 -0.0098251 0.5012988 0.5016256 0.4989077 0.4981590"   # T_imu_cam1, as in gbplanner_underwater.launch
for b in "$CLOUD_BAG" "$TF_BAG"; do [ -f "$b" ] || { echo "missing bag: $b"; exit 1; }; done
if ss -ltn 2>/dev/null | grep -q ":$PORT "; then echo "port $PORT already in use (another run?)"; exit 1; fi
mkdir -p "$RUN"
{ echo "bags: $CLOUD_BAG $TF_BAG"; echo "port: $PORT"; echo "planner args: $PLANNER_ARGS"; echo "planner calls at s after first /clock: $CALL_AT"; } | tee "$RUN/info.txt"
PIDS=(); cleanup() { stop_watchdog; for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done; sleep 3; for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done; for p in $(on_master $PORT -x gbplanner_node); do kill -KILL "$p" 2>/dev/null; done; }   # last loop: a hung planner on THIS port ignores roslaunch's shutdown
trap cleanup EXIT
# --- WATCHDOG (as run_planner_galene.sh, but stage 3 only kills processes on THIS run's port)
LIMIT=${LIMIT:-300}; start_watchdog "$LIMIT" $PORT
# --- WATCHDOG END

# bag time ranges: both bags must share the sim time base of the laptop replay (otherwise rosbag play waits for the later one)
( eval "$ROBOT_ENV"; for b in "$CLOUD_BAG" "$TF_BAG"; do echo "== $b"; rosbag info "$b" | grep -E "^(start|end|duration|messages)|topics|^ +/"; done ) > "$RUN/bags_info.txt" 2>&1

start_private_master $PORT "$RUN"
( eval "$ROBOT_ENV"; exec roslaunch "$UAS/launch/gbplanner_galene/gbplanner_galene.launch" cam_frame:=$CAM_FRAME cam_tf:="$CAM_TF" $PLANNER_ARGS ) > "$RUN/planner.log" 2>&1 & PIDS+=($!)
sleep 15
# this run's planner = the gbplanner_node on this run's master (several runs can run in parallel on different ports)
TP=""; for p in $(pgrep -x gbplanner_node); do tr "\0" "\n" < /proc/$p/environ 2>/dev/null | grep -qx "ROS_MASTER_URI=http://localhost:$PORT" && TP=$p; done
echo "gbplanner_node: pid $TP $(readlink -f /proc/$TP/exe 2>/dev/null)" > "$RUN/proc_paths.txt" 2>&1
[ -z "$TP" ] && echo "gbplanner_node is NOT running after 15 s (see planner.log)" | tee -a "$RUN/proc_paths.txt"
( eval "$ROBOT_ENV"; exec rosbag record -O "$RUN/out.bag" /gbplanner_node/occupied_nodes /vis/best_planning_paths /tf_static __name:=rec ) > "$RUN/rec.log" 2>&1 & REC=$!
sleep 3

( eval "$ROBOT_ENV"; exec rosbag play --clock "$CLOUD_BAG" "$TF_BAG" --topics /stereo/points2 /msf_core/odometry /tf /tf_static ) > "$RUN/play.log" 2>&1 & PLAY=$!
( eval "$ROBOT_ENV"; timeout -k 5 120 rostopic echo -n1 /clock ) > "$RUN/first_clock.txt" 2>&1
T0=$(date +%s); echo "first /clock seen at wall $(date +%T)" >> "$RUN/info.txt"
top -b -d 1 -p "$TP" > "$RUN/top.log" 2>&1 & TOP=$!
tegrastats --interval 1000 > "$RUN/tegrastats.log" 2>&1 & TEGRA=$!

N=0
for AT in $CALL_AT; do
  N=$((N+1)); NOW=$(( $(date +%s) - T0 )); [ "$AT" -gt "$NOW" ] && sleep $(( AT - NOW ))
  ( eval "$ROBOT_ENV"; timeout -k 5 40 python3 "$UAS/snap_map.py" "$RUN/snap_$N.npz" ) > "$RUN/snap_$N.txt" 2>&1
  echo "call $N at wall +$(( $(date +%s) - T0 )) s" >> "$RUN/info.txt"
  ( eval "$ROBOT_ENV"; timeout -k 5 90 rosservice call /gbplanner '{header: {frame_id: world}, bound_mode: 0, root_pose: {position: {x: 0, y: 0, z: 0}, orientation: {x: 0, y: 0, z: 0, w: 0}}}' ) > "$RUN/planner_call_$N.txt" 2>&1
  echo "call $N done at wall +$(( $(date +%s) - T0 )) s, rc=$?" >> "$RUN/info.txt"
done

wait $PLAY 2>/dev/null
sleep 5
( eval "$ROBOT_ENV"; rosnode kill /rec ) >/dev/null 2>&1
wait $REC 2>/dev/null
kill $TOP $TEGRA 2>/dev/null
( eval "$ROBOT_ENV"; rosbag info "$RUN/out.bag" ) > "$RUN/out_info.txt" 2>&1
grep -h -E "vertices|Starting position|No feasible|Planning" "$RUN/planner.log" > "$RUN/planner_summary.txt" 2>/dev/null
[ -f "$RUN/timeout.txt" ] || echo DONE > "$RUN/done.txt"   # no done.txt after a watchdog stop
