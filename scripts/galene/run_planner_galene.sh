#!/bin/bash
# Offline planner test on galene (Orin), no docker: galene ReAqROVIO (rovioUWdev, robot launch) + MIMOSA (overlay) + stereo_depth_node (overlay, TensorRT)
# + MSF (overlay) + Voxblox/GBPlanner (robot workspace binaries, our launch/config) on the moving 2026-09-26 bags. Own ROS master (port 11322).
# Variant of run_combined_blackfly.sh. Nothing under ~/galene_ws/{src,build,devel} is touched.
# Usage: run_planner_galene.sh run_name [bag ...]   (default: the three gal2 bags, 150 s)
# Env: REC_EXTRA = extra topics for out.bag (e.g. /stereo/points2_filtered, ~5 MB/s); DEPTH_CONFIG = depth node yaml (default stereo_depth_galene_blackfly.yaml, 3 m); LIMIT=300 = watchdog, the whole run is stopped after this many seconds (see WATCHDOG block); CALL_AT="60 120" = wall seconds after the bag started at which /gbplanner is called; PLANNER_ARGS = extra roslaunch args for the planner
# (e.g. "gbplanner_config_file:=/path/x.yaml"). Before each call snap_map.py saves the occupied voxels + MSF pose to $RUN/snap_N.npz/.txt.
. "$(dirname "$0")/galene_common.sh" 2>/dev/null || . "$(dirname "$0")/../galene/galene_common.sh" || exit 1
export ROS_MASTER_URI=http://localhost:11322 ROS_HOSTNAME=localhost
RUN="$UAS/runs/${1:-plan1}"; shift
R=$HOME/ssd/rosbags
BAGS=("$@"); [ ${#BAGS[@]} -eq 0 ] && BAGS=($R/ariel_2026-09-26-14-47-26_12.bag $R/ariel_2026-09-26-14-48-16_13.bag $R/ariel_2026-09-26-14-49-06_14.bag)
CALL_AT=${CALL_AT:-"60 120"}
DEPTH_CONFIG=${DEPTH_CONFIG:-$UAS/launch/stereo_depth_blackfly/stereo_depth_galene_blackfly.yaml}   # depth node config (e.g. the _4m variant, with planner z_max:=4.0)
mkdir -p "$RUN"; echo "bags: ${BAGS[*]}" | tee "$RUN/info.txt"; echo "planner calls at wall s after play start: $CALL_AT" >> "$RUN/info.txt"; { echo "depth config: $DEPTH_CONFIG"; echo "planner args: $PLANNER_ARGS"; echo "extra recorded topics: $REC_EXTRA"; } >> "$RUN/info.txt"
PIDS=(); cleanup() { stop_watchdog; for p in "${PIDS[@]}"; do kill -INT "$p" 2>/dev/null; done; sleep 3; for p in "${PIDS[@]}"; do kill -9 "$p" 2>/dev/null; done; for p in $(on_master 11322 -x gbplanner_node); do kill -KILL "$p" 2>/dev/null; done; }   # last loop: a hung planner ignores roslaunch's shutdown (entry 33)
trap cleanup EXIT
# --- WATCHDOG BEGIN: stops the whole run after LIMIT s (default 300 = 5 min). Needed because bash defers signals while a foreground child blocks
# (plan6: a stuck rosservice call hung the run for 29 min). Stage 1: INT to every descendant of this script (roslaunch shuts its nodes down, rosbag
# closes out.bag); after 10 s stage 2: KILL; stage 3: KILL anything still carrying this run's private master (port 11322); then this script.
LIMIT=${LIMIT:-300}; start_watchdog "$LIMIT" 11322
# --- WATCHDOG END

start_private_master 11322 "$RUN"
( eval "$ROBOT_ENV"; exec roslaunch mermaid rovio_rcm.launch camera_sync_tol:=0.001 ) > "$RUN/rovio.log" 2>&1 & PIDS+=($!)
( source "$UAS/env.sh"; exec roslaunch "$UAS/launch/underwater_fjord.launch" imu_topic:=/vectornav_driver_node/imu/data ) > "$RUN/mimosa.log" 2>&1 & PIDS+=($!)
( eval "$RAFT_ENV"; echo "node from: $(rospack find raft_stereo_ros)" > "$RUN/raft_path.txt"; exec roslaunch raft_stereo_ros stereo_depth_live.launch config:="$DEPTH_CONFIG" ) > "$RUN/node.log" 2>&1 & PIDS+=($!)
( eval "$ROBOT_ENV"; exec roslaunch "$UAS/launch/gbplanner_galene/gbplanner_galene.launch" $PLANNER_ARGS ) > "$RUN/planner.log" 2>&1 & PIDS+=($!)
sleep 15
{ echo "rovio_node: $(readlink -f /proc/$(pgrep -x rovio_node | head -1)/exe)"; echo "stereo node: $(readlink -f /proc/$(pgrep -f lib/raft_stereo_ros/stereo_depth_node | head -1)/exe)"; echo "gbplanner_node: $(readlink -f /proc/$(pgrep -x gbplanner_node | head -1)/exe)"; } > "$RUN/proc_paths.txt" 2>&1
if ! pgrep -x gbplanner_node >/dev/null; then echo "gbplanner_node is NOT running after 15 s (see planner.log)" | tee -a "$RUN/proc_paths.txt"; fi

( eval "$ROBOT_ENV"; exec rosbag record -O "$RUN/out.bag" /rovio/odometry /mimosa_node/graph/odometry /msf_core/odometry /tf /tf_static $REC_EXTRA __name:=rec ) > "$RUN/rec.log" 2>&1 & REC=$!
( eval "$RAFT_ENV"; exec rostopic hz /stereo/points2 -w 20 ) > "$RUN/hz.log" 2>&1 & HZ=$!
sleep 3

# play the bags in the background; MSF can only start once MIMOSA publishes graph/transform
( eval "$ROBOT_ENV"; exec rosbag play --clock "${BAGS[@]}" --topics /cam_front_left/cam_front_left /cam_front_right/cam_front_right /vectornav_driver_node/imu/data /dvl_a50_driver/data /mavros/imu/static_pressure ) > "$RUN/play.log" 2>&1 & PLAY=$!
T0=$(date +%s)
if ( source "$UAS/env.sh"; timeout -k 5 120 rostopic echo -n1 /mimosa_node/graph/transform > "$RUN/first_transform.txt" 2>&1 ); then
  echo "MIMOSA transform first seen $(( $(date +%s) - T0 )) s after play start" >> "$RUN/info.txt"
  ( eval "$MSF_ENV"; exec roslaunch "$UAS/launch/msf_galene/msf_galene.launch" ) > "$RUN/msf.log" 2>&1 & PIDS+=($!)
else
  echo "MIMOSA never published graph/transform within 120 s: MSF not started" | tee -a "$RUN/info.txt"
fi
sleep 5
{ rm -f "$RUN/top.log"; TP=$(pgrep -f "lib/rovio/rovio_node|lib/mimosa/mimosa_node|lib/raft_stereo_ros/stereo_depth_node|lib/gbplanner/gbplanner_node|pose_sensor" | paste -sd,); echo "top pids: $TP" >> "$RUN/proc_paths.txt"; for p in ${TP//,/ }; do echo "$p $(tr "\0" " " < /proc/$p/cmdline | cut -c1-120)"; done >> "$RUN/proc_paths.txt"; } 2>/dev/null
top -b -d 1 -p "$TP" > "$RUN/top.log" 2>&1 & TOP=$!
tegrastats --interval 1000 > "$RUN/tegrastats.log" 2>&1 & TEGRA=$!
( eval "$ROBOT_ENV"; rosservice type /gbplanner; rosservice list | grep -i -E "gbplanner|planner"; rostopic list | grep -E "msf_core|stereo|gbplanner|tf" ) > "$RUN/services_topics.txt" 2>&1

# planner queries: the service returns a path in world; plan from the current state (zero position = current state)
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
kill -INT $HZ 2>/dev/null; kill $TOP $TEGRA 2>/dev/null
( eval "$ROBOT_ENV"; rosbag info "$RUN/out.bag" ) > "$RUN/out_info.txt" 2>&1
[ -f "$RUN/timeout.txt" ] || echo DONE > "$RUN/done.txt"   # no done.txt after a watchdog stop
