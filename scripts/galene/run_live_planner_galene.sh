#!/bin/bash
# LIVE planner stack on galene for the closed-loop pool test (2026-11-15): ReAqROVIO (rovioUWdev) + MIMOSA + MSF + stereo depth (TensorRT) +
# Voxblox/GBPlanner, on the ROBOT's master (11311), real time, no bag. Live variant of run_planner_galene.sh (which plays bags on its own master).
# The planner uses MIMOSA/MSF (/msf_core/odometry, gbplanner_galene.launch default). The robot is moved by scripts/galene/galene_planner_bridge.py
# (separate terminal), never by this script.
#
# Before: robot.launch running (MAVROS, drivers, /relay rovio -> autopilot), e.g.
#   roslaunch mermaid robot.launch impl:=cpp enable_alphasense:=false record:=true
# and NO other ReAqROVIO running (this script starts it; /relay then feeds its pose to the autopilot).
# Usage (galene, copy in ~/galene_ws/uas/ with galene_common.sh):  ./run_live_planner_galene.sh <run_name>      stop with Ctrl-C
# PLANNER=0 (replaces run_live_galene.sh, 2026-11-30): estimators only (ReAqROVIO + MIMOSA), for estimator dives. Needs robot.launch
#   remap_odom:=false (refuses to start while /relay runs: our estimators must not reach the autopilot), MAVROS not required. Records
#   /rovio/odometry, /rovio/pcl, /rovio/dvl_beams/*, /mimosa_node/graph/{odometry,transform,debug} (what bag_rec.launch does not record)
#   to runs/<run_name>/uas_*.bag, plus publish delays; no depth node, planner, MSF or map recorder. MAP_SOURCE/FREESPACE/SIDE_STEREO unused.
# Env: LIMIT (s, default 1800: watchdog), PLANNER_ARGS (extra roslaunch args for gbplanner_galene.launch),
#      FREESPACE=1 (stereo: free-space cloud for pixels without depth, entry 39),
#      MAP_SOURCE (stereo | sonar, default stereo; PLANNER_ARGS_EXTRA added in sonar mode; SONAR_Z="zmin zmax" sonar height filter, default off), DEPTH_CONFIG (depth node yaml, default: water calibration, 4 m), REC_EXTRA (extra recorded topics), MIMOSA_DELAY (s after rovio, default 10; keep the robot still).
#      Sonar mode only: SONAR_DRIVER (1 = default: this script starts the sonar driver on the current master, frame sonar_planner, acoustics OFF
#      until the bridge's --sonar-on; 0 = use a driver you started yourself), SONAR_FREESPACE (1 = default: start sonar_freespace.py and feed
#      /sonar/freespace to the planner), SONAR_CLIP (free-ray wall clip window in beams, default 6; 0 = old behaviour that cleared walls, pool30),
#      SONAR_SURFACE (1 = default, 2026-11-30: start sonar_surface_filter.py, which drops the water-surface echoes using the autopilot pressure;
#      the planner and sonar_freespace.py then read /sonar/points_nosurface; 0 = raw driver cloud as before).
#      MIMOSA_SONAR=1 (2026-12-05): the sonar also goes into MIMOSA (sonar::Manager, with ReAqROVIO; no DVL, no pressure factor):
#      launch/sonar_replay/mimosa_sonar.launch + sonar_live_galene.yaml (0.08 m point noise, 2026-12-23; needs SONAR_FLIP=1). Starts the sonar driver in any map mode
#      (acoustics OFF until the bridge's --sonar-on or rosservice call /sonar3d_driver/set_acoustics_enabled true, once submerged).
#      MIMOSA always loads launch/galene_mimosa_imu.yaml (VectorNav IMU noise, 2026-12-05; tilt / height fix, 2026-12-23, MIMOSA d312fea+).
#      SIDE_STEREO=1 (2026-11-20): also run RAFT-Stereo on the port and starboard Blackfly pairs (needs the 6-camera T1,
#      launch/galene_robot_6cam.launch): clouds /stereo_ps/points2, /stereo_sb/points2 (frames cam_ps_rect, cam_sb_rect); with FREESPACE=1
#      they also publish on /stereo/freespace. Default 0 (front pair only).
#      CBF=1 (2026-12-04): the UAS composite CBF safety filter between the bridge and the autopilot: loads launch/cbf_galene/bridge_galene.yaml,
#      starts cbf_adapter.py (CBF_TAU, default 1.0 s; CBF_DRY=1: adapter previews only, never MAVROS) and the docker services of
#      docker-compose.galene.yml (ros1_bridge + cbf_pc_selector + composite_cbf; stopped with the run). Start the bridge with --cbf.
#      Needs docker access for this user and the images/workspaces built (docker-compose.galene.yml header). Stereo map only.
#      CBF_Z_MODE=up|both|off (default up, 2026-12-18): cbf_adapter.py --z-mode; up = the filter may only raise the vertical command
#      (braking at a wall it otherwise steers galene down).
#      CBF_SONAR=1 (with CBF=1, 2026-12-18): the sonar is a second CBF obstacle sensor next to the stereo. Starts the sonar driver (acoustics
#      OFF until the bridge's --sonar-on), sonar_surface_filter.py (the CBF only sees /sonar/points_nosurface, never the raw cloud) and the
#      mimosa_body -> sonar_planner TF; cbf_adapter.py --sonar-cloud; selector config cbf_pc_selector_galene_sonar.yaml. If the sonar
#      cloud stops for CBF_SONAR_TIMEOUT s (default 1.0) the adapter clears the sonar from the CBF (stereo only) until it comes back.
#      SONAR_FLIP (1 = default, 2026-12-22): start sonar_flip.py, which negates z of the driver cloud (the driver's elevation sign is
#      inverted, extras estimation/experiments/2026-12-21_stereo_sonar_depth_quality.md); every sonar consumer (surface filter, free space,
#      planner, MIMOSA, CBF) then reads /sonar/points_flipped. 0 = the raw driver cloud as before.
# Outputs: ~/galene_ws/uas/runs/<run_name>/ (logs, out.bag); planner input cloud + poses in ~/ssd/rosbags/<run_name>_map_*.bag. Only processes started by this script are stopped (tagged LIVE_PLANNER_RUN);
# robot.launch / MAVROS are never touched.
. "$(dirname "$0")/galene_common.sh" 2>/dev/null || . "$(dirname "$0")/../galene/galene_common.sh" || exit 1
export ROS_MASTER_URI=http://localhost:11311 ROS_HOSTNAME=galene
RUN="$UAS/runs/${1:?usage: run_live_planner_galene.sh run_name}"
export LIVE_PLANNER_RUN="$1"
[ -n "$DEPTH_CONFIG" ] && DEPTH_CONFIG_SET=1
DEPTH_CONFIG=${DEPTH_CONFIG:-$UAS/launch/stereo_depth_blackfly_water/stereo_depth_galene_water.yaml}   # water calibration (in-air stereo_depth_blackfly/ until 2026-11-17)
GB=$UAS/launch/gbplanner_galene
PLANNER_ARGS=${PLANNER_ARGS:-"gbplanner_config_file:=$GB/gbplanner_config_galene_v2.yaml voxblox_config_file:=$GB/voxblox_config_v2.yaml surface_z:=1.0"}   # surface_z: drop stereo points above the water (reflections), entry 38
# MAP_SOURCE=sonar: the planner's map from the Sonar 3D-15 only (entry 38). The stereo depth node still runs (recorded for comparison) but its
# cloud is not used (cloud_in to an unused topic). Needs the sonar driver started with frame_id:=sonar_planner and its acoustics on.
MAP_SOURCE=${MAP_SOURCE:-stereo}
SONAR_FLIP=${SONAR_FLIP:-1}; SONAR_RAW=/sonar3d_driver/range_image/points   # SONAR_RAW: the cloud every sonar consumer reads
[ "$SONAR_FLIP" = "1" ] && SONAR_RAW=/sonar/points_flipped
if [ "$MAP_SOURCE" = "sonar" ]; then
  PLANNER_ARGS="gbplanner_config_file:=$GB/gbplanner_config_galene_sonar.yaml voxblox_config_file:=$GB/voxblox_config_sonar.yaml cloud_in:=/stereo/points2_unused use_sonar:=true sonar_frame:=sonar_planner sonar_tf_mode:=own sonar_r_min:=0.6 sonar_r_max:=5.0 $PLANNER_ARGS_EXTRA"   # r_min 0.6: drops near clutter (thrusters, tether); 0.6 and 1.0 equally good offline (fastG/fastF), entry 38
  # SONAR_Z="zmin zmax" (map frame) turns on the sonar height filter. Off by default: in pool6 (2026-11-16) it removed ~75-80 % of the echoes
  # and with them the rays that mark the water around the robot free, so the planner found no paths (graphs of 6-7 vertices).
  [ -n "$SONAR_Z" ] && read -r SZ_MIN SZ_MAX <<< "$SONAR_Z" && PLANNER_ARGS="$PLANNER_ARGS sonar_z_min:=$SZ_MIN sonar_z_max:=$SZ_MAX"
  # Sonar free space (2026-11-19/20): sonar_freespace.py marks beams without an echo as free (otherwise only ~13 % of the beams clear
  # anything and the graph stops ~2 m ahead), each free ray clipped SONAR_CLIP_MARGIN m before the nearest echo within +-SONAR_CLIP beams
  # (pool30: unclipped dropouts at a wall cleared the wall; offline on pool30's wall bags: +-6 beams -> no free ray past an echo).
  SONAR_DRIVER=${SONAR_DRIVER:-1}; SONAR_FREESPACE=${SONAR_FREESPACE:-1}; SONAR_CLIP=${SONAR_CLIP:-6}; SONAR_CLIP_MARGIN=${SONAR_CLIP_MARGIN:-0.5}
  # Water-surface filter (2026-11-30): the fan's top beams hit the surface ~depth/sin(20 deg) ahead and Voxblox mapped it as a ceiling/wall
  # (pool24); replay: surface share of the planner input 21 % -> 0.1 %. Same filter as MIMOSA's sonar manager (entry 49).
  SONAR_SURFACE=${SONAR_SURFACE:-1}; SONAR_IN=$SONAR_RAW
  [ "$SONAR_SURFACE" = "1" ] && SONAR_IN=/sonar/points_nosurface
  PLANNER_ARGS="$PLANNER_ARGS sonar_cloud:=$SONAR_IN"
  if [ "$SONAR_FREESPACE" = "1" ]; then
    PLANNER_ARGS="$PLANNER_ARGS freespace_in:=/sonar/freespace"
    REC_EXTRA="$REC_EXTRA /sonar/freespace"
  fi
fi
# FREESPACE=1 (stereo mode): the depth node also publishes /stereo/freespace (fake points for pixels without depth that the network says are
# far) and the planner's Voxblox clears those rays (entry 39). Uses the water config with free space unless DEPTH_CONFIG is given.
if [ "$FREESPACE" = "1" ]; then
  [ "$MAP_SOURCE" = "sonar" ] && { echo "FREESPACE=1 is for the stereo map only"; exit 1; }
  [ "$DEPTH_CONFIG_SET" = "1" ] || DEPTH_CONFIG=$UAS/launch/stereo_depth_blackfly_water/stereo_depth_galene_water_free.yaml
  grep -q "^freespace_topic: /stereo/freespace" "$DEPTH_CONFIG" || { echo "$DEPTH_CONFIG has no 'freespace_topic: /stereo/freespace'"; exit 1; }
  PLANNER_ARGS="$PLANNER_ARGS freespace_in:=/stereo/freespace"
  REC_EXTRA="$REC_EXTRA /stereo/freespace"
fi
SIDE_STEREO=${SIDE_STEREO:-0}
SIDE_FS=""; [ "$FREESPACE" = "1" ] && SIDE_FS=/stereo/freespace
# side clouds go into the planner's map only with the stereo map (in sonar mode they are computed but, like the front cloud, not mapped)
[ "$SIDE_STEREO" = "1" ] && [ "$MAP_SOURCE" != "sonar" ] && PLANNER_ARGS="$PLANNER_ARGS side_stereo:=true"
CBF=${CBF:-0}; CBF_TAU=${CBF_TAU:-1.0}; CBF_Z_MODE=${CBF_Z_MODE:-up}; CBF_DRY=${CBF_DRY:-0}; CBF_SONAR=${CBF_SONAR:-0}; CBF_SONAR_TIMEOUT=${CBF_SONAR_TIMEOUT:-1.0}
export CBF_SONAR   # read by docker-compose.galene.yml (selector config choice in cbf_galene.launch.py)
[ "$CBF_SONAR" = "1" ] && [ "$CBF" != "1" ] && { echo "CBF_SONAR=1 needs CBF=1"; exit 1; }
CBF_COMPOSE="docker compose -f $UAS/docker-compose.galene.yml --profile launch"
if [ "$CBF" = "1" ]; then
  [ "$MAP_SOURCE" = "sonar" ] && { echo "CBF=1 is for the stereo map only (in sonar mode /stereo/points2_filtered carries the sonar); use CBF_SONAR=1 for the sonar in the CBF"; exit 1; }
  docker image inspect unified_autonomy:ros2_cbf unified_autonomy:ros2_ros1_bridge >/dev/null 2>&1 \
    || { echo "CBF=1: docker images missing or no docker access (see docker-compose.galene.yml)"; exit 1; }
  REC_EXTRA="$REC_EXTRA /cbf/cmd_vel_nominal /cbf/cmd_acc_nominal /cbf/cmd_acc_safe /cbf/odom /cbf/setpoint_preview /cbf_pc_selector/output_pc /composite_cbf/input_viz /composite_cbf/output_viz"
  [ "$CBF_SONAR" = "1" ] && REC_EXTRA="$REC_EXTRA /cbf/obstacles_sonar /sonar/points_nosurface"
fi
MIMOSA_DELAY=${MIMOSA_DELAY:-10}
MIMOSA_SONAR=${MIMOSA_SONAR:-0}
SONAR_DRIVER=${SONAR_DRIVER:-1}
LIMIT=${LIMIT:-1800}
PLANNER=${PLANNER:-1}
if [ "$PLANNER" = 0 ] && { [ "$MAP_SOURCE" = sonar ] || [ "$FREESPACE" = 1 ] || [ "$SIDE_STEREO" = 1 ]; }; then
  echo "PLANNER=0 runs the estimators only: MAP_SOURCE=sonar, FREESPACE and SIDE_STEREO do not apply"; exit 1
fi
mkdir -p "$RUN"

# --- preflight (robot master up, real time, MAVROS + relay running, no other rovio) ---
eval "$ROBOT_ENV"
rostopic list >/dev/null 2>&1 || { echo "no ROS master at $ROS_MASTER_URI: start robot.launch first"; exit 1; }
[ "$(rosparam get /use_sim_time 2>/dev/null)" = "true" ] && { echo "/use_sim_time is true on the robot master: stop"; exit 1; }
NODES=$(rosnode list 2>/dev/null)
if [ "$PLANNER" = 1 ]; then
  echo "$NODES" | grep -qx /mavros || { echo "MAVROS (/mavros) not running: start robot.launch first"; exit 1; }
  echo "$NODES" | grep -qx /relay || echo "WARNING: /relay not running: the autopilot gets no vision pose (GUIDED will be refused)"
else
  echo "$NODES" | grep -qx /relay && { echo "/relay is running (robot.launch remap_odom:=true: rovio -> autopilot). PLANNER=0 needs remap_odom:=false."; exit 1; }
fi
echo "$NODES" | grep -qx /rovio && { echo "a ReAqROVIO (/rovio) is already running: stop it first (this script starts its own)"; exit 1; }
# --- stop: only processes tagged with this run (env LIVE_PLANNER_RUN) ---
tagged() { for p in $(pgrep -u "$(id -u)"); do [ "$p" != "$$" ] && [ "$p" != "$BASHPID" ] && tr "\0" "\n" < /proc/$p/environ 2>/dev/null | grep -qx "LIVE_PLANNER_RUN=$LIVE_PLANNER_RUN" && echo "$p"; done; }
cleanup() {
  trap - EXIT INT TERM
  log "stopping"
  [ "$SONAR_STARTED" = "1" ] && ( eval "$ROBOT_ENV"; timeout 5 rosservice call /sonar3d_driver/set_acoustics_enabled false ) >/dev/null 2>&1 \
    && log "sonar acoustics off"
  ( eval "$ROBOT_ENV"; rosnode kill /live_rec /map_rec ) >/dev/null 2>&1; sleep 3          # close out.bag and the map bag first
  [ "$CBF_STARTED" = "1" ] && $CBF_COMPOSE down >/dev/null 2>&1 && log "CBF containers stopped"
  kill -INT $(tagged) 2>/dev/null; sleep 8
  kill -KILL $(tagged) 2>/dev/null
  log "stopped"; exit 0
}
trap cleanup EXIT INT TERM
# --- sonar driver (sonar mode, SONAR_DRIVER=1): always on THIS master (pool31: a driver left on a replaced master never answered) ---
if { [ "$MAP_SOURCE" = "sonar" ] || [ "$MIMOSA_SONAR" = "1" ] || [ "$CBF_SONAR" = "1" ]; } && [ "$SONAR_DRIVER" = "1" ]; then
  echo "$NODES" | grep -qx /sonar3d_driver && log "WARNING: a /sonar3d_driver is already running: it is replaced by this script's driver"
  log "starting sonar driver (frame sonar_planner)"
  ( eval "$ROBOT_ENV"; exec roslaunch acoustic_sensors sonar3d_cpp.launch frame_id:=sonar_planner ) > "$RUN/sonar_driver.log" 2>&1 &
  SONAR_STARTED=1
  if ( eval "$ROBOT_ENV"; timeout 20 bash -c 'until rosservice list 2>/dev/null | grep -qx /sonar3d_driver/set_acoustics_enabled; do sleep 1; done' ); then
    ( eval "$ROBOT_ENV"; timeout 5 rosservice call /sonar3d_driver/set_acoustics_enabled false ) >/dev/null 2>&1 \
      && log "sonar driver up, acoustics OFF (the bridge's --sonar-on turns them on)" || log "sonar driver up, but switching acoustics off FAILED"
  else
    log "sonar driver: no set_acoustics_enabled service within 20 s (see sonar_driver.log)"; SILENT=1
  fi
fi
# --- sonar elevation flip (SONAR_FLIP=1): before MIMOSA, the surface filter, free space, planner and CBF, in every mode that uses the sonar ---
if { [ "$MAP_SOURCE" = "sonar" ] || [ "$MIMOSA_SONAR" = "1" ] || [ "$CBF_SONAR" = "1" ]; } && [ "$SONAR_FLIP" = "1" ]; then
  ( eval "$ROBOT_ENV"; exec python3 "$UAS/sonar_flip.py" __name:=sonar_flip _output:="$SONAR_RAW" ) > "$RUN/sonar_flip.log" 2>&1 &
  log "sonar_flip started (/sonar3d_driver/range_image/points -> $SONAR_RAW, z negated)"
fi
INPUTS="/cam_front_left/cam_front_left /cam_front_right/cam_front_right /vectornav_driver_node/imu/data /mavros/imu/static_pressure /dvl_a50_driver/data"
# sonar points are only checked with your own driver (SONAR_DRIVER=0); this script's driver has the acoustics off, so no points yet
[ "$MAP_SOURCE" = "sonar" ] && [ "$SONAR_DRIVER" != "1" ] && INPUTS="$INPUTS /sonar3d_driver/range_image/points"
[ "$SIDE_STEREO" = "1" ] && INPUTS="$INPUTS /cam_ps_left/cam_ps_left /cam_ps_right/cam_ps_right /cam_sb_left/cam_sb_left /cam_sb_right/cam_sb_right"
for t in $INPUTS; do
  if timeout 4 rostopic echo -n1 "$t" >/dev/null 2>&1; then log "input ok: $t"; else log "input SILENT: $t"; SILENT=1; fi
done
if [ -n "$SILENT" ]; then read -r -p "some inputs are silent (see above). Continue anyway? [y/N] " ans; [ "$ans" = "y" ] || exit 1; fi
{ [ "$MAP_SOURCE" = "sonar" ] || [ "$MIMOSA_SONAR" = "1" ] || [ "$CBF_SONAR" = "1" ]; } && echo "sonar flip: $SONAR_FLIP (consumers read $SONAR_RAW)" >> "$RUN/info.txt"
[ "$MAP_SOURCE" = "sonar" ] && echo "sonar: driver $SONAR_DRIVER, surface filter $SONAR_SURFACE, freespace $SONAR_FREESPACE, clip +-$SONAR_CLIP beams, margin $SONAR_CLIP_MARGIN m" >> "$RUN/info.txt"
echo "side stereo: $SIDE_STEREO (free space: ${SIDE_FS:-off})" >> "$RUN/info.txt"
if [ "$PLANNER" = 1 ]; then
  { echo "map source: $MAP_SOURCE"; echo "depth config: $DEPTH_CONFIG"; echo "planner args: $PLANNER_ARGS"; echo "limit: $LIMIT s"
    echo "cbf: $CBF (tau $CBF_TAU s, z $CBF_Z_MODE, dry $CBF_DRY, sonar $CBF_SONAR, sonar timeout $CBF_SONAR_TIMEOUT s)"; echo "mimosa sonar: $MIMOSA_SONAR"; } >> "$RUN/info.txt"
else
  { echo "PLANNER=0: estimators only"; echo "limit: $LIMIT s"; echo "mimosa sonar: $MIMOSA_SONAR"; } >> "$RUN/info.txt"
fi

( sleep "$LIMIT"; log "WATCHDOG: $LIMIT s reached"; kill -TERM $$ ) & WD=$!

# --- start ---
log "starting rovio"
( eval "$ROBOT_ENV"; exec roslaunch mermaid rovio_rcm.launch camera_sync_tol:=0.001 ) > "$RUN/rovio.log" 2>&1 &
log "keep the robot still: MIMOSA starts in $MIMOSA_DELAY s"
sleep "$MIMOSA_DELAY"
rosparam get /rovio > "$RUN/rovio_params.yaml" 2>&1
if [ "$MIMOSA_SONAR" = "1" ]; then
  mkdir -p /tmp/mimosa/sonar   # the sonar manager's logs_directory must exist
  log "MIMOSA with sonar (mimosa_sonar.launch, 0.08 m point noise)"
  [ "$SONAR_FLIP" = "1" ] || log "WARNING: SONAR_FLIP=$SONAR_FLIP: MIMOSA's 0.08 m sonar needs the flipped cloud (unflipped it pulls the height)"
  ( source "$UAS/env.sh"; export ROS_HOSTNAME=galene; exec roslaunch "$UAS/launch/sonar_replay/mimosa_sonar.launch" imu_topic:=/vectornav_driver_node/imu/data \
      live_params:="$UAS/launch/sonar_replay/sonar_live_galene.yaml" extra_params:="$UAS/launch/galene_mimosa_imu.yaml" sonar_topic:="$SONAR_RAW" ) > "$RUN/mimosa.log" 2>&1 &
else
  ( source "$UAS/env.sh"; export ROS_HOSTNAME=galene; exec roslaunch "$UAS/launch/underwater_fjord.launch" imu_topic:=/vectornav_driver_node/imu/data \
      extra_params:="$UAS/launch/galene_mimosa_imu.yaml" ) > "$RUN/mimosa.log" 2>&1 &
fi
if [ "$PLANNER" = 1 ]; then
  ( eval "$RAFT_ENV"; exec roslaunch raft_stereo_ros stereo_depth_live.launch config:="$DEPTH_CONFIG" ) > "$RUN/node.log" 2>&1 &
  if [ "$SIDE_STEREO" = "1" ]; then
    for side in ps sb; do
      ( eval "$RAFT_ENV"; exec roslaunch "$UAS/launch/stereo_depth_pair.launch" name:=stereo_depth_$side \
          config:="$UAS/launch/stereo_depth_blackfly_water_$side/stereo_depth_galene_water_$side.yaml" freespace_topic:="$SIDE_FS" ) > "$RUN/node_$side.log" 2>&1 &
    done
    log "side stereo depth nodes started (port, starboard; free space: ${SIDE_FS:-off})"
    # RViz views of the side left eyes, 2 Hz (raw 16 Hz mono 720x540 is ~50 Mbit/s each on the tether); port left eye = /cam_ps_right
    for cam in cam_ps_right cam_sb_left; do
      ( eval "$ROBOT_ENV"; exec rosrun topic_tools throttle messages /$cam/$cam 2 /$cam/view __name:=${cam}_view_throttle ) > "$RUN/throttle_$cam.log" 2>&1 &
    done
  fi
  ( eval "$ROBOT_ENV"; exec roslaunch "$GB/gbplanner_galene.launch" use_sim_time:=false $PLANNER_ARGS ) > "$RUN/planner.log" 2>&1 &
  if { [ "$MAP_SOURCE" = "sonar" ] && [ "$SONAR_SURFACE" = "1" ]; } || [ "$CBF_SONAR" = "1" ]; then
    SURF_ARGS=""; [ "$CBF_SONAR" = "1" ] && SURF_ARGS="_drop_unfiltered:=true"   # the CBF must never see an unfiltered scan
    ( eval "$ROBOT_ENV"; exec python3 "$UAS/sonar_surface_filter.py" __name:=sonar_surface_filter _input:="$SONAR_RAW" $SURF_ARGS ) > "$RUN/sonar_surface.log" 2>&1 &
    log "sonar_surface_filter started (/sonar/points_nosurface)"
  fi
  # CBF_SONAR in the stereo map mode: nothing else publishes the sonar TF (gbplanner_galene.launch does it only with use_sonar:=true);
  # same transform as its sonar_tf default (galene robot.launch imu_to_sonar_tf)
  if [ "$CBF_SONAR" = "1" ] && [ "$MAP_SOURCE" != "sonar" ]; then
    ( eval "$ROBOT_ENV"; exec rosrun tf static_transform_publisher 0.3 0.0 -0.05 0 0 3.14159 mimosa_body sonar_planner 10 __name:=tf_body_sonar_cbf ) \
      > "$RUN/tf_sonar_cbf.log" 2>&1 &
  fi
  if [ "$MAP_SOURCE" = "sonar" ] && [ "$SONAR_FREESPACE" = "1" ]; then
    ( eval "$ROBOT_ENV"; exec python3 "$UAS/sonar_freespace.py" __name:=sonar_freespace _input:="$SONAR_IN" _clip_window:="$SONAR_CLIP" _clip_margin:="$SONAR_CLIP_MARGIN" ) \
      > "$RUN/sonar_freespace.log" 2>&1 &
    log "sonar_freespace started (clip +-$SONAR_CLIP beams, margin $SONAR_CLIP_MARGIN m)"
  fi
  ( eval "$ROBOT_ENV"; exec rosrun topic_tools throttle messages /cam_front_left/cam_front_left 4 /cam_front_left/view __name:=live_view_throttle ) > "$RUN/throttle.log" 2>&1 &
  if ( source "$UAS/env.sh"; timeout -k 5 60 rostopic echo -n1 /mimosa_node/graph/transform > "$RUN/first_transform.txt" 2>&1 ); then
    log "MIMOSA transform seen, starting MSF"
    ( eval "$MSF_ENV"; exec roslaunch "$UAS/launch/msf_galene/msf_galene.launch" use_sim_time:=false ) > "$RUN/msf.log" 2>&1 &
  else
    log "MIMOSA never published graph/transform within 60 s: MSF NOT started (no planner odometry; see mimosa.log)"
  fi
  if [ "$CBF" = "1" ]; then
    ( eval "$ROBOT_ENV"; rosparam load "$UAS/launch/cbf_galene/bridge_galene.yaml" )
    CBF_ARGS="--tau $CBF_TAU --z-mode $CBF_Z_MODE"; [ "$CBF_DRY" = "1" ] && CBF_ARGS="$CBF_ARGS --dry-run"
    [ "$CBF_SONAR" = "1" ] && CBF_ARGS="$CBF_ARGS --sonar-cloud /sonar/points_nosurface --sonar-timeout $CBF_SONAR_TIMEOUT"
    ( eval "$ROBOT_ENV"; exec python3 "$UAS/cbf_adapter.py" $CBF_ARGS ) > "$RUN/cbf_adapter.log" 2>&1 &
    $CBF_COMPOSE up -d ros2_launch_ros1_bridge ros2_launch_cbf_galene > "$RUN/cbf_docker.log" 2>&1 && CBF_STARTED=1
    ( exec $CBF_COMPOSE logs -f --no-color ) >> "$RUN/cbf_docker.log" 2>&1 &
    [ "$CBF_STARTED" = "1" ] && log "CBF up: adapter (tau $CBF_TAU s$([ "$CBF_DRY" = "1" ] && echo ", DRY")$([ "$CBF_SONAR" = "1" ] && echo ", + sonar")), ros1_bridge, cbf_pc_selector, composite_cbf" \
      || log "CBF containers did NOT start (see cbf_docker.log)"
  fi
  sleep 8
  pgrep -x gbplanner_node >/dev/null && log "gbplanner_node running" || log "gbplanner_node NOT running (see planner.log)"
  ( eval "$ROBOT_ENV"; exec rosbag record -O "$RUN/out.bag" /rovio/odometry /mimosa_node/graph/odometry /msf_core/odometry /tf /tf_static \
      /mavros/local_position/pose /mavros/local_position/velocity_body /mavros/state /mavros/setpoint_raw/local /mavros/rc/out /mavros/statustext/recv \
      /gbplanner_path /vis/best_planning_paths /planner_bridge/target /planner_bridge/fence /planner_bridge/path_cmd $REC_EXTRA __name:=live_rec ) > "$RUN/rec.log" 2>&1 &
  # map recorder (2026-11-17): the planner's actual input cloud + poses, so a replay can rebuild exactly the live Voxblox map (no depth node).
  # Large (clouds at ~4 Hz): goes to the SSD, not runs/ (eMMC nearly full).
  MAPBAG="$HOME/ssd/rosbags/${LIVE_PLANNER_RUN}_map"
  ( eval "$ROBOT_ENV"; exec rosbag record --lz4 --split --size=2048 -o "$MAPBAG" /stereo/points2_filtered /stereo/freespace /vis/planning_graph \
      /msf_core/odometry /tf /tf_static __name:=map_rec ) > "$RUN/rec_map.log" 2>&1 &
  log "map recorder: ${MAPBAG}_*.bag"
else   # PLANNER=0: estimator topics + publish delays (as run_live_galene.sh did)
  sleep 5
  { echo "rovio_node: $(readlink -f /proc/$(pgrep -x rovio_node | head -1)/exe)"
    echo "mimosa_node: $(readlink -f /proc/$(pgrep -f lib/mimosa/mimosa_node | head -1)/exe)"; } > "$RUN/proc_paths.txt" 2>&1
  # NOT graph/path, graph/optimized_path: the whole path in every message, the bag grows with the square of the run time (288 MB in 79 s)
  ( eval "$ROBOT_ENV"; exec rosbag record --lz4 --split --size=2048 -o "$RUN/uas" __name:=live_rec \
      -e "/mimosa_node/graph/(odometry|transform|debug)|/rovio/odometry|/rovio/pcl|/rovio/dvl_beams/.*" ) > "$RUN/rec.log" 2>&1 &
  # PYTHONUNBUFFERED: otherwise rostopic's output sits in a buffer and the status line never sees it
  ( eval "$ROBOT_ENV"; export PYTHONUNBUFFERED=1; exec rostopic delay -w 20 /rovio/odometry ) > "$RUN/delay_rovio.log" 2>&1 &
  ( eval "$ROBOT_ENV"; export PYTHONUNBUFFERED=1; exec rostopic delay -w 20 /mimosa_node/graph/odometry ) > "$RUN/delay_mimosa.log" 2>&1 &
fi
TP=$(pgrep -f "lib/rovio/rovio_node|lib/mimosa/mimosa_node|lib/raft_stereo_ros/stereo_depth_node|lib/gbplanner/gbplanner_node|pose_sensor" | paste -sd,)   # includes the side depth nodes
top -b -d 1 -p "$TP" > "$RUN/top.log" 2>&1 &
tegrastats --interval 1000 > "$RUN/tegrastats.log" 2>&1 &
if [ "$PLANNER" = 1 ]; then
  log "stack up. Now start the bridge in another terminal (python3 galene_planner_bridge.py --out runs/$1/bridge$([ "$CBF" = "1" ] && echo " --cbf")$([ "$CBF_SONAR" = "1" ] && echo " --sonar-on")). Ctrl-C here stops the stack."
else
  log "estimators up, recording; Ctrl-C to stop"
fi

# --- status every 10 s ---
while true; do
  if [ "$PLANNER" = 0 ]; then
    sleep 10
    dr=$(grep "average delay" "$RUN/delay_rovio.log" | tail -1 | awk '{print $3}')
    dm=$(grep "average delay" "$RUN/delay_mimosa.log" | tail -1 | awk '{print $3}')
    log "delay rovio ${dr:-?} s, mimosa ${dm:-?} s, mimosa $(pgrep -f lib/mimosa/mimosa_node >/dev/null && echo up || echo DEAD), failed sync $(grep -c "Failed Synchronization" "$RUN/rovio.log")"
    continue
  fi
  R=$(timeout 3 rostopic hz -w 20 /rovio/odometry 2>/dev/null | grep -m1 "average rate" | awk '{print $3}')
  M=$(timeout 3 rostopic hz -w 20 /msf_core/odometry 2>/dev/null | grep -m1 "average rate" | awk '{print $3}')
  C=$(timeout 3 rostopic hz -w 5 /stereo/points2 2>/dev/null | grep -m1 "average rate" | awk '{print $3}')
  SIDE=""
  if [ "$SIDE_STEREO" = "1" ]; then
    P=$(timeout 3 rostopic hz -w 5 /stereo_ps/points2 2>/dev/null | grep -m1 "average rate" | awk '{print $3}')
    B=$(timeout 3 rostopic hz -w 5 /stereo_sb/points2 2>/dev/null | grep -m1 "average rate" | awk '{print $3}')
    SIDE=" | port ${P:-0} Hz | stbd ${B:-0} Hz"
  fi
  CB=""
  if [ "$CBF" = "1" ]; then
    K=$(timeout 3 rostopic hz -w 20 /cbf/cmd_acc_safe 2>/dev/null | grep -m1 "average rate" | awk '{print $3}')
    CB=" | cbf ${K:-0} Hz"
  fi
  log "rovio ${R:-0} Hz | msf ${M:-0} Hz | stereo cloud ${C:-0} Hz$SIDE | gbplanner $(pgrep -x gbplanner_node >/dev/null && echo up || echo DOWN)$CB"
  sleep 7
done
