# Shared by the galene shell scripts (sourced, not run): workspace paths, the environments to source, logging, private ROS masters,
# cleanup by master and the run watchdog. On galene the scripts and this file are copied flat into ~/galene_ws/uas/; in the repo it
# is scripts/galene/galene_common.sh. Each script sources it with:
#   . "$(dirname "$0")/galene_common.sh" 2>/dev/null || . "$(dirname "$0")/../galene/galene_common.sh" || exit 1

GALENE_WS=${GALENE_WS:-$HOME/galene_ws}
UAS=${UAS:-$GALENE_WS/uas}

# Environments, as strings for `( eval "$X_ENV"; exec ... )`: the robot workspace, plus the overlay's depth node or MSF.
# MIMOSA uses "$UAS/env.sh" instead.
ROBOT_ENV='source /opt/ros/noetic/setup.bash; source $HOME/galene_ws/devel/setup.bash'
RAFT_ENV="$ROBOT_ENV"'; source $HOME/galene_ws/uas/devel/raft_stereo_ros/setup.bash'
MSF_ENV="$ROBOT_ENV"'; for p in sensor_fusion_comm msf_timing msf_core msf_updates; do source $HOME/galene_ws/uas/devel/$p/setup.bash; done'

# log MSG...: timestamped line on stdout and in $RUN/info.txt
log() { echo "[$(date +%H:%M:%S)] $*" | tee -a "$RUN/info.txt"; }

# on_master PORT [PGREP_ARGS...]: own processes (optionally filtered by pgrep, e.g. -x gbplanner_node) whose environment has
# ROS_MASTER_URI=http://localhost:PORT, i.e. everything started for a private master. Never lists this shell ($$), the
# subshell running it, or the PIDs in $KEEP_PIDS.
on_master() {
  local port=$1 p; shift
  for p in $(pgrep -u "$(id -u)" "$@"); do
    case " $$ $BASHPID $KEEP_PIDS " in *" $p "*) continue ;; esac
    { tr "\0" "\n" < /proc/$p/environ; } 2>/dev/null | grep -qx "ROS_MASTER_URI=http://localhost:$port" && echo "$p"
  done
}

# start_private_master PORT DIR: roscore on PORT (log DIR/roscore.log, PID added to PIDS), waits for it, sets /use_sim_time true.
# ROS_MASTER_URI must already point at PORT.
start_private_master() {
  ( eval "$ROBOT_ENV"; exec roscore -p "$1" ) > "$2/roscore.log" 2>&1 & PIDS+=($!)
  ( eval "$ROBOT_ENV"; until rostopic list >/dev/null 2>&1; do sleep 0.5; done; rosparam set /use_sim_time true )
}

# descendants PID: all processes below PID
descendants() { ps -eo pid=,ppid= | awk -v root="$1" '{p[$1]=$2; id[NR]=$1} END{for(i=1;i<=NR;i++){x=id[i]; while(x in p){if(p[x]==root){print id[i]; break}; x=p[x]}}}'; }

# start_watchdog LIMIT PORT: after LIMIT s, stop the whole run: writes $RUN/timeout.txt (so no done.txt), INT then KILL to every
# descendant of this script and KILL to everything left on the private master PORT, then this script. Sets WD (cancel: kill "$WD").
start_watchdog() {
  local limit=$1 port=$2 main=$$
  ( sleep "$limit"
    echo "WATCHDOG: ${limit} s limit reached, stopping the run (no done.txt)" | tee -a "$RUN/info.txt" > "$RUN/timeout.txt"
    me=$BASHPID
    for p in $(descendants "$main"); do [ "$p" != "$me" ] && kill -INT "$p" 2>/dev/null; done
    sleep 10
    for p in $(descendants "$main"); do [ "$p" != "$me" ] && kill -KILL "$p" 2>/dev/null; done
    for p in $(KEEP_PIDS="$me" on_master "$port"); do kill -KILL "$p" 2>/dev/null; done
    kill -KILL "$main" 2>/dev/null ) >/dev/null 2>&1 & WD=$!
}

# stop_watchdog: cancel it (unless it already fired)
stop_watchdog() { [ -f "$RUN/timeout.txt" ] || { kill "$WD" 2>/dev/null; pkill -P "$WD" 2>/dev/null; }; }
true
