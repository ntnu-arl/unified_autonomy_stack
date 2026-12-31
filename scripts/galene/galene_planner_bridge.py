#!/usr/bin/env python3
"""GBPlanner -> ArduSub (MAVROS GUIDED) bridge for the first closed-loop pool test on galene (2026-11-15).

Run on galene, on the robot's master (11311), next to robot.launch (MAVROS, /relay rovio pose -> autopilot) and scripts/galene/run_live_planner_galene.sh
(ReAqROVIO, MIMOSA, MSF, stereo depth, Voxblox + GBPlanner). Needs planner_msgs (source ~/galene_ws/devel/setup.bash).

Frames
  planner : GBPlanner's world = MIMOSA's mimosa_map (pose /msf_core/odometry). MIMOSA's height drifts (REAQROVIO_INTEGRATION.md entry 36/37).
  local   : the autopilot's frame, /mavros/local_position/pose (ENU; xy from ReAqROVIO via /relay, z from the barometer).
  start   : origin = robot position when GUIDED is first seen, x = robot heading then (logged as start_uv / wp_start, for analysis only).
            The xy fence that was defined here was removed on 2026-11-16 (no xy limit; the pool walls are in the planner's map).
  planner -> local: at EVERY planner call, from the current pose in both frames (yaw difference of the body x axis + offset), xy only. This also
  absorbs MIMOSA's drift between calls. Planner heights are NOT used: the robot holds the depth it had when GUIDED started (+- depth_band).

Control (10 Hz): proportional velocity towards the current waypoint (<= max_speed), yaw rate towards the planner's heading (or the direction of travel),
depth hold by a small vz. Sent as MAVROS setpoint_raw/local, FRAME_BODY_NED, velocity + yaw rate (the command type of scripts/galene/mavros_guided_test.py).

Sequence: wait for the PILOT to arm + select GUIDED (the bridge never arms and never changes the mode) -> one 360 deg turn in place (maps free space;
GBPlanner returns no graph without it, sim entry 29) -> call /gbplanner -> fly the path -> call again ... up to --cycles, or --limit seconds.
Planner results (2026-12-04, sim entry 74): status 0 with 0 poses = local exploration exhausted (gbplanner resets its low-gain counter): call
again at once, no motion; 2 in a row = stop. Service error (e.g. "start not clear") = recovery: back up --backup m, look +-(--look-angle) deg and
back, replan (3 in a row = stop). --look-angle 0 gives the old full 360 deg turn instead. Stuck legs (PID and RL: moved < --stuck-dist and
turned < 20 deg in --stuck-time s) end the leg, then the same recovery and a replan.

Safety: setpoints only while armed AND GUIDED AND the local pose is fresh. Stops for good (one zero command, then silent) on: mode change (pilot takeover:
A = MANUAL, X = depth hold, LB = disarm), disarm, stale local pose, depth outside the band, a hung planner call, --limit, Ctrl-C.
--dry-run: no arming/GUIDED needed and NOTHING is published to MAVROS (logs + RViz only).
--sonar-on / --reset-map (2026-11-17): at script START, before waiting for GUIDED (start the bridge only after the robot was lifted to mission
depth): switch the sonar acoustics on and/or empty the Voxblox map (drops the floor echoes and lift clutter mapped in front of the robot, pool14);
the bridge does not start if a requested call fails. --min-settle: engage no earlier than this many s after those calls (robot holds meanwhile).

--controller rl (2026-11-17): the uw_rl_nav depth policy (rl_nav_policy.py from the uw_rl_nav repo, see RL_NAV_DEPLOY below) flies to the LAST pose of
each planner path at 20 Hz: depth image from --cloud (+ --free-cloud as free space) in the front-left camera frame, state from the MAVROS pose and
body velocity, goal in local; output body velocity + yaw rate. Depth (vz) stays the bridge's depth hold unless --rl-vz. Within --goal-hold of the
goal it switches to position hold (the pid controller on the goal, yaw frozen at the arrival heading: the policy tends to spin at the goal), holds
--hold-time s, then replans. Policy GRU / previous action / smoothing reset at every new goal. No extra speed cap (the policy's own
0.8 m/s, 69 deg/s; sim, closed loop: capping to 0.3 m/s or 15 deg/s raised collisions); --rl-max-yaw-rate adds a yaw-rate cap.
Goal heading (2026-12-18): policies trained with a goal heading (heading_obs target_yaw: step 10+; the 17-value UAS state, state_obs uas:
step 12, 13m) also get the yaw to arrive at (--rl-goal-yaw: travel = the bearing from the robot to the goal when the goal is set, default;
keep = the robot's heading then; with --goals a third value 'f,l,yaw_deg' sets it, relative to the start heading). The state comes from
rl_nav_policy.RlNavPolicy.state (any layout); with a goal heading the hold at the goal keeps that heading instead of freezing the yaw.
Depth image older than --depth-timeout: zero command until a fresh one. <out>/rl_depth.npz: the depth images the policy saw (4 Hz).
Image options (pool13 replay, results/fixes/06_rl_floor_band_reverted/): --band-down/--band-up turn floor/surface points into free space;
--unknown-free none|above|all decides what pixels without stereo information mean (large unknown areas made the policy reverse).
RViz: /planner_bridge/rl_depth (Image, the policy's 24x16 view x20), /planner_bridge/rl_markers (command arrow, goal hold circle).

RViz (frame of the planner = world): /planner_bridge/target (PoseStamped), /planner_bridge/path_cmd (Path, the waypoints actually flown).
Log: <out>/bridge.jsonl (events + 2 Hz samples incl. thruster outputs).

Usage (galene):  python3 galene_planner_bridge.py --out runs/<run>/bridge [--dry-run] [--cycles 8] [--max-speed 0.2]
                 python3 galene_planner_bridge.py --out runs/<run>/bridge --controller rl --policy <model name> [--robot galene] [--dry-run]

The policy code and models come from uw_rl_nav/deploy (repos/ws_uw_rl_nav.repos -> workspaces/ws_uw_rl_nav/src/uw_rl_nav);
UW_RL_NAV_DEPLOY overrides that folder. --policy is a model name in deploy/models or a path to an actor file; --robot names the
policy camera (intrinsics, mount, cloud frame) in deploy/robots.
"""
import argparse
import json
import math
import os
import signal
import sys
import threading
import time

import rospy
from geometry_msgs.msg import Point, PoseStamped, TwistStamped
from mavros_msgs.msg import PositionTarget, RCOut, State, StatusText
from nav_msgs.msg import Odometry, Path
from planner_msgs.srv import planner_srv, planner_srvRequest
from std_srvs.srv import SetBool, Trigger

ap = argparse.ArgumentParser()
ap.add_argument("--out", required=True, help="output folder (created)")
ap.add_argument("--dry-run", action="store_true", help="no armed/GUIDED needed, nothing published to MAVROS")
ap.add_argument("--cbf", action="store_true",
                help="send the commands through the UAS composite CBF safety filter: publish to /cbf/cmd_vel_nominal (scripts/galene/cbf_adapter.py "
                     "filters them and drives MAVROS) instead of /mavros/setpoint_raw/local; needs run_live_planner_galene.sh CBF=1. "
                     "Guard and stops unchanged (the adapter goes silent when the bridge does)")
ap.add_argument("--planner-odom", default="/msf_core/odometry", help="pose in the planner frame")
ap.add_argument("--planner-frame", default="world", help="frame_id for the RViz markers (= Voxblox world_frame)")
ap.add_argument("--cycles", type=int, default=8, help="max planner calls")
ap.add_argument("--limit", type=float, default=600.0, help="s after GUIDED: stop")
ap.add_argument("--wait", type=float, default=300.0, help="s to wait for armed + GUIDED")
ap.add_argument("--max-speed", type=float, default=0.2, help="m/s horizontal")
ap.add_argument("--kp", type=float, default=0.6, help="1/s, horizontal P gain on the waypoint error")
ap.add_argument("--max-yaw-rate", type=float, default=15.0, help="deg/s")
ap.add_argument("--kyaw", type=float, default=1.0, help="1/s, yaw P gain")
ap.add_argument("--reach", type=float, default=0.3, help="m: waypoint reached")
ap.add_argument("--min-step", type=float, default=0.4, help="m: drop path poses closer than this to the previous kept one")
ap.add_argument("--depth-band", type=float, default=0.2, help="m: stop if the depth leaves start depth +- this + 0.15")
ap.add_argument("--kz", type=float, default=0.5, help="1/s, depth-hold P gain")
ap.add_argument("--spin-rate", type=float, default=15.0, help="deg/s for the mapping turn (0 = no turn)")
ap.add_argument("--spin-backup", type=float, default=0.0,
                help="m: after each mapping turn, back up this far (heading kept), so the camera (mounted ahead of the turn axis) passes over "
                     "the unseen column at the robot centre: gbplanner rejects every edge whose box top face starts in unknown space (0 = off)")
ap.add_argument("--look-angle", type=float, default=30.0,
                help="deg: recovery after a failed plan or when stuck = back up --backup m, then turn this far left, right and back "
                     "(0 = the old full 360 deg mapping turn + --spin-backup); the 360 deg turn at the start is kept either way")
ap.add_argument("--backup", type=float, default=0.4, help="m: back-up distance of the recovery (heading kept; 0 = no back-up)")
ap.add_argument("--stuck-dist", type=float, default=0.15,
                help="m: a leg is stuck when the robot moved less than this and turned < 20 deg in --stuck-time s (0 = off)")
ap.add_argument("--stuck-time", type=float, default=8.0, help="s: window of the stuck check")
ap.add_argument("--use-path-yaw", type=int, default=1, help="1: fly the planner's heading, 0: face the direction of travel")
ap.add_argument("--pose-timeout", type=float, default=0.5, help="s: local pose older than this = stop")
ap.add_argument("--plan-timeout", type=float, default=40.0, help="s: planner call longer than this = stop")
ap.add_argument("--sonar-on", action="store_true",
                help="at script start (robot already lifted): switch the sonar acoustics on (keep them off while the robot sits on the floor)")
ap.add_argument("--reset-map", action="store_true", help="at script start: empty the planner's Voxblox map (drops floor/lift clutter)")
ap.add_argument("--min-settle", type=float, default=5.0,
                help="s: with --sonar-on/--reset-map, engage no earlier than this after those calls (the map refills meanwhile)")
ap.add_argument("--sonar-srv", default="/sonar3d_driver/set_acoustics_enabled", help="std_srvs/SetBool")
ap.add_argument("--reset-srv", default="/reset_map", help="std_srvs/Trigger of gbplanner_node (rrg.cpp)")
ap.add_argument("--controller", choices=("pid", "rl"), default="pid", help="pid: waypoints + P control; rl: depth policy to the path's end")
ap.add_argument("--policy", default="", help="rl: model name in uw_rl_nav deploy/models, or an actor file path")
ap.add_argument("--goal-hold", type=float, default=0.5,
                help="rl: m from the goal: switch to position hold (yaw frozen). 0.5 since 2026-12-04 (was 0.3; = the step 8 training radius)")
ap.add_argument("--goals", default="",
                help="fixed goals instead of the planner (2026-11-18): 'f1,l1[,yaw1];f2,l2;...' in m forward / left of the robot's pose and "
                     "heading when GUIDED engages; flown in order with --controller (rl: policy to each goal, then --hold-time; "
                     "pid: P control to each goal within --reach; a goal not reached in time: hold in place, not at the goal), then position hold until Ctrl-C/--limit")
ap.add_argument("--hold-time", type=float, default=2.5, help="rl: s of position hold at the goal before the next planner call")
ap.add_argument("--rl-max-yaw-rate", type=float, default=0.0, help="rl: deg/s extra cap on the yaw rate (0 = the policy's own limit)")
ap.add_argument("--rl-near", type=float, default=0.0,
                help="rl: m; when the nearest stereo point in the policy's depth image is closer, cap the yaw rate to --rl-near-yaw-rate "
                     "and the horizontal speed to --rl-near-speed (turning in place next to a wall swings nose / tail into it). 0 = off")
ap.add_argument("--rl-near-yaw-rate", type=float, default=15.0, help="rl: deg/s yaw-rate cap within --rl-near")
ap.add_argument("--rl-near-speed", type=float, default=0.25, help="rl: m/s horizontal-speed cap within --rl-near")
ap.add_argument("--rl-follow-path", type=float, default=0.0,
                help="rl: m lookahead: the policy's goal is a point this far ahead along the planner path (projected from the robot, only moves forward), "
                     "the path's end once within reach; position hold at the END as before. 0 = off: goal = the path's last pose. "
                     "Policy memory is kept while the point moves (new_goal only per path).")
ap.add_argument("--rl-follow-window", type=float, default=0.0,
                help="rl, with --rl-follow-path: m of path ahead of the current progress searched for the robot's projection (0 = "
                     "the lookahead + 0.5 m). Never the whole rest of the path: on an out-and-back path the return part passes close to "
                     "the outbound part, and the nearest point of it made the progress jump there and skip the far end")
ap.add_argument("--rl-passby", type=float, default=0.0,
                help="rl: m: also switch to position hold (as at --goal-hold) once the robot was within this of the goal and the distance grows "
                     "again by > 5 cm: a near miss is held and pulled back by the P controller instead of the policy circling back (sim "
                     "2026-12-04: first passes 0.33-0.62 m off, then loops). 0 = off")
ap.add_argument("--rl-follow-segments", type=float, default=0.0,
                help="rl: m: split the planner path into evenly spaced waypoints at most this far apart (spacing = length / ceil(length / this)); "
                     "the policy gets the current waypoint as a FIXED goal (as in training), switches to the next within --rl-seg-switch m "
                     "without stopping; position hold at the last one as before. Policy memory kept at the switches. 0 = off "
                     "(instead of --rl-follow-path, whose moving goal made the policy arrive fast and loop, sim 2026-12-04)")
ap.add_argument("--rl-seg-min", type=float, default=2.0,
                help="rl, --rl-follow-segments: m: minimum spacing; if the even split is shorter, one segment fewer (spacing then above the max)")
ap.add_argument("--rl-seg-switch", type=float, default=1.0,
                help="rl, --rl-follow-segments: m from an intermediate waypoint: next waypoint (1.0 = before the policy's near-goal slowdown)")
ap.add_argument("--rl-follow-handover", type=float, default=0.0,
                help="rl, with --rl-follow-path: m: once the path's end is this close (straight line), the policy's goal is the path's end "
                     "(e.g. 3.0 = the policy's goal clip): it sees the real goal early enough to slow down (with only the 1.5 m lookahead it "
                     "arrived at ~0.47 m/s within 1 m and passed 4 of 7 goals, sim 2026-12-04). 0 = off")
ap.add_argument("--rl-goal-yaw", choices=("travel", "keep"), default="travel",
                help="rl, policies with a goal heading (step 10+): travel = bearing from the robot to the goal when it is set; keep = the "
                     "robot's heading then (a --goals entry 'f,l,yaw_deg' overrides, yaw relative to the start heading)")
ap.add_argument("--rl-vz", action="store_true", help="rl: use the policy's vz (default: the bridge's depth hold)")
ap.add_argument("--rl-device", default="cpu", help="rl: torch device (cpu leaves the GPU to the depth node)")
ap.add_argument("--robot", default="galene", help="rl: robot in uw_rl_nav deploy/robots (policy camera: intrinsics, mount, frame), or a yaml path")
ap.add_argument("--cloud", default="/stereo/points2", help="rl: obstacle points, in the robot camera's frame (--robot)")
ap.add_argument("--free-cloud", default="/stereo/freespace", help="rl: free-space rays, same frame ('' = off: pixels without points read invalid)")
ap.add_argument("--depth-timeout", type=float, default=1.0, help="rl: s: depth image older than this = zero command")
ap.add_argument("--band-down", type=float, default=0.0, help="rl: m: points lower than this below the robot count as free (floor; 0 = off)")
ap.add_argument("--band-up", type=float, default=0.0, help="rl: m: points higher than this above the robot count as free (surface; 0 = off)")
ap.add_argument("--unknown-free", choices=("none", "above", "all"), default="none",
                help="rl: pixels without stereo information: none = unknown (-1), above = free if the ray points upward, all = free "
                     "(pool13 replay: unknown areas make the policy reverse; 'all' also hides walls closer than the stereo minimum, 0.5 m)")
a = ap.parse_args(rospy.myargv()[1:])
if a.controller == "rl" and not a.policy:
    ap.error("--controller rl needs --policy")
os.makedirs(a.out, exist_ok=True)

rospy.init_node("galene_planner_bridge", anonymous=True, disable_signals=True)
S = {"state": None, "lp": None, "lp_t": 0.0, "po": None, "po_t": 0.0, "vel": None, "rc": None}
rospy.Subscriber("/mavros/state", State, lambda m: S.__setitem__("state", m))
rospy.Subscriber("/mavros/local_position/pose", PoseStamped, lambda m: S.update(lp=m, lp_t=time.time()))
rospy.Subscriber("/mavros/local_position/velocity_body", TwistStamped, lambda m: S.__setitem__("vel", m))
rospy.Subscriber("/mavros/rc/out", RCOut, lambda m: S.__setitem__("rc", list(m.channels)))
rospy.Subscriber(a.planner_odom, Odometry, lambda m: S.update(po=m, po_t=time.time()))
pub = rospy.Publisher("/mavros/setpoint_raw/local", PositionTarget, queue_size=10)
pub_cbf = rospy.Publisher("/cbf/cmd_vel_nominal", PositionTarget, queue_size=10)   # --cbf: nominal command to scripts/galene/cbf_adapter.py
pub_target = rospy.Publisher("/planner_bridge/target", PoseStamped, queue_size=2, latch=True)
pub_path = rospy.Publisher("/planner_bridge/path_cmd", Path, queue_size=2, latch=True)
logf = open(os.path.join(a.out, "bridge.jsonl"), "a")
lock = threading.Lock()


def L(**kw):
    kw["t"] = round(time.time(), 3)
    with lock:
        logf.write(json.dumps(kw) + "\n")
        logf.flush()


def say(msg):
    print("[%s] %s" % (time.strftime("%H:%M:%S"), msg), flush=True)


rospy.Subscriber("/mavros/statustext/recv", StatusText, lambda m: (say("STATUSTEXT %d %s" % (m.severity, m.text)),
                                                                      L(event="statustext", severity=m.severity, text=m.text)))
STOP = {"why": None}

# ---------------- rl: policy + depth image ----------------
def _find_rl_nav_deploy():
    """uw_rl_nav/deploy: UW_RL_NAV_DEPLOY, else workspaces/ws_uw_rl_nav/src/uw_rl_nav/deploy in the first folder above this script that has it
    (the stack root in the repo, scripts/galene/; ~/galene_ws/uas on galene, where the scripts are copied flat)."""
    if os.environ.get("UW_RL_NAV_DEPLOY"):
        return os.environ["UW_RL_NAV_DEPLOY"]
    d = os.path.dirname(os.path.abspath(__file__))
    for _ in range(4):
        c = os.path.join(d, "workspaces", "ws_uw_rl_nav", "src", "uw_rl_nav", "deploy")
        if os.path.isdir(c):
            return c
        d = os.path.dirname(d)
    raise SystemExit("uw_rl_nav deploy/ not found above %s: import repos/ws_uw_rl_nav.repos or set UW_RL_NAV_DEPLOY" % os.path.abspath(__file__))


RL = {"img": None, "stamp": 0.0, "free": None, "free_stamp": 0.0, "pts_stamp": -1.0, "pts": None, "n_pts": 0, "n_free": 0,
      "imgs": [], "img_t": []}
if a.controller == "rl":
    import numpy as np
    from sensor_msgs.msg import PointCloud2
    RL_NAV_DEPLOY = _find_rl_nav_deploy()
    sys.path.insert(0, os.path.join(RL_NAV_DEPLOY, "scripts"))
    import rl_nav_policy as RLP
    POL = RLP.RlNavPolicy(a.policy, device=a.rl_device)
    PM = POL.meta
    CAMERA = RLP.Camera.from_robot(a.robot)
    GOAL_HEADING = PM.get("heading_obs", "world") == "target_yaw" or PM.get("state_obs", "default") == "uas"
    CAM = CAMERA.block()

    cloud_xyz = RLP.cloud_xyz

    from sensor_msgs.msg import Image
    from visualization_msgs.msg import Marker, MarkerArray
    pub_rl_img = rospy.Publisher("/planner_bridge/rl_depth", Image, queue_size=1)
    pub_rl_mk = rospy.Publisher("/planner_bridge/rl_markers", MarkerArray, queue_size=1)
    _RAMP = np.array([[196, 59, 36], [232, 150, 52], [238, 214, 120], [92, 156, 168], [38, 72, 120]], np.float32)

    def publish_depth_image(img):
        """RViz: the policy's 24x16 image, scaled x20, coloured as the replay viewer (near red .. far blue, free pale blue, unknown grey)."""
        v = np.clip(img, 0.0, 1.0) * 4.0
        k = np.minimum(v.astype(int), 3)
        rgb = _RAMP[k] + (v - k)[..., None] * (_RAMP[k + 1] - _RAMP[k])
        rgb[img < 0] = (185, 179, 168)
        rgb = np.repeat(np.repeat(rgb.astype(np.uint8), 20, 0), 20, 1)
        m = Image()
        m.header.stamp, m.header.frame_id = rospy.Time.now(), CAMERA.frame
        m.height, m.width, m.encoding, m.step = rgb.shape[0], rgb.shape[1], "rgb8", rgb.shape[1] * 3
        m.data = rgb.tobytes()
        pub_rl_img.publish(m)

    def rebuild():
        free = RL["free"] if (RL["free"] is not None and abs(RL["free_stamp"] - RL["pts_stamp"]) < 0.15) else None
        obst, q = RL["pts"], S["lp"].pose.orientation if S["lp"] is not None else None
        qa = (q.x, q.y, q.z, q.w) if q is not None else (0.0, 0.0, 0.0, 1.0)
        if a.band_down > 0 or a.band_up > 0:                 # floor / surface points -> free (depth is held by the bridge)
            obst, banned = RLP.height_band(obst, qa, CAMERA, a.band_down, a.band_up)
            free = banned if free is None else np.concatenate([free, banned])
        uf = {"none": False, "all": True}.get(a.unknown_free)
        if uf is None:                                       # "above": unknown pixels looking upward = open water
            uf = RLP.rays_above(CAMERA, PM["periph_h"], PM["periph_w"], qa, 0.0)
        img = RLP.depth_image(obst, free, CAM, PM["periph_h"], PM["periph_w"], PM["max_depth"], PM["depth_invalid"], unknown_free=uf,
                              median=PM.get("median_kernel", 0))
        with lock:
            RL.update(img=img, stamp=RL["pts_stamp"])
        publish_depth_image(img)

    def on_cloud(m):
        RL.update(pts=cloud_xyz(m), pts_stamp=m.header.stamp.to_sec())
        RL["n_pts"] = len(RL["pts"])
        rebuild()

    def on_free(m):
        RL.update(free=cloud_xyz(m), free_stamp=m.header.stamp.to_sec())
        RL["n_free"] = len(RL["free"])
        if RL["pts"] is not None and abs(RL["free_stamp"] - RL["pts_stamp"]) < 0.15:   # free space came after its points
            rebuild()

    rospy.Subscriber(a.cloud, PointCloud2, on_cloud, queue_size=1, buff_size=2 ** 24)
    if a.free_cloud:
        rospy.Subscriber(a.free_cloud, PointCloud2, on_free, queue_size=1, buff_size=2 ** 24)
signal.signal(signal.SIGINT, lambda *_: STOP.__setitem__("why", "ctrl-c"))
signal.signal(signal.SIGTERM, lambda *_: STOP.__setitem__("why", "sigterm"))


def wrap(x):
    return math.atan2(math.sin(x), math.cos(x))


def yaw_of(q):
    """Heading of the body x axis projected on the horizontal plane (valid for any roll; same body frame in both estimators)."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return math.atan2(2 * (x * y + z * w), 1 - 2 * (y * y + z * z))


def lp_xyz_yaw():
    p = S["lp"].pose
    return p.position.x, p.position.y, p.position.z, yaw_of(p.orientation)


def po_xyz_yaw():
    p = S["po"].pose.pose
    return p.position.x, p.position.y, p.position.z, yaw_of(p.orientation)


# ---------------- frames ----------------
START = {}   # x0, y0, z0, yaw0 in local
TF = {}      # planner -> local: dpsi, (px, py) planner ref, (lx, ly) local ref


def set_tf():
    px, py, _, pyaw = po_xyz_yaw()
    lx, ly, _, lyaw = lp_xyz_yaw()
    TF.update(dpsi=wrap(lyaw - pyaw), p=(px, py), l=(lx, ly))
    return TF


def p2l(x, y):
    c, s = math.cos(TF["dpsi"]), math.sin(TF["dpsi"])
    dx, dy = x - TF["p"][0], y - TF["p"][1]
    return TF["l"][0] + c * dx - s * dy, TF["l"][1] + s * dx + c * dy


def l2p(x, y):
    c, s = math.cos(TF["dpsi"]), math.sin(TF["dpsi"])
    dx, dy = x - TF["l"][0], y - TF["l"][1]
    return TF["p"][0] + c * dx + s * dy, TF["p"][1] - s * dx + c * dy


def to_start(x, y):
    c, s = math.cos(START["yaw0"]), math.sin(START["yaw0"])
    dx, dy = x - START["x0"], y - START["y0"]
    return c * dx + s * dy, -s * dx + c * dy


# ---------------- control thread ----------------
CMD = {"mode": "hold", "wp": None, "yaw": None, "spin_left": 0.0, "spin_dir": 1.0, "goal": None}   # hold | goto | spin | rl
ACTIVE = {"on": False}


def setpoint(vx, vy, vz, wz):
    """Body FLU velocity (m/s) + yaw rate (rad/s, + = left/CCW). --cbf: to cbf_adapter.py instead of MAVROS (also in --dry-run,
    marked frame_id "dry_run" so the adapter only previews it)."""
    if a.dry_run and not a.cbf:
        return
    m = PositionTarget()
    m.header.stamp = rospy.Time.now()
    m.header.frame_id = "dry_run" if a.dry_run else ""
    m.coordinate_frame = PositionTarget.FRAME_BODY_NED
    m.type_mask = (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ | PositionTarget.IGNORE_AFX
                   | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ | PositionTarget.IGNORE_YAW)
    m.velocity.x, m.velocity.y, m.velocity.z = vx, vy, vz
    m.yaw_rate = wz
    (pub_cbf if a.cbf else pub).publish(m)


def guard():
    if STOP["why"]:
        return STOP["why"]
    st = S["state"]
    if st is None or not st.connected:
        return "mavros not connected"
    if S["lp"] is None or time.time() - S["lp_t"] > a.pose_timeout:
        return "local position stale (vision pose lost?)"
    if not a.dry_run:
        if not st.armed:
            return "disarmed"
        if st.mode != "GUIDED":
            return "mode changed to %s (pilot takeover)" % st.mode
    if START:
        x, y, z, _ = lp_xyz_yaw()
        if abs(z - START["z0"]) > a.depth_band + 0.15:
            return "depth left the band (dz=%.2f)" % (z - START["z0"])
        if time.time() - START["t0"] > a.limit:
            return "time limit %.0f s" % a.limit
    return None


def publish_rl_markers(gx, gy, sp):
    """RViz (planner frame): policy command arrow (2 s of motion, from the MSF pose) and the goal's hold circle."""
    px, py, pz, pyaw = po_xyz_yaw()
    vx, vy = sp[0], sp[1]
    c, s = math.cos(pyaw), math.sin(pyaw)
    ma, now = MarkerArray(), rospy.Time.now()
    arr = Marker()
    arr.header.frame_id, arr.header.stamp, arr.ns, arr.id, arr.type, arr.action = a.planner_frame, now, "rl_cmd", 0, Marker.ARROW, Marker.ADD
    p0, p1 = Point(), Point()
    p0.x, p0.y, p0.z = px, py, pz
    p1.x, p1.y, p1.z = px + 2.0 * (c * vx - s * vy), py + 2.0 * (s * vx + c * vy), pz
    arr.points = [p0, p1]
    arr.scale.x, arr.scale.y, arr.scale.z = 0.05, 0.12, 0.15
    arr.color.r, arr.color.g, arr.color.b, arr.color.a = 0.06, 0.49, 0.55, 1.0
    arr.lifetime = rospy.Duration(1.0)
    gpx, gpy = l2p(gx, gy)
    cyl = Marker()
    cyl.header.frame_id, cyl.header.stamp, cyl.ns, cyl.id, cyl.type, cyl.action = a.planner_frame, now, "rl_goal", 0, Marker.CYLINDER, Marker.ADD
    cyl.pose.position.x, cyl.pose.position.y, cyl.pose.position.z, cyl.pose.orientation.w = gpx, gpy, pz, 1.0
    cyl.scale.x = cyl.scale.y = 2.0 * a.goal_hold
    cyl.scale.z = 0.05
    cyl.color.r, cyl.color.g, cyl.color.b, cyl.color.a = 0.23, 0.54, 0.24, 0.5
    cyl.lifetime = rospy.Duration(1.0)
    ma.markers = [arr, cyl]
    pub_rl_mk.publish(ma)


def carrot(x, y):
    """--rl-follow-path: project (x, y) on CMD["path"] (local polyline) from the last progress on, return the point a.rl_follow_path further
    along it (the end if the path is shorter). Progress (segment index + fraction) only moves forward, and only within
    --rl-follow-window m of path ahead of it (not the nearest point of the whole rest: an out-and-back path would skip its far end)."""
    P, (k0, f0) = CMD["path"], CMD["prog"]
    if a.rl_follow_handover > 0 and math.hypot(P[-1][0] - x, P[-1][1] - y) < a.rl_follow_handover:
        if not CMD.get("handed_over"):
            CMD["handed_over"] = True
            L(event="rl_handover", dist=round(math.hypot(P[-1][0] - x, P[-1][1] - y), 2))
        return P[-1]
    win = a.rl_follow_window if a.rl_follow_window > 0 else a.rl_follow_path + 0.5
    best = (float("inf"), k0, f0)
    s0 = 0.0                                              # path length from the progress point to the start of segment k
    for k in range(k0, len(P) - 1):
        (ax, ay), (bx, by) = P[k], P[k + 1]
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        sl = math.sqrt(L2)
        f = 0.0 if L2 < 1e-9 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
        lo = f0 if k == k0 else 0.0                       # not behind the progress
        hi = 1.0 if sl < 1e-9 else min(1.0, lo + (win - s0) / sl) if k == k0 else min(1.0, (win - s0) / sl)
        f = min(max(f, lo), hi)
        d = math.hypot(ax + f * dx - x, ay + f * dy - y)
        if d < best[0]:
            best = (d, k, f)
        s0 += sl * (1.0 - f0) if k == k0 else sl
        if s0 >= win:
            break
    _, k, f = best
    CMD["prog"] = (k, f)
    rem = a.rl_follow_path
    (ax, ay), (bx, by) = P[k], P[k + 1]
    px, py = ax + f * (bx - ax), ay + f * (by - ay)
    while True:
        seg = math.hypot(P[k + 1][0] - px, P[k + 1][1] - py)
        if rem <= seg:
            t = rem / seg if seg > 1e-9 else 0.0
            return px + t * (P[k + 1][0] - px), py + t * (P[k + 1][1] - py)
        rem -= seg
        k += 1
        if k >= len(P) - 1:
            return P[-1]
        px, py = P[k]


def set_goal_yaw(gx, gy, yaw_override=None):
    """CMD["goal_yaw"] (local ENU yaw, rad) for policies with a goal heading: the override, else per --rl-goal-yaw."""
    x, y, _, yaw = lp_xyz_yaw()
    if yaw_override is not None:
        CMD["goal_yaw"] = yaw_override
    elif a.rl_goal_yaw == "keep" or math.hypot(gx - x, gy - y) < 1e-3:
        CMD["goal_yaw"] = yaw
    else:
        CMD["goal_yaw"] = math.atan2(gy - y, gx - x)
    return CMD["goal_yaw"]


def rl_step(x, y, z, yaw):
    """One policy step towards CMD["goal"] (local; with --rl-follow-path the lookahead point on CMD["path"]). Returns body FLU (vx, vy, vz, wz)
    and a log dict; switches to hold near the goal (the path's END)."""
    fx, fy = CMD["goal"]                                     # final goal: hold check
    segs = CMD.get("segs")
    if segs:                                                 # --rl-follow-segments: fixed intermediate goals
        i = CMD["seg_i"]
        if i < len(segs) - 1 and math.hypot(segs[i][0] - x, segs[i][1] - y) < a.rl_seg_switch:
            CMD["seg_i"] = i = i + 1
            if i == len(segs) - 1 and CMD.get("final_yaw") is not None:
                CMD["goal_yaw"] = CMD["final_yaw"]
            L(event="rl_segment", i=i, of=len(segs), wp=[round(q, 3) for q in segs[i]])
        gx, gy = segs[i]
    else:
        gx, gy = carrot(x, y) if CMD.get("path") else (fx, fy)   # what the policy steers to
    dist = math.hypot(fx - x, fy - y)
    dmin = CMD.get("dmin", float("inf"))
    CMD["dmin"] = min(dmin, dist)
    if a.rl_passby > 0 and dmin < a.rl_passby and dist > dmin + 0.05:   # near miss: hold now (P control brings it back)
        CMD.update(mode="goto", wp=(fx, fy), yaw=CMD.get("goal_yaw") if GOAL_HEADING and CMD.get("goal_yaw") is not None else yaw)
        L(event="goal_passby", dist=round(dist, 3), closest=round(dmin, 3), yaw_deg=round(math.degrees(yaw), 1))
        say("passed the goal %.2f m off: position hold" % dmin)
        return None, {}
    if dist < a.goal_hold:                                   # position hold at the goal, yaw frozen (no spinning)
        CMD.update(mode="goto", wp=(fx, fy), yaw=CMD.get("goal_yaw") if GOAL_HEADING and CMD.get("goal_yaw") is not None else yaw)
        L(event="goal_hold", dist=round(dist, 3), yaw_deg=round(math.degrees(yaw), 1))
        say("goal within %.2f m: position hold" % dist)
        return None, {}
    with lock:
        img, stamp = RL["img"], RL["stamp"]
    age = rospy.Time.now().to_sec() - stamp if img is not None else float("inf")
    if age > a.depth_timeout:
        return (0.0, 0.0, 0.0, 0.0), dict(depth_age=None if img is None else round(age, 2), stale=True)
    t0 = time.time()
    q, v = S["lp"].pose.orientation, S["vel"]
    vel = (v.twist.linear.x, v.twist.linear.y, v.twist.linear.z) if v else (0.0, 0.0, 0.0)
    om = (v.twist.angular.x, v.twist.angular.y, v.twist.angular.z) if v else (0.0, 0.0, 0.0)
    st = POL.state((x, y, z), (q.x, q.y, q.z, q.w), (gx, gy, START["z0"]), vel, om, goal_yaw=CMD.get("goal_yaw"), ros=True)
    act = POL.act(POL.build_obs(img, st, CAM))
    vx, vy, vz, wz = RLP.frd_to_flu_cmd(POL.setpoint(act))
    sp = (vx, vy, vz, wz)
    if a.rl_max_yaw_rate > 0:
        vx, vy, vz, wz = RLP.limit_speed(vx, vy, vz, wz, 1e9,
                                         math.radians(a.rl_max_yaw_rate) if a.rl_max_yaw_rate > 0 else 1e9)
    near = None
    if a.rl_near > 0:                                        # obstacle close in the policy's image: slow turns and speed
        valid = img[img >= 0]
        near = float(valid.min()) * PM["max_depth"] if valid.size else float("inf")
        if near < a.rl_near:
            vx, vy, vz, wz = RLP.limit_speed(vx, vy, vz, wz, a.rl_near_speed, math.radians(a.rl_near_yaw_rate))
    if len(RL["img_t"]) == 0 or stamp != RL["img_t"][-1]:   # keep each depth image once (what the policy saw)
        RL["imgs"].append(img)
        RL["img_t"].append(stamp)
    RL["tick"] = RL.get("tick", 0) + 1
    if RL["tick"] % 4 == 0:                                  # RViz markers at 5 Hz
        publish_rl_markers(gx, gy, sp)
    return (vx, vy, vz, wz), dict(act=[round(float(q_), 3) for q_ in act], sp_flu=[round(q_, 3) for q_ in sp], dist=round(dist, 2),
                                  **({"carrot": [round(gx, 3), round(gy, 3)]} if (CMD.get("path") or segs) else {}),
                                  depth_age=round(age, 2), unknown=round(float((img < 0).mean()), 2),
                                  **({"near": round(near, 2)} if near is not None else {}), step_ms=round((time.time() - t0) * 1e3, 1))


def control_loop():
    last_sample = 0.0
    rate = 0.05 if a.controller == "rl" else 0.1
    rl_log = {}
    while not STOP["why"]:
        t = time.time()
        if ACTIVE["on"]:
            why = guard()
            if why:
                STOP["why"] = why
                break
            x, y, z, yaw = lp_xyz_yaw()
            vx_l = vy_l = 0.0
            wz = 0.0
            mode, rl_out = CMD["mode"], None              # one snapshot per tick (the fly thread changes CMD)
            if mode == "rl" and CMD["goal"] is not None:
                rl_out, rl_log = rl_step(x, y, z, yaw)    # None: switched to position hold this tick
            elif mode == "goto" and CMD["wp"] is not None:
                ex, ey = CMD["wp"][0] - x, CMD["wp"][1] - y
                vx_l, vy_l = a.kp * ex, a.kp * ey
                n = math.hypot(vx_l, vy_l)
                if n > a.max_speed:
                    vx_l, vy_l = vx_l * a.max_speed / n, vy_l * a.max_speed / n
                tyaw = CMD["yaw"] if CMD["yaw"] is not None else (math.atan2(ey, ex) if math.hypot(ex, ey) > 0.1 else yaw)
                yerr = wrap(tyaw - yaw)
                wz = max(-math.radians(a.max_yaw_rate), min(math.radians(a.max_yaw_rate), a.kyaw * yerr))
                if abs(yerr) > math.radians(45):   # turn first, creep meanwhile
                    vx_l, vy_l = 0.3 * vx_l, 0.3 * vy_l
            elif mode == "spin":
                wz = math.radians(a.spin_rate) * CMD["spin_dir"]   # +1 = left (CCW, ENU yaw up)
                CMD["spin_left"] -= a.spin_rate * rate
                if CMD["spin_left"] <= 0:
                    CMD["mode"] = "hold"
            vz = max(-0.15, min(0.15, a.kz * (START["z0"] - z)))
            if mode == "rl":                              # policy output is already body FLU
                vbx, vby, vz_rl, wz = rl_out if rl_out is not None else (0.0, 0.0, 0.0, 0.0)
                if a.rl_vz and rl_out is not None:
                    vz = vz_rl
            else:
                rl_log = {}
                c, s = math.cos(yaw), math.sin(yaw)      # local ENU -> body FLU
                vbx, vby = c * vx_l + s * vy_l, -s * vx_l + c * vy_l
            setpoint(vbx, vby, vz, wz)
            if t - last_sample > 0.5:
                last_sample = t
                v = S["vel"]
                L(event="sample", mode_cmd=mode, pos=[round(x, 3), round(y, 3), round(z, 3)], yaw_deg=round(math.degrees(yaw), 1),
                  start_uv=[round(q, 3) for q in to_start(x, y)], cmd_body=[round(vbx, 3), round(vby, 3), round(vz, 3), round(math.degrees(wz), 1)],
                  vel_body=[round(q, 3) for q in (v.twist.linear.x, v.twist.linear.y, v.twist.linear.z)] if v else None,
                  wp=[round(q, 3) for q in CMD["wp"]] if CMD["wp"] else None, rc_out=S["rc"][:8] if S["rc"] else None,
                  ap_mode=S["state"].mode if S["state"] else None, **({"rl": rl_log} if rl_log else {}))
        time.sleep(max(0.0, rate - (time.time() - t)))
    if ACTIVE["on"] and S["state"] is not None and S["state"].mode == "GUIDED":
        for _ in range(3):
            setpoint(0.0, 0.0, 0.0, 0.0)
            time.sleep(0.05)
    say("STOPPED: %s" % STOP["why"])
    L(event="stop", why=STOP["why"], mode=S["state"].mode if S["state"] else None, armed=S["state"].armed if S["state"] else None)


def sleep_until(cond, timeout):
    t0 = time.time()
    while not STOP["why"] and not cond() and time.time() - t0 < timeout:
        time.sleep(0.1)
    return cond()


def wait_leg(cond, timeout):
    """sleep_until for a flight leg, plus the stuck check: 'ok' | 'timeout' | 'stuck' | 'stop'."""
    t0 = time.time()
    hist = []                                          # (t, x, y, yaw) at 0.1 s
    while not STOP["why"] and not cond() and time.time() - t0 < timeout:
        t = time.time()
        x, y, _, yaw = lp_xyz_yaw()
        hist.append((t, x, y, yaw))
        if a.stuck_dist > 0 and t - t0 > a.stuck_time:
            while hist and hist[0][0] < t - a.stuck_time:
                hist.pop(0)
            moved = max(math.hypot(x - h[1], y - h[2]) for h in hist)
            turned = max(abs(wrap(yaw - h[3])) for h in hist)
            if moved < a.stuck_dist and turned < math.radians(20):
                L(event="stuck", moved=round(moved, 3), turned_deg=round(math.degrees(turned), 1), window=a.stuck_time,
                  pos=[round(x, 3), round(y, 3)], mode_cmd=CMD["mode"])
                say("STUCK: moved %.2f m and turned %.0f deg in %.0f s" % (moved, math.degrees(turned), a.stuck_time))
                return "stuck"
        time.sleep(0.1)
    if cond():
        return "ok"
    return "stop" if STOP["why"] else "timeout"


def turn(deg):
    """turn in place by deg (+ = left) at --spin-rate (open loop on the commanded rate, as the 360 deg turn)."""
    CMD.update(mode="spin", wp=None, yaw=None, spin_left=abs(deg), spin_dir=1.0 if deg >= 0 else -1.0)
    sleep_until(lambda: CMD["mode"] != "spin", abs(deg) / a.spin_rate + 10)


def backup(dist, event):
    x, y, _, yaw = lp_xyz_yaw()
    wp = (x - dist * math.cos(yaw), y - dist * math.sin(yaw))
    say("backing up %.2f m" % dist)
    L(event=event, start=[round(x, 3), round(y, 3)], wp=[round(q, 3) for q in wp])
    CMD.update(mode="goto", wp=wp, yaw=yaw)
    sleep_until(lambda: math.hypot(wp[0] - lp_xyz_yaw()[0], wp[1] - lp_xyz_yaw()[1]) < 0.08, dist / max(a.max_speed, 0.05) * 3 + 10)
    CMD.update(mode="hold", wp=None)


def spin():
    if a.spin_rate <= 0:
        return
    say("mapping turn: 360 deg at %.0f deg/s" % a.spin_rate)
    L(event="spin")
    turn(360.0)
    if a.spin_backup > 0 and not STOP["why"]:
        backup(a.spin_backup, "spin_backup")


def recover(why):
    """after a failed plan or a stuck leg: back up, then look left and right (--look-angle), back to the old heading."""
    if a.look_angle <= 0:
        return spin()
    say("recovery (%s): back up %.2f m, look +-%.0f deg" % (why, a.backup, a.look_angle))
    L(event="recover", why=why, backup=a.backup, look_deg=a.look_angle)
    if a.backup > 0 and not STOP["why"]:
        backup(a.backup, "recover_backup")
    if a.spin_rate <= 0:
        return
    for d in (a.look_angle, -2 * a.look_angle, a.look_angle):
        if STOP["why"]:
            break
        L(event="look", deg=d)
        turn(d)
    CMD.update(mode="hold", wp=None, yaw=None)


def call_planner(cyc):
    req = planner_srvRequest()
    req.header.frame_id = "world"
    req.bound_mode = 0
    req.root_pose.orientation.x = req.root_pose.orientation.y = req.root_pose.orientation.z = req.root_pose.orientation.w = 0.0
    res = {}

    def worker():
        try:
            res["r"] = rospy.ServiceProxy("/gbplanner", planner_srv)(req)
        except Exception as e:   # no feasible path is returned as a service failure
            res["e"] = str(e)
    th = threading.Thread(target=worker, daemon=True)
    t0 = time.time()
    th.start()
    while th.is_alive() and not STOP["why"] and time.time() - t0 < a.plan_timeout:   # robot holds meanwhile (control thread)
        th.join(0.2)
    dt = round(time.time() - t0, 2)
    if STOP["why"]:
        L(event="plan_abandoned", cycle=cyc, why=STOP["why"], seconds=dt)
        return None, "stop"
    if th.is_alive():
        STOP["why"] = "planner call hung > %.0f s" % a.plan_timeout
        L(event="plan_hung", cycle=cyc, seconds=dt)
        return None, "stop"
    if "e" in res:
        L(event="plan_failed", cycle=cyc, error=res["e"], seconds=dt)
        say("cycle %d: planner found no path (%s)" % (cyc, res["e"][:80]))
        return None, "failed"
    r = res["r"]
    path = [(p.position.x, p.position.y, p.position.z, yaw_of(p.orientation) if (p.orientation.w or p.orientation.z) else None) for p in r.path]
    L(event="plan", cycle=cyc, status=int(r.status), n=len(path), seconds=dt, path_planner=[[round(q, 3) if q is not None else None for q in p] for p in path])
    say("cycle %d: planner status %d, %d poses (%.1f s)" % (cyc, r.status, len(path), dt))
    if r.status == 0 and len(path) >= 2:
        return path, "ok"
    if r.status == 0 and len(path) == 0:   # local exploration exhausted (rrg.cpp: "no frontier" x max_num_low_gain_iters), counter reset
        L(event="plan_exhausted", cycle=cyc)
        return None, "exhausted"
    return None, "failed"


def fly_rl(cyc, path):
    """rl: one goal = the path's last pose; the policy flies there, then position hold for --hold-time."""
    set_tf()
    L(event="tf", cycle=cyc, dpsi_deg=round(math.degrees(TF["dpsi"]), 2), planner_ref=[round(q, 3) for q in TF["p"]], local_ref=[round(q, 3) for q in TF["l"]])
    px, py = path[-1][0], path[-1][1]
    gx, gy = p2l(px, py)
    plen = sum(math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1]) for i in range(len(path) - 1))
    tmo = plen / 0.2 * 1.5 + 15.0                       # generous: the policy averages ~0.35-0.45 m/s in sim
    pm = Path()
    pm.header.frame_id, pm.header.stamp = a.planner_frame, rospy.Time.now()
    pz = po_xyz_yaw()[2]
    for (x, y, _, _) in path:
        ps = PoseStamped()
        ps.header = pm.header
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z, ps.pose.orientation.w = x, y, pz, 1.0
        pm.poses.append(ps)
    pub_path.publish(pm)
    tg = PoseStamped()
    tg.header.frame_id, tg.header.stamp = a.planner_frame, rospy.Time.now()
    tg.pose.position.x, tg.pose.position.y, tg.pose.position.z, tg.pose.orientation.w = px, py, pz, 1.0
    pub_target.publish(tg)
    x, y, _, _ = lp_xyz_yaw()
    d = math.hypot(gx - x, gy - y)
    POL.new_goal()
    CMD.update(segs=None, seg_i=0)
    if a.rl_follow_segments > 0:                        # evenly spaced fixed waypoints along the path (local frame)
        pl = [p2l(q[0], q[1]) for q in path]
        cum = [0.0]
        for i in range(len(pl) - 1):
            cum.append(cum[-1] + math.hypot(pl[i + 1][0] - pl[i][0], pl[i + 1][1] - pl[i][1]))
        n = max(1, math.ceil(cum[-1] / a.rl_follow_segments - 1e-6))
        if n > 1 and cum[-1] / n < a.rl_seg_min:          # never shorter than --rl-seg-min: one segment fewer (may exceed the max)
            n -= 1
        segs = []
        for j in range(1, n + 1):
            s_ = cum[-1] * j / n
            k = next((i for i in range(len(cum) - 1) if cum[i + 1] >= s_ - 1e-9), len(cum) - 2)
            f = (s_ - cum[k]) / max(cum[k + 1] - cum[k], 1e-9)
            segs.append((pl[k][0] + f * (pl[k + 1][0] - pl[k][0]), pl[k][1] + f * (pl[k + 1][1] - pl[k][1])))
        segs[-1] = (gx, gy)
        CMD.update(segs=segs, seg_i=0)
        L(event="rl_segments", cycle=cyc, spacing=round(cum[-1] / n, 2), wps=[[round(u, 3), round(v, 3)] for u, v in segs])
    elif a.rl_follow_path > 0:                          # lookahead along the path (local frame), from the robot's position
        pl = [(x, y)] + [p2l(q[0], q[1]) for q in path[1:]]
        CMD.update(path=pl, prog=(0, 0.0), handed_over=False)
        L(event="rl_path", cycle=cyc, lookahead=a.rl_follow_path, path_local=[[round(u, 3), round(v, 3)] for u, v in pl])
    CMD["dmin"] = float("inf")
    CMD["final_yaw"] = set_goal_yaw(gx, gy)
    if CMD.get("segs"):                                  # intermediate waypoints: arrive along the way, the final heading at the end
        CMD["goal_yaw"] = set_goal_yaw(*CMD["segs"][0]) if len(CMD["segs"]) > 1 else CMD["final_yaw"]
    CMD.update(mode="rl", goal=(gx, gy), wp=None, yaw=None)
    L(event="rl_goal", goal_yaw_deg=round(math.degrees(CMD["final_yaw"]), 1), cycle=cyc, goal_local=[round(gx, 3), round(gy, 3)], goal_start=[round(q, 3) for q in to_start(gx, gy)],
      goal_planner=[round(px, 3), round(py, 3)], dist=round(d, 2), path_len=round(plen, 2), timeout=round(tmo, 1))
    say("cycle %d: rl goal %.2f m away (path %.2f m)" % (cyc, d, plen))
    res = wait_leg(lambda: CMD["mode"] != "rl", tmo)
    ok = res == "ok"
    CMD["path"] = None
    CMD["segs"] = None
    L(event="reached" if ok else ("goal_stuck" if res == "stuck" else "goal_timeout"), cycle=cyc)
    if ok and not STOP["why"]:
        sleep_until(lambda: False, a.hold_time)
    elif res == "timeout":
        say("cycle %d: rl goal not reached in %.0f s, replanning" % (cyc, tmo))
    CMD.update(mode="hold", wp=None, yaw=None, goal=None)
    return res


def fly(cyc, path):
    if a.controller == "rl":
        return fly_rl(cyc, path)
    set_tf()
    L(event="tf", cycle=cyc, dpsi_deg=round(math.degrees(TF["dpsi"]), 2), planner_ref=[round(q, 3) for q in TF["p"]], local_ref=[round(q, 3) for q in TF["l"]])
    wps, last = [], None
    for (x, y, _, pyaw) in path[1:]:
        lx, ly = p2l(x, y)
        if last is not None and math.hypot(lx - last[0], ly - last[1]) < a.min_step:
            continue
        yaw_l = wrap(pyaw + TF["dpsi"]) if (a.use_path_yaw and pyaw is not None) else None
        wps.append((lx, ly, yaw_l, x, y))
        last = (lx, ly)
    if path and (not wps or wps[-1][3:] != path[-1][:2]):   # always keep the final pose
        x, y, _, pyaw = path[-1]
        lx, ly = p2l(x, y)
        wps.append((lx, ly, wrap(pyaw + TF["dpsi"]) if (a.use_path_yaw and pyaw is not None) else None, x, y))
    pm = Path()
    pm.header.frame_id, pm.header.stamp = a.planner_frame, rospy.Time.now()
    pz = po_xyz_yaw()[2]
    for (lx, ly, _, _, _) in wps:
        ps = PoseStamped()
        ps.header = pm.header
        ps.pose.position.x, ps.pose.position.y = l2p(lx, ly)
        ps.pose.position.z, ps.pose.orientation.w = pz, 1.0
        pm.poses.append(ps)
    pub_path.publish(pm)
    for i, (lx, ly, yl, px, py) in enumerate(wps):
        if STOP["why"]:
            return
        x, y, _, _ = lp_xyz_yaw()
        d = math.hypot(lx - x, ly - y)
        tmo = d / max(a.max_speed, 0.05) * 2.5 + 15.0
        CMD.update(mode="goto", wp=(lx, ly), yaw=yl)
        tg = PoseStamped()
        tg.header.frame_id, tg.header.stamp = a.planner_frame, rospy.Time.now()
        tg.pose.position.x, tg.pose.position.y = l2p(lx, ly)
        tg.pose.position.z = pz
        yp = (yl - TF["dpsi"]) if yl is not None else 0.0
        tg.pose.orientation.z, tg.pose.orientation.w = math.sin(yp / 2), math.cos(yp / 2)
        pub_target.publish(tg)
        L(event="waypoint", cycle=cyc, i=i, of=len(wps), wp_local=[round(lx, 3), round(ly, 3)], wp_start=[round(q, 3) for q in to_start(lx, ly)],
          wp_planner=[round(px, 3), round(py, 3)], yaw_deg=round(math.degrees(yl), 1) if yl is not None else None, dist=round(d, 2), timeout=round(tmo, 1))
        say("cycle %d: waypoint %d/%d, %.2f m away" % (cyc, i + 1, len(wps), d))
        res = wait_leg(lambda: math.hypot(lx - lp_xyz_yaw()[0], ly - lp_xyz_yaw()[1]) < a.reach, tmo)
        L(event="reached" if res == "ok" else ("wp_stuck" if res == "stuck" else "wp_timeout"), cycle=cyc, i=i)
        if res == "timeout":
            say("cycle %d: waypoint %d not reached in %.0f s, replanning" % (cyc, i + 1, tmo))
        if res != "ok":
            break
    CMD.update(mode="hold", wp=None, yaw=None)
    return res if wps else "ok"


# ---------------- main ----------------
t0 = time.time()
while (S["state"] is None or S["lp"] is None or S["po"] is None) and time.time() - t0 < 15 and not STOP["why"]:
    time.sleep(0.1)
if S["state"] is None or S["lp"] is None or S["po"] is None:
    say("missing input: state %s, local pose %s, %s %s" % (S["state"] is not None, S["lp"] is not None, a.planner_odom, S["po"] is not None))
    L(event="not_started", why="missing input")
    raise SystemExit(1)
L(event="start", args=vars(a), mode=S["state"].mode, armed=S["state"].armed)
if a.controller == "rl":
    L(event="rl_policy", meta=PM, camera_block=[round(float(c), 4) for c in CAM])
    say("rl policy %s (%s), device %s; extra cap: yaw rate %s; vz from %s; height band -%s/+%s m; unknown pixels: %s"
        % (PM["run"], PM["ckpt"], a.rl_device, a.rl_max_yaw_rate or "none", "policy" if a.rl_vz else "depth hold",
           a.band_down or "off", a.band_up or "off", a.unknown_free))
    t0 = time.time()
    while RL["img"] is None and time.time() - t0 < 10 and not STOP["why"]:
        time.sleep(0.1)
    if RL["img"] is None:
        say("missing input: no depth image from %s" % a.cloud)
        L(event="not_started", why="no depth image")
        raise SystemExit(1)
    say("depth image OK: %d points, %d free-space rays, %.0f %% of pixels unknown"
        % (RL["n_pts"], RL["n_free"], 100.0 * float((RL["img"] < 0).mean())))


def prep_call(name, srv, typ, *req):
    """Call a std_srvs service (SetBool / Trigger) before engaging; False (logged) on any failure."""
    try:
        rospy.wait_for_service(srv, timeout=5.0)
        r = rospy.ServiceProxy(srv, typ)(*req)
        ok, msg = bool(r.success), r.message
    except Exception as e:
        ok, msg = False, str(e)[:200]
    L(event=name, srv=srv, ok=ok, message=msg)
    say("%s (%s): %s %s" % (name, srv, "OK" if ok else "FAILED", msg))
    return ok


PREP_T = None   # time of the sonar-on / map-reset calls (for --min-settle)
if a.sonar_on or a.reset_map:
    pz = S["po"].pose.pose.position.z
    say("planner height now z = %.2f m (z = 0 where the stack started, on the floor)%s"
        % (pz, "  WARNING: robot still near the floor? start the bridge only AFTER the lift" if pz < 0.3 else ""))
    L(event="prep", planner_z=round(pz, 3))
    if a.sonar_on and not prep_call("sonar_on", a.sonar_srv, SetBool, True):
        L(event="not_started", why="sonar_on failed")
        raise SystemExit(1)
    if a.reset_map and not prep_call("reset_map", a.reset_srv, Trigger):
        L(event="not_started", why="reset_map failed")
        raise SystemExit(1)
    PREP_T = time.time()
say("inputs OK. %s" % ("DRY RUN: nothing is sent to the autopilot" if a.dry_run else
                       "waiting up to %.0f s for the PILOT to arm + select GUIDED (RB -> X -> Y); Ctrl-C to quit" % a.wait))
if not a.dry_run:
    if not sleep_until(lambda: S["state"].armed and S["state"].mode == "GUIDED", a.wait):
        say("not started: %s" % (STOP["why"] or "timeout waiting for armed + GUIDED"))
        L(event="not_started", why=STOP["why"] or "timeout")
        raise SystemExit(1)
x, y, z, yaw = lp_xyz_yaw()
START.update(x0=x, y0=y, z0=z, yaw0=yaw, t0=time.time())
set_tf()
L(event="engaged", start=START, dpsi_deg=round(math.degrees(TF["dpsi"]), 2))
say("ENGAGED at local (%.2f, %.2f, %.2f), heading %.0f deg; no xy fence, depth +-%.1f m"
    % (x, y, z, math.degrees(yaw), a.depth_band))
ACTIVE["on"] = True
ctl = threading.Thread(target=control_loop, daemon=True)
ctl.start()

if PREP_T is not None and time.time() - PREP_T < a.min_settle:   # robot holds (control loop) while the map refills
    rest = a.min_settle - (time.time() - PREP_T)
    say("holding %.1f s more so the map refills after sonar-on/reset (--min-settle %.0f)" % (rest, a.min_settle))
    L(event="settle", seconds=round(rest, 2))
    sleep_until(lambda: False, rest)

def from_start(u, v):
    """Inverse of to_start: (forward, left) in the engage frame -> local."""
    c, s = math.cos(START["yaw0"]), math.sin(START["yaw0"])
    return START["x0"] + c * u - s * v, START["y0"] + s * u + c * v


def fly_goals(goals):
    """--goals: fly the fixed goals in order (no planner), then hold (at the goal if reached, in place after a timeout)."""
    for i, g in enumerate(goals):
        if STOP["why"]:
            return
        u, v = g[0], g[1]
        gyaw = wrap(START["yaw0"] + math.radians(g[2])) if len(g) > 2 else None
        gx, gy = from_start(u, v)
        x, y, _, _ = lp_xyz_yaw()
        d = math.hypot(gx - x, gy - y)
        tmo = d / 0.2 * 1.5 + 15.0
        L(event="fixed_goal", index=i, goal_start=[u, v], goal_local=[round(gx, 3), round(gy, 3)], dist=round(d, 2), timeout=round(tmo, 1))
        say("goal %d/%d: %.1f m forward, %.1f m left of the start -> %.2f m away" % (i + 1, len(goals), u, v, d))
        set_tf()                                          # target for RViz / videos in the planner frame (2026-12-04)
        tg = PoseStamped()
        tg.header.frame_id, tg.header.stamp = a.planner_frame, rospy.Time.now()
        tg.pose.position.x, tg.pose.position.y = l2p(gx, gy)
        tg.pose.position.z, tg.pose.orientation.w = po_xyz_yaw()[2], 1.0
        pub_target.publish(tg)
        if a.controller == "rl":
            POL.new_goal()
            CMD["dmin"] = float("inf")
            CMD["segs"] = None
            gy_ = set_goal_yaw(gx, gy, gyaw)
            L(event="goal_yaw", index=i, goal_yaw_deg=round(math.degrees(gy_), 1), used=GOAL_HEADING)
            CMD.update(mode="rl", goal=(gx, gy), wp=None, yaw=None)
            ok = sleep_until(lambda: CMD["mode"] != "rl", tmo)
        else:
            CMD.update(mode="goto", wp=(gx, gy), yaw=None, goal=None)
            ok = sleep_until(lambda: math.hypot(gx - lp_xyz_yaw()[0], gy - lp_xyz_yaw()[1]) < a.reach, tmo)
        x, y, _, _ = lp_xyz_yaw()
        L(event="reached" if ok else "goal_timeout", index=i, err=round(math.hypot(gx - x, gy - y), 3))
        say("goal %d: %s (%.2f m off)" % (i + 1, "reached" if ok else "NOT reached in %.0f s" % tmo, math.hypot(gx - x, gy - y)))
        if ok:   # reached: position hold at the goal (with the goal heading for policies that use one)
            hold_yaw = CMD.get("goal_yaw") if a.controller == "rl" and GOAL_HEADING and CMD.get("goal_yaw") is not None else lp_xyz_yaw()[3]
            CMD.update(mode="goto", wp=(gx, gy), yaw=hold_yaw, goal=None)
        else:    # timeout (2026-12-22): hold where the robot IS, keeping its heading. The goto is a straight-line P controller without
            # obstacles: holding at a goal it could not reach would push galene into whatever stopped the policy (sim: into a box).
            hx, hy, _, hyaw = lp_xyz_yaw()
            CMD.update(mode="goto", wp=(hx, hy), yaw=hyaw, goal=None)
            L(event="timeout_hold", index=i, hold_local=[round(hx, 3), round(hy, 3)], yaw_deg=round(math.degrees(hyaw), 1))
            say("goal %d: holding in place (not at the goal)" % (i + 1))
        sleep_until(lambda: False, a.hold_time)
    say("all goals done: holding position (Ctrl-C or pilot takeover to end)")
    sleep_until(lambda: False, a.limit)


spin()
fails = exhausted = 0
if a.goals:
    GOALS = [tuple(float(q) for q in g.split(",")) for g in a.goals.split(";") if g.strip()]
    fly_goals(GOALS)
    if not STOP["why"]:
        STOP["why"] = "goals done"
for cyc in range(0 if a.goals else a.cycles):
    if STOP["why"]:
        break
    if S["po"] is None or time.time() - S["po_t"] > 1.0:
        STOP["why"] = "planner odometry %s stale" % a.planner_odom
        break
    path, kind = call_planner(cyc)
    if STOP["why"]:
        break
    if kind == "exhausted":                          # gbplanner reset its low-gain counter: ask again at once, no turn
        exhausted += 1
        if exhausted >= 2:
            STOP["why"] = "exploration exhausted (%d calls in a row)" % exhausted
            break
        say("cycle %d: local exploration exhausted, replanning at once" % cyc)
        continue
    exhausted = 0
    if path is None:
        fails += 1
        if fails >= 3:
            STOP["why"] = "3 planner calls in a row without a path"
            break
        recover("no path")
        continue
    fails = 0
    if fly(cyc, path) == "stuck" and not STOP["why"]:
        recover("stuck")
if not STOP["why"]:
    STOP["why"] = "done (%d cycles)" % a.cycles
ctl.join(3.0)
if a.controller == "rl" and RL["imgs"]:
    np.savez_compressed(os.path.join(a.out, "rl_depth.npz"), depth=np.stack(RL["imgs"]), stamp=np.array(RL["img_t"]), camera_block=CAM)
    say("saved %d depth images to %s" % (len(RL["imgs"]), os.path.join(a.out, "rl_depth.npz")))
say("bridge finished: %s" % STOP["why"])
