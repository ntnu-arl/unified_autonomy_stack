#!/usr/bin/env python3
"""ArduSub GUIDED command test through MAVROS, with pilot takeover (2026-11-13). Run on galene (galene_ws sourced) next to
`robot.launch remap_odom:=true` + ReAqROVIO (GUIDED needs the vision position; see REAQROVIO_INTEGRATION.md / the 2026-11-13 MAVROS checks).

What ArduSub 4.5 does (source + desk tests of 2026-11-13), and why this test is built this way:
  * SET_POSITION_TARGET_LOCAL_NED is only used in GUIDED; GUIDED is refused without a position ("GUIDED requires position").
  * ArduSub never sends POSITION_TARGET_* back: /mavros/setpoint_raw/target_local stays empty even when setpoints are used. So the evidence of
    "received" is the vehicle's response: thruster outputs (/mavros/rc/out) and its motion (/mavros/local_position/*).
  * While DISARMED the guided target is reset every loop: nothing can be seen on a desk. The real test is ARMED, IN WATER.
  * Accepted type_mask: position only, velocity only or position+velocity, with ALL acceleration bits ignored; anything else is silently dropped.
    Velocity targets time out after 3 s (this script streams at 10 Hz).
  * Frame here: MAV_FRAME_BODY_NED via MAVROS setpoint_raw/local, ROS body axes (FLU): vx forward, vy LEFT, vz UP, yaw_rate positive = turn LEFT (CCW).
    MAVROS converts to the FRD/NED that ArduSub expects.

Safety: the script NEVER arms and NEVER changes the mode. The pilot arms and selects GUIDED with the joystick; the script waits for "armed + GUIDED",
then runs the steps. It publishes only while armed AND in GUIDED AND the local position is fresh; on any mode change (= pilot takeover), disarm,
stale pose, or Ctrl-C it sends one zero-velocity command and stops publishing for good (it does not resume). Speeds are clamped (--max-speed,
--max-yaw-rate). After the script ends in GUIDED, ArduSub's own 3 s velocity timeout brings the target to zero.

Usage (on galene):
  python3 mavros_guided_test.py --out DIR                   # default steps, waits up to 120 s for the pilot to arm + select GUIDED
  python3 mavros_guided_test.py --out DIR --steps "0,0,0,0,5;0.2,0,0,0,3;0,0,0,0,5"
  python3 mavros_guided_test.py --out DIR --dry-run         # desk check: runs the steps without needing armed/GUIDED (disarmed = no effect)
--steps: ';'-separated "vx,vy,vz,yaw_rate_deg,seconds" (ROS body FLU, m/s and deg/s). Default: hold 5 s, forward 0.2 m/s 3 s, hold 5 s,
back 0.2 m/s 3 s, hold 5 s. Output: DIR/guided_test.jsonl (10 Hz samples + events) and DIR/guided_test_summary.json; summary printed at the end:
per step the commanded vs measured body velocity and the thruster output deviation from neutral (1500 us)."""
import argparse
import json
import math
import signal
import time

import rospy
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import PositionTarget, RCOut, State, StatusText

ap = argparse.ArgumentParser()
ap.add_argument("--out", default=".")
ap.add_argument("--steps", default="0,0,0,0,5;0.2,0,0,0,3;0,0,0,0,5;-0.2,0,0,0,3;0,0,0,0,5")
ap.add_argument("--max-speed", type=float, default=0.3, help="m/s, per axis")
ap.add_argument("--max-yaw-rate", type=float, default=20.0, help="deg/s")
ap.add_argument("--wait", type=float, default=120.0, help="s to wait for armed + GUIDED")
ap.add_argument("--rate", type=float, default=10.0)
ap.add_argument("--pose-timeout", type=float, default=0.5, help="s: stop if /mavros/local_position/pose is older")
ap.add_argument("--dry-run", action="store_true", help="do not require armed + GUIDED (desk plumbing check only)")
a = ap.parse_args(rospy.myargv()[1:])

steps = []
for s in a.steps.split(";"):
    vx, vy, vz, wz, dur = (float(v) for v in s.split(","))
    c = lambda v, m: max(-m, min(m, v))
    steps.append(dict(vx=c(vx, a.max_speed), vy=c(vy, a.max_speed), vz=c(vz, a.max_speed), yaw_rate_deg=c(wz, a.max_yaw_rate), seconds=dur))

rospy.init_node("mavros_guided_test", anonymous=True, disable_signals=True)
S = {"state": None, "pose": None, "pose_t": 0.0, "vel": None, "rc": None}
rospy.Subscriber("/mavros/state", State, lambda m: S.__setitem__("state", m))


def on_pose(m):
    S["pose"], S["pose_t"] = m, time.time()


rospy.Subscriber("/mavros/local_position/pose", PoseStamped, on_pose)
rospy.Subscriber("/mavros/local_position/velocity_body", TwistStamped, lambda m: S.__setitem__("vel", m))
rospy.Subscriber("/mavros/rc/out", RCOut, lambda m: S.__setitem__("rc", list(m.channels)))
pub = rospy.Publisher("/mavros/setpoint_raw/local", PositionTarget, queue_size=10)
log = open(a.out.rstrip("/") + "/guided_test.jsonl", "a")


def L(**kw):
    kw["t"] = round(time.time(), 3)
    log.write(json.dumps(kw) + "\n")
    log.flush()


rospy.Subscriber("/mavros/statustext/recv", StatusText, lambda m: (print("STATUSTEXT", m.severity, m.text), L(event="statustext", severity=m.severity, text=m.text)))
STOP = {"why": None}
signal.signal(signal.SIGINT, lambda *_: STOP.__setitem__("why", "ctrl-c"))
signal.signal(signal.SIGTERM, lambda *_: STOP.__setitem__("why", "sigterm"))


def setpoint(vx, vy, vz, wz_deg):
    m = PositionTarget()
    m.header.stamp = rospy.Time.now()
    m.coordinate_frame = PositionTarget.FRAME_BODY_NED
    m.type_mask = (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ | PositionTarget.IGNORE_AFX
                   | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ | PositionTarget.IGNORE_YAW)   # velocity + yaw rate only
    m.velocity.x, m.velocity.y, m.velocity.z = vx, vy, vz
    m.yaw_rate = math.radians(wz_deg)
    pub.publish(m)


def snapshot():
    st, p, v = S["state"], S["pose"], S["vel"]
    return dict(mode=st.mode if st else None, armed=st.armed if st else None,
                pos=[round(x, 3) for x in (p.pose.position.x, p.pose.position.y, p.pose.position.z)] if p else None,
                pose_age=round(time.time() - S["pose_t"], 3) if p else None,
                vel_body=[round(x, 3) for x in (v.twist.linear.x, v.twist.linear.y, v.twist.linear.z, math.degrees(v.twist.angular.z))] if v else None,
                rc_out=S["rc"][:8] if S["rc"] else None)


def guard():
    """Reason to stop now, or None."""
    if STOP["why"]:
        return STOP["why"]
    st = S["state"]
    if st is None or not st.connected:
        return "mavros not connected"
    if S["pose"] is None or time.time() - S["pose_t"] > a.pose_timeout:
        return "local position stale (vision pose lost?)"
    if not a.dry_run:
        if not st.armed:
            return "disarmed"
        if st.mode != "GUIDED":
            return "mode changed to %s (pilot takeover)" % st.mode
    return None


# ---- wait for the pilot ----
t0 = time.time()
while (S["state"] is None or S["pose"] is None) and time.time() - t0 < 10:   # first state AND first local pose
    time.sleep(0.1)
print("steps:", steps)
print("mode now:", S["state"].mode if S["state"] else None, "armed:", S["state"].armed if S["state"] else None)
L(event="start", steps=steps, dry_run=a.dry_run, args=vars(a), **snapshot())
if not a.dry_run:
    print("waiting up to %.0f s for the PILOT to arm and select GUIDED (Ctrl-C to quit) ..." % a.wait)
    while not STOP["why"] and time.time() - t0 < a.wait:
        st = S["state"]
        if st and st.armed and st.mode == "GUIDED":
            break
        time.sleep(0.1)
    else:
        print("not started:", STOP["why"] or "timeout waiting for armed + GUIDED")
        L(event="not_started", why=STOP["why"] or "timeout", **snapshot())
        raise SystemExit(1)
why = guard()
if why:
    print("not started:", why)
    L(event="not_started", why=why, **snapshot())
    raise SystemExit(1)

# ---- run the steps ----
print("RUNNING (pilot: switch mode on the joystick to take over at any time)")
samples = []
dt = 1.0 / a.rate
for i, s in enumerate(steps):
    print("step %d: vx %.2f vy %.2f vz %.2f yaw_rate %.0f deg/s for %.1f s" % (i, s["vx"], s["vy"], s["vz"], s["yaw_rate_deg"], s["seconds"]))
    L(event="step", i=i, **s)
    ts = time.time()
    while time.time() - ts < s["seconds"]:
        why = guard()
        if why:
            break
        setpoint(s["vx"], s["vy"], s["vz"], s["yaw_rate_deg"])
        snap = snapshot()
        samples.append(dict(i=i, **snap))
        L(event="sample", i=i, cmd=[s["vx"], s["vy"], s["vz"], s["yaw_rate_deg"]], **snap)
        time.sleep(dt)
    if why:
        break

# ---- stop ----
if S["state"] and S["state"].mode == "GUIDED":
    setpoint(0, 0, 0, 0)   # one zero command; ArduSub's 3 s timeout covers the rest
why = why or "completed"
print("STOPPED:", why, "| mode", S["state"].mode if S["state"] else None)
L(event="stop", why=why, **snapshot())

# ---- summary ----
summ = {"stop": why, "steps": []}
for i, s in enumerate(steps):
    sm = [x for x in samples if x["i"] == i]
    sv = [x["vel_body"] for x in sm if x["vel_body"]]
    late = sv[len(sv) // 2:] or sv   # second half of the step (after the response time)
    rc = [x["rc_out"] for x in sm if x["rc_out"]]
    dev = max((max(abs(c - 1500) for c in r if c) for r in rc), default=None) if rc else None
    summ["steps"].append(dict(i=i, cmd=[s["vx"], s["vy"], s["vz"], s["yaw_rate_deg"]], samples=len(sm),
                              measured_vel_body_second_half=[round(sum(v[k] for v in late) / len(late), 3) for k in range(4)] if late else None,
                              max_thruster_dev_us=dev))
    print("step %d cmd %s  measured (2nd half, FLU m/s, deg/s) %s  max thruster |pwm-1500| %s us  (%d samples)"
          % (i, summ["steps"][-1]["cmd"], summ["steps"][-1]["measured_vel_body_second_half"], dev, len(sm)))
open(a.out.rstrip("/") + "/guided_test_summary.json", "w").write(json.dumps(summ, indent=1))
