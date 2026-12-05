#!/usr/bin/env python3
"""Check (DISARMED) whether MAVROS setpoints reach the ArduSub autopilot in GUIDED (2026-11-13). Run on galene next to robot.launch remap_odom:=true and
ReAqROVIO (GUIDED needs the vision position), with galene_ws sourced:
    python3 mavros_setpoint_check.py [--out DIR] [--keep-guided]
Steps: (1) MAVLink ids: the autopilot's (sysid/compid of its HEARTBEAT on /mavlink/from) vs MAVROS's target (params /mavros/target_system_id,
target_component_id); (2) set GUIDED; (3) 8 s position setpoint = the current local position (yaw ignored); (4) 8 s zero-velocity setpoint; both on
/mavros/setpoint_raw/local at 10 Hz, LOCAL_NED; (5) back to MANUAL (unless --keep-guided). During (3)/(4) it counts the autopilot's echo
POSITION_TARGET_LOCAL_NED (msgid 85) on /mavlink/from and /mavros/setpoint_raw/target_local, and logs every STATUSTEXT. (MAVROS does not publish what it sends:
/mavlink/to is its input for raw messages.) Both setpoints are "stay where you are": harmless even if the vehicle were armed. Refuses to run if the vehicle is ARMED."""
import argparse
import json
import time

import rospy
from mavros_msgs.msg import Mavlink, PositionTarget, State, StatusText
from mavros_msgs.srv import SetMode
from geometry_msgs.msg import PoseStamped

ap = argparse.ArgumentParser()
ap.add_argument("--out", default=".")
ap.add_argument("--keep-guided", action="store_true")
a = ap.parse_args(rospy.myargv()[1:])
rospy.init_node("mavros_setpoint_check", anonymous=True)

S = {"state": None, "pose": None, "hb": {}, "from85": 0, "target_local": 0, "text": []}
rospy.Subscriber("/mavros/state", State, lambda m: S.__setitem__("state", m))
rospy.Subscriber("/mavros/local_position/pose", PoseStamped, lambda m: S.__setitem__("pose", m))
rospy.Subscriber("/mavros/setpoint_raw/target_local", PositionTarget, lambda m: S.__setitem__("target_local", S["target_local"] + 1))
rospy.Subscriber("/mavros/statustext/recv", StatusText, lambda m: S["text"].append((round(time.time(), 1), m.severity, m.text)))


def on_from(m):
    if m.msgid == 0:   # HEARTBEAT
        S["hb"][(m.sysid, m.compid)] = S["hb"].get((m.sysid, m.compid), 0) + 1
    elif m.msgid == 85:
        S["from85"] += 1


rospy.Subscriber("/mavlink/from", Mavlink, on_from, queue_size=500)
set_mode = rospy.ServiceProxy("/mavros/set_mode", SetMode)
pub = rospy.Publisher("/mavros/setpoint_raw/local", PositionTarget, queue_size=10)
rep = {}

t0 = time.time()
while (S["state"] is None or S["pose"] is None) and time.time() - t0 < 10 and not rospy.is_shutdown():
    time.sleep(0.2)
if S["state"] is None:
    raise SystemExit("no /mavros/state")
if S["state"].armed:
    raise SystemExit("vehicle is ARMED: refusing")
if S["pose"] is None:
    raise SystemExit("no /mavros/local_position/pose (vision pose not reaching the autopilot?)")
time.sleep(3)
rep["heartbeats_from_fcu_link (sysid,compid):count"] = {str(k): v for k, v in S["hb"].items()}
rep["mavros_target"] = {"system": rospy.get_param("/mavros/target_system_id", None), "component": rospy.get_param("/mavros/target_component_id", None),
                        "mavros_own_system": rospy.get_param("/mavros/system_id", None)}
print("ids:", json.dumps(rep))

r = set_mode(0, "GUIDED")
time.sleep(2)
rep["guided"] = {"mode_sent": r.mode_sent, "mode_now": S["state"].mode, "guided": S["state"].guided}
print("guided:", rep["guided"])


def phase(name, make):
    S["from85"], S["target_local"] = 0, 0
    n = 0
    t1 = time.time()
    rate = rospy.Rate(10)
    while time.time() - t1 < 8 and not rospy.is_shutdown():
        m = make()
        m.header.stamp = rospy.Time.now()
        pub.publish(m)
        n += 1
        rate.sleep()
    time.sleep(0.5)
    rep[name] = {"published": n, "fcu_echo_msg85": S["from85"], "target_local_msgs": S["target_local"], "mode_after": S["state"].mode}
    print(name, json.dumps(rep[name]))


p = S["pose"].pose.position


def pos_sp():
    m = PositionTarget()
    m.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
    m.type_mask = (PositionTarget.IGNORE_VX | PositionTarget.IGNORE_VY | PositionTarget.IGNORE_VZ | PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY
                   | PositionTarget.IGNORE_AFZ | PositionTarget.IGNORE_YAW | PositionTarget.IGNORE_YAW_RATE)
    m.position.x, m.position.y, m.position.z = p.x, p.y, p.z
    return m


def vel_sp():
    m = PositionTarget()
    m.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
    m.type_mask = (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ | PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY
                   | PositionTarget.IGNORE_AFZ | PositionTarget.IGNORE_YAW | PositionTarget.IGNORE_YAW_RATE)
    return m


if S["state"].mode == "GUIDED":
    phase("position_hold_setpoint", pos_sp)
    phase("zero_velocity_setpoint", vel_sp)
else:
    print("not in GUIDED: setpoint phases skipped")
if not a.keep_guided:
    set_mode(0, "MANUAL")
    time.sleep(2)
rep["final_mode"] = S["state"].mode
rep["statustext"] = S["text"]
print("final mode:", rep["final_mode"])
for t in S["text"]:
    print("STATUSTEXT", t)
open(a.out.rstrip("/") + "/setpoint_check.json", "w").write(json.dumps(rep, indent=1, default=str))
