#!/usr/bin/env python3
"""Call the GBPlanner service /gbplanner at fixed bag times and log the result to a CSV.

Run it inside the gbplanner container (it needs rospy and planner_msgs) while a bag is played with --clock:

  python3 /scripts/galene/query_gbplanner.py --label mimosa --out /runs/mclab_1_query_mimosa.csv --odom /msf_core/odometry

Bag time is measured from the first /clock message received (so start it before `rosbag play`, or give --t0).
One row per call: status, number of poses, path length (m), first/last pose, current odometry position, call duration.
The vertex/edge counts of the graph are not in the service reply; they are in the gbplanner_node log.
"""
import argparse
import csv
import math
import sys
import time

import rospy
from nav_msgs.msg import Odometry
from planner_msgs.srv import planner_srv, planner_srvRequest


def path_length(poses):
    return sum(
        math.dist(
            (a.position.x, a.position.y, a.position.z),
            (b.position.x, b.position.y, b.position.z),
        )
        for a, b in zip(poses[:-1], poses[1:])
    )


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--out", required=True, help="CSV file to write")
    ap.add_argument("--label", default="", help="free text stored in every row (e.g. mimosa / rovio)")
    ap.add_argument("--odom", default="/msf_core/odometry", help="odometry topic the planner uses (position logged per call)")
    ap.add_argument("--start", type=float, default=60.0, help="first call, bag seconds after start")
    ap.add_argument("--end", type=float, default=150.0, help="last call, bag seconds after start")
    ap.add_argument("--step", type=float, default=10.0, help="seconds of bag time between calls")
    ap.add_argument("--t0", type=float, default=None, help="absolute clock time of bag start (default: first /clock message)")
    ap.add_argument("--timeout", type=float, default=60.0, help="seconds (wall) to wait for one call")
    args = ap.parse_args(rospy.myargv()[1:])

    rospy.init_node("query_gbplanner", anonymous=True)
    if not rospy.get_param("/use_sim_time", False):
        rospy.logwarn("use_sim_time is not set; bag-time scheduling will not work")

    last_odom = {"p": None}

    def odom_cb(msg):
        p = msg.pose.pose.position
        last_odom["p"] = (p.x, p.y, p.z)

    rospy.Subscriber(args.odom, Odometry, odom_cb, queue_size=1)

    rospy.loginfo("waiting for /clock")
    while not rospy.is_shutdown() and rospy.get_time() == 0.0:
        rospy.sleep(0.05)
    t0 = args.t0 if args.t0 is not None else rospy.get_time()
    rospy.loginfo("bag start t0 = %.3f", t0)

    rospy.wait_for_service("/gbplanner", timeout=60)
    call = rospy.ServiceProxy("/gbplanner", planner_srv)

    times = []
    t = args.start
    while t <= args.end + 1e-9:
        times.append(t)
        t += args.step

    cols = [
        "label", "t_bag", "ok", "status", "bound_mode", "n_poses", "path_len_m",
        "first_x", "first_y", "first_z", "last_x", "last_y", "last_z",
        "odom_x", "odom_y", "odom_z", "call_s", "error",
    ]
    with open(args.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols)
        w.writeheader()
        for tb in times:
            while not rospy.is_shutdown() and rospy.get_time() - t0 < tb:
                rospy.sleep(0.05)
            if rospy.is_shutdown():
                break
            req = planner_srvRequest()
            req.header.frame_id = "world"
            req.bound_mode = 0
            req.root_pose.orientation.w = 0.0  # all zero = plan from the current state
            row = {"label": args.label, "t_bag": round(rospy.get_time() - t0, 2), "ok": 0, "error": ""}
            if last_odom["p"]:
                row["odom_x"], row["odom_y"], row["odom_z"] = [round(v, 3) for v in last_odom["p"]]
            w0 = time.time()
            try:
                resp = call(req)
                row.update(
                    ok=1,
                    status=resp.status,
                    bound_mode=resp.planning_bound_mode,
                    n_poses=len(resp.path),
                )
                if resp.path:
                    row["path_len_m"] = round(path_length(resp.path), 3)
                    a, b = resp.path[0].position, resp.path[-1].position
                    row.update(first_x=round(a.x, 3), first_y=round(a.y, 3), first_z=round(a.z, 3),
                               last_x=round(b.x, 3), last_y=round(b.y, 3), last_z=round(b.z, 3))
            except rospy.ServiceException as e:
                row["error"] = str(e)
            row["call_s"] = round(time.time() - w0, 2)
            w.writerow(row)
            f.flush()
            rospy.loginfo("t=%.1f ok=%s status=%s poses=%s len=%s", row["t_bag"], row["ok"],
                          row.get("status"), row.get("n_poses"), row.get("path_len_m"))
    rospy.loginfo("done, wrote %s", args.out)


if __name__ == "__main__":
    sys.exit(main())
