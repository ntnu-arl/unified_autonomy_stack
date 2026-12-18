#!/usr/bin/env python3
"""ROS 1 adapter between galene (velocity commands) and the UAS composite CBF safety filter (acceleration in, acceleration out).

The UAS filter (composite_cbf + cbf_pc_selector, ROS 2, unchanged, launch/cbf_galene/) works on body accelerations; ArduSub GUIDED only
accepts velocity (or position) setpoints (scripts/galene/mavros_guided_test.py). This node wraps the filter with a first-order model of the
autopilot's velocity loop, v_dot = (v_cmd - v) / tau:

  nominal  /cbf/cmd_vel_nominal (PositionTarget from galene_planner_bridge.py --cbf: body FLU velocity + yaw rate)
           -> a_nom = (v_cmd - v_meas) / tau          -> /cbf/cmd_acc_nominal (Twist, -> ros1_bridge -> composite_cbf ~/cmd_in)
  safe     /cbf/cmd_acc_safe (Twist, composite_cbf ~/safe_cmd_twist, 50 Hz)
           -> v_out = v_meas + tau * a_safe, yaw rate passed through -> /mavros/setpoint_raw/local (FRAME_BODY_NED, velocity + yaw rate)
           vertical (--z-mode, default up): the filter may raise the vertical command but never push it below the nominal one
           (otherwise it escapes a wall it brakes at by diving: sim 2026-12-18)
  velocity /mavros/local_position/velocity_body (FLU, frame base_link) = v_meas, also sent as /cbf/odom (Odometry, twist = v_meas)
  obstacles /stereo/points2_filtered (camera frame) -> re-expressed in cbf_body (= autopilot body axes, FLU, origin at the IMU) -> /cbf/obstacles_in.
           cbf_pc_selector bins by azimuth atan2(y, x) and elevation, so the cloud must be in x-forward axes; the sensor frame given to the
           selector is cbf_body itself (identity, no TF needed on the ROS 2 side).
  sonar    --sonar-cloud (CBF_SONAR=1: /sonar/points_nosurface, the surface-filtered Sonar 3D-15 cloud, frame sonar_planner) -> same
           re-expression -> /cbf/obstacles_sonar, the selector's second sensor (it concatenates the latest binned points of each sensor).
           If no sonar cloud arrives for --sonar-timeout (sonar dead, acoustics off, filter stopped) the adapter publishes ONE empty cloud
           there: the selector then drops the sonar's old points (it keeps a sensor's last points forever otherwise, and composite_cbf's own
           obstacle timeout never fires while the stereo keeps publishing). The sonar is used again as soon as clouds come back.

Body frame: the cloud's TF chain ends in --imu-frame (mimosa_body = ReAqROVIO's IMU frame, x forward, y RIGHT, z DOWN: pool22 axis
correlation of /rovio/odometry against velocity_body x +0.99, y -0.56, z -0.97), so cbf_body = imu frame with y and z flipped.

Safety: the adapter only drives MAVROS while the bridge's nominal command is fresh (< --cmd-timeout) and v_meas is fresh. When the bridge
goes silent (all its stops) the adapter sends one zero setpoint and goes silent too. A zero nominal command (the bridge's stop) is passed on as
zero, not filtered. Nominal messages with header.frame_id "dry_run" (bridge --dry-run --cbf), and everything with --dry-run here, go to
/cbf/setpoint_preview instead of MAVROS.

Usage (galene, robot master):  python3 cbf_adapter.py [--tau 1.0] [--sonar-cloud /sonar/points_nosurface] [--dry-run]
"""
import argparse
import threading
import time

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import Twist, TwistStamped
from mavros_msgs.msg import PositionTarget
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2, PointField

ap = argparse.ArgumentParser()
ap.add_argument("--tau", type=float, default=1.0, help="s: time constant of the assumed autopilot velocity loop (a = (v_cmd - v) / tau)")
ap.add_argument("--cloud", default="/stereo/points2_filtered", help="obstacle cloud (any frame with a TF to --imu-frame)")
ap.add_argument("--imu-frame", default="mimosa_body", help="IMU frame (FRD) the camera TF hangs on")
ap.add_argument("--body-frame", default="cbf_body", help="frame_id of the clouds/odometry sent to the CBF (must match the CBF configs)")
ap.add_argument("--cmd-timeout", type=float, default=0.3, help="s: nominal command older than this = silent")
ap.add_argument("--vel-timeout", type=float, default=0.5, help="s: velocity_body older than this = silent")
ap.add_argument("--out-rate", type=float, default=20.0, help="Hz: max rate of the setpoints sent to MAVROS")
ap.add_argument("--max-points", type=int, default=30000,
                help="random subsample of the cloud before the ROS 1 -> ROS 2 bridge (clouds reach ~220k points; the selector keeps one "
                     "20th-percentile range per angular bin, so this barely changes its output); 0 = all")
ap.add_argument("--sonar-cloud", default="",
                help="second obstacle cloud (sonar, e.g. /sonar/points_nosurface; any frame with a TF to --imu-frame) -> /cbf/obstacles_sonar; "
                     "empty = stereo only")
ap.add_argument("--sonar-timeout", type=float, default=1.0,
                help="s: no sonar cloud for this long = sonar dead: publish one empty /cbf/obstacles_sonar (clears it in the selector)")
ap.add_argument("--z-mode", choices=["up", "both", "off"], default="up",
                help="vertical filtering: up = the filter may only make the vertical command more UPWARD than the nominal (default: "
                     "braking at a wall it otherwise steers galene down, 0.25-0.6 m in the sim, toward ledges/the bottom); "
                     "both = as composite_cbf outputs; off = vertical nominal passed through unfiltered")
ap.add_argument("--dry-run", action="store_true", help="never publish to MAVROS (only /cbf/setpoint_preview)")
a = ap.parse_args(rospy.myargv()[1:])

rospy.init_node("cbf_adapter")
RNG = np.random.default_rng(0)
R_FLU_FRD = np.diag([1.0, -1.0, -1.0]).astype(np.float32)    # imu (FRD) -> cbf_body (FLU)

pub_odom = rospy.Publisher("/cbf/odom", Odometry, queue_size=10)
pub_acc = rospy.Publisher("/cbf/cmd_acc_nominal", Twist, queue_size=10)
pub_cloud = rospy.Publisher("/cbf/obstacles_in", PointCloud2, queue_size=2)
pub_sonar = rospy.Publisher("/cbf/obstacles_sonar", PointCloud2, queue_size=2)
pub_sp = rospy.Publisher("/mavros/setpoint_raw/local", PositionTarget, queue_size=10)
pub_prev = rospy.Publisher("/cbf/setpoint_preview", PositionTarget, queue_size=10)

tfb = tf2_ros.Buffer()
tf2_ros.TransformListener(tfb)
lock = threading.Lock()
S = {"v": None, "v_t": 0.0, "cmd": None, "cmd_t": 0.0, "dry": False, "last_out": 0.0, "active": False, "tf": {},
     "sonar_t": 0.0, "sonar_live": False}


def now():
    return time.time()


def on_vel(m):
    v = np.array([m.twist.linear.x, m.twist.linear.y, m.twist.linear.z])
    with lock:
        S["v"], S["v_t"] = v, now()
    o = Odometry()
    o.header.stamp = m.header.stamp
    o.header.frame_id = "odom"
    o.child_frame_id = a.body_frame
    o.pose.pose.orientation.w = 1.0
    o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.linear.z = v
    o.twist.twist.angular = m.twist.angular
    pub_odom.publish(o)


def on_cmd(m):
    vc = np.array([m.velocity.x, m.velocity.y, m.velocity.z])
    with lock:
        S["cmd"], S["cmd_t"], S["dry"] = (vc, m.yaw_rate), now(), (m.header.frame_id == "dry_run")
        v = S["v"]
    if v is None:
        return
    acc = (vc - v) / a.tau
    t = Twist()
    t.linear.x, t.linear.y, t.linear.z = acc
    t.angular.z = m.yaw_rate
    pub_acc.publish(t)


def send(vx, vy, vz, wz, dry):
    m = PositionTarget()
    m.header.stamp = rospy.Time.now()
    m.coordinate_frame = PositionTarget.FRAME_BODY_NED
    m.type_mask = (PositionTarget.IGNORE_PX | PositionTarget.IGNORE_PY | PositionTarget.IGNORE_PZ | PositionTarget.IGNORE_AFX
                   | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ | PositionTarget.IGNORE_YAW)
    m.velocity.x, m.velocity.y, m.velocity.z = vx, vy, vz
    m.yaw_rate = wz
    (pub_prev if (dry or a.dry_run) else pub_sp).publish(m)


def on_safe(m):
    t = now()
    with lock:
        cmd, cmd_t, dry, v, v_t = S["cmd"], S["cmd_t"], S["dry"], S["v"], S["v_t"]
        if cmd is None or v is None or t - cmd_t > a.cmd_timeout or t - v_t > a.vel_timeout:
            return                                    # stale: the watchdog below handles going silent
        if t - S["last_out"] < 1.0 / a.out_rate:
            return
        S["last_out"], S["active"] = t, True
    vc, wz = cmd
    if not vc.any() and wz == 0.0:                   # the bridge's stop command: pass on as zero
        send(0.0, 0.0, 0.0, 0.0, dry)
        return
    vo = v + a.tau * np.array([m.linear.x, m.linear.y, m.linear.z])
    if a.z_mode == "up":                              # FLU: z up. Never more downward than the nominal asks
        vo[2] = max(vo[2], vc[2])
    elif a.z_mode == "off":
        vo[2] = vc[2]
    send(vo[0], vo[1], vo[2], m.angular.z, dry)


def watchdog(_):
    t = now()
    with lock:
        stale = S["active"] and (t - S["cmd_t"] > a.cmd_timeout or t - S["v_t"] > a.vel_timeout)
        if stale:
            S["active"] = False
        dry = S["dry"]
    if stale:
        send(0.0, 0.0, 0.0, 0.0, dry)                # one zero, then silent (like the bridge's own stop)
        rospy.loginfo("cbf_adapter: nominal command or velocity stale: sent zero, silent")
    if a.sonar_cloud:
        with lock:
            dead = S["sonar_live"] and t - S["sonar_t"] > a.sonar_timeout
            if dead:
                S["sonar_live"] = False
        if dead:
            pub_sonar.publish(make_cloud(np.zeros((0, 3), np.float32), rospy.Time.now()))
            rospy.logwarn("cbf_adapter: no sonar cloud for %.1f s: sent an empty sonar cloud (CBF on stereo only)" % a.sonar_timeout)


def cloud_to_body(m):
    """xyz float32 of m, re-expressed in cbf_body. The camera -> imu TF is static and looked up once per frame_id."""
    T = S["tf"].get(m.header.frame_id)
    if T is None:
        try:
            tr = tfb.lookup_transform(a.imu_frame, m.header.frame_id, rospy.Time(0), rospy.Duration(0.5)).transform
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
            rospy.logwarn_throttle(5, "cbf_adapter: no TF %s -> %s: %s" % (m.header.frame_id, a.imu_frame, e))
            return None
        q = tr.rotation
        x, y, z, w = q.x, q.y, q.z, q.w
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]], dtype=np.float32)
        p = np.array([tr.translation.x, tr.translation.y, tr.translation.z], dtype=np.float32)
        T = (R_FLU_FRD @ R, R_FLU_FRD @ p)
        S["tf"][m.header.frame_id] = T
        rospy.loginfo("cbf_adapter: %s -> %s (FLU) cached" % (m.header.frame_id, a.body_frame))
    off = {f.name: f.offset for f in m.fields}
    if not all(k in off for k in "xyz"):
        return None
    n = m.width * m.height
    buf = np.frombuffer(m.data, dtype=np.uint8).reshape(n, m.point_step)
    pts = np.stack([buf[:, off[k]:off[k] + 4].copy().view(np.float32)[:, 0] for k in "xyz"], 1)
    pts = pts[np.isfinite(pts).all(1)]
    if a.max_points and len(pts) > a.max_points:
        pts = pts[RNG.choice(len(pts), a.max_points, replace=False)]
    return (pts @ T[0].T + T[1]).astype(np.float32)


def make_cloud(pts, stamp):
    o = PointCloud2()
    o.header.stamp = stamp
    o.header.frame_id = a.body_frame
    o.height, o.width = 1, len(pts)
    o.fields = [PointField(k, 4 * i, PointField.FLOAT32, 1) for i, k in enumerate("xyz")]
    o.is_bigendian, o.point_step, o.row_step, o.is_dense = False, 12, 12 * len(pts), True
    o.data = pts.tobytes()
    return o


def on_cloud(m):
    pts = cloud_to_body(m)
    if pts is not None:
        pub_cloud.publish(make_cloud(pts, m.header.stamp))


def on_sonar(m):
    pts = cloud_to_body(m)
    if pts is None:
        return
    with lock:
        if not S["sonar_live"]:
            rospy.loginfo("cbf_adapter: sonar clouds arriving (%s)" % a.sonar_cloud)
        S["sonar_t"], S["sonar_live"] = now(), True
    pub_sonar.publish(make_cloud(pts, m.header.stamp))


rospy.Subscriber("/mavros/local_position/velocity_body", TwistStamped, on_vel, queue_size=10)
rospy.Subscriber("/cbf/cmd_vel_nominal", PositionTarget, on_cmd, queue_size=10)
rospy.Subscriber("/cbf/cmd_acc_safe", Twist, on_safe, queue_size=10)
rospy.Subscriber(a.cloud, PointCloud2, on_cloud, queue_size=2, buff_size=2 ** 24)
if a.sonar_cloud:
    rospy.Subscriber(a.sonar_cloud, PointCloud2, on_sonar, queue_size=2, buff_size=2 ** 24)
rospy.Timer(rospy.Duration(0.05), watchdog)
rospy.loginfo("cbf_adapter up: tau %.2f s, cloud %s, sonar %s, z %s, %s" % (a.tau, a.cloud, a.sonar_cloud or "off", a.z_mode,
                                                                       "DRY RUN (preview only)" if a.dry_run else "LIVE -> MAVROS"))
rospy.spin()
