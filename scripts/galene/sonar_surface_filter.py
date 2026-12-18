#!/usr/bin/env python3
"""Water-surface filter for the planner's sonar cloud (2026-11-30): drops sonar echoes at or above the water surface.

The Sonar 3D-15's top beams (fan +-20 deg) hit the water surface at ~depth / sin(20 deg) ahead: in pool24/32 a sharp layer ~0.65 m above
the sonar from ~2 m ahead at every bearing, plus smeared echoes up to +3 m (entries 42, 49). Voxblox maps it as a wall/ceiling near the top
of the planner's band, and in sonar_freespace.py its echoes shorten the free rays of the neighbouring beams (wall clip). MIMOSA's
sonar::Manager has the same filter for its registration (entry 49); this is the planner side.

Per scan: sonar depth from the autopilot pressure, depth = (p - surface_pressure) / (water_density * g) + pressure_to_sonar_dz; each point's
height above the sonar from the TF surface_frame (z up, gravity aligned: MIMOSA's map) <- cloud frame at the scan time; points higher than
depth - margin are dropped. The output keeps all fields (x y z range), so the planner's range filter and sonar_freespace.py run unchanged on
it. Dropped beams have no echo any more, so sonar_freespace.py turns them into free rays: the water up to the surface is cleared instead of
staying unknown (a plain height cut, the old SONAR_Z band, removed the echoes and left the water unknown, pool6).

Without a pressure message within pressure_max_age, or without the TF, a scan passes unfiltered (warning, throttled).
Params (~): input (/sonar3d_driver/range_image/points), output (/sonar/points_nosurface), pressure_in (/mavros/imu/static_pressure,
sensor_msgs/FluidPressure, Pa), surface_frame (world), margin 0.2 m (as MIMOSA), surface_pressure 101325 Pa, water_density 1000 kg/m^3,
pressure_to_sonar_dz 0.0 m (sonar height above the pressure sensor: positive = sonar shallower), pressure_max_age 0.5 s, tf_timeout 0.1 s, tf_max_age 0.5 s (the pose TF lags the sonar: if the transform at the
scan time is not there yet, the latest one is used when it is at most this old; only the attitude is used),
drop_unfiltered false (true, run_live_planner_galene.sh CBF_SONAR=1: scans that cannot be filtered are dropped instead of passed on).
Python 3.8 (galene).
"""
import numpy as np

G = 9.81


def sonar_depth(pressure_pa, surface_pressure=101325.0, water_density=1000.0, pressure_to_sonar_dz=0.0):
    """Depth of the sonar below the surface (m) from the absolute pressure at the pressure sensor."""
    return (pressure_pa - surface_pressure) / (water_density * G) - pressure_to_sonar_dz


def quat_to_R(x, y, z, w):
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def below_surface(xyz, R_up_sensor, depth, margin=0.2):
    """Bool mask: points (sensor frame) whose height above the sensor, along the gravity-aligned frame's z (R_up_sensor = rotation
    sensor -> that frame), is at most depth - margin."""
    return np.asarray(xyz, np.float64) @ np.asarray(R_up_sensor)[2] <= depth - margin


def main():
    import rospy
    import tf2_ros
    from sensor_msgs.msg import FluidPressure, PointCloud2

    rospy.init_node("sonar_surface_filter")
    P = {k: rospy.get_param("~" + k, v) for k, v in dict(
        input="/sonar3d_driver/range_image/points", output="/sonar/points_nosurface", pressure_in="/mavros/imu/static_pressure",
        surface_frame="world", margin=0.2, surface_pressure=101325.0, water_density=1000.0, pressure_to_sonar_dz=0.0,
        pressure_max_age=0.5, tf_timeout=0.1, tf_max_age=0.5, drop_unfiltered=False).items()}
    tf_buf = tf2_ros.Buffer(rospy.Duration(30.0))
    tf2_ros.TransformListener(tf_buf)
    pub = rospy.Publisher(P["output"], PointCloud2, queue_size=2)
    last_p = {"p": None, "t": None}
    stats = {"n": 0, "removed": 0.0, "passed": 0, "depth": 0.0, "latest_tf": 0}

    def on_pressure(m):
        last_p["p"], last_p["t"] = m.fluid_pressure, m.header.stamp

    def passthrough(msg, why):
        stats["passed"] += 1
        if P["drop_unfiltered"]:                     # CBF_SONAR: never let surface echoes reach the CBF
            rospy.logwarn_throttle(10.0, "sonar_surface_filter: %s: scan DROPPED (drop_unfiltered)" % why)
            return
        rospy.logwarn_throttle(10.0, "sonar_surface_filter: %s: scan passed unfiltered" % why)
        pub.publish(msg)

    def on_cloud(msg):
        n = msg.width * msg.height
        if n == 0:
            pub.publish(msg); return
        if last_p["p"] is None or abs((msg.header.stamp - last_p["t"]).to_sec()) > P["pressure_max_age"]:
            return passthrough(msg, "no pressure within %.1f s" % P["pressure_max_age"])
        try:
            tr = tf_buf.lookup_transform(P["surface_frame"], msg.header.frame_id, msg.header.stamp, rospy.Duration(P["tf_timeout"]))
        except tf2_ros.ExtrapolationException:
            # the pose TF (MIMOSA) lags the sonar: use the latest transform if it is recent (only the attitude is used)
            try:
                tr = tf_buf.lookup_transform(P["surface_frame"], msg.header.frame_id, rospy.Time(0))
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
                return passthrough(msg, "no TF %s <- %s (%s)" % (P["surface_frame"], msg.header.frame_id, type(e).__name__))
            if abs((msg.header.stamp - tr.header.stamp).to_sec()) > P["tf_max_age"]:
                return passthrough(msg, "TF %s <- %s older than %.1f s" % (P["surface_frame"], msg.header.frame_id, P["tf_max_age"]))
            stats["latest_tf"] += 1
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException) as e:
            return passthrough(msg, "no TF %s <- %s (%s)" % (P["surface_frame"], msg.header.frame_id, type(e).__name__))
        q = tr.transform.rotation
        R = quat_to_R(q.x, q.y, q.z, q.w)
        off = {f.name: f.offset for f in msg.fields}
        raw = np.frombuffer(msg.data, np.uint8).reshape(n, msg.point_step)
        xyz = np.stack([raw[:, off[c]:off[c] + 4].copy().view("<f4")[:, 0] for c in "xyz"], axis=1)
        depth = sonar_depth(last_p["p"], P["surface_pressure"], P["water_density"], P["pressure_to_sonar_dz"])
        keep = below_surface(xyz, R, depth, P["margin"]) | ~np.isfinite(xyz).all(axis=1)
        out = PointCloud2(header=msg.header, height=1, width=int(keep.sum()), fields=msg.fields, is_bigendian=msg.is_bigendian,
                          point_step=msg.point_step, row_step=msg.point_step * int(keep.sum()), is_dense=msg.is_dense,
                          data=raw[keep].tobytes())
        pub.publish(out)
        stats["n"] += 1; stats["removed"] += 1.0 - keep.mean(); stats["depth"] += depth
        if stats["n"] % 50 == 0:
            k = stats["n"]
            rospy.loginfo("sonar_surface_filter: %d scans, mean %.0f %% of the echoes removed, mean sonar depth %.2f m, %d scans unfiltered, %d with the latest TF"
                          % (k, 100 * stats["removed"] / k, stats["depth"] / k, stats["passed"], stats["latest_tf"]))

    rospy.Subscriber(P["pressure_in"], FluidPressure, on_pressure, queue_size=10)
    rospy.Subscriber(P["input"], PointCloud2, on_cloud, queue_size=2, buff_size=2 ** 24)
    rospy.loginfo("sonar_surface_filter: %s -> %s (drop echoes above sonar depth - %.2f m; depth from %s, up from %s)"
                  % (P["input"], P["output"], P["margin"], P["pressure_in"], P["surface_frame"]))
    rospy.spin()


if __name__ == "__main__":
    main()
