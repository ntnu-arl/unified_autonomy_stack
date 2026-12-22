#!/usr/bin/env python3
"""Sonar elevation flip (2026-12-22): republishes the Sonar 3D-15 driver cloud with z negated in the sonar frame.

The driver's elevation sign is inverted: points above the sonar's centre line come out below it, and the reverse (pool65/75 bags: the
pool walls overhang ~20 deg with the driver's sign and lean as the pool does with z negated; stereo vs sonar only fits flipped; MIMOSA's
pool65 sonar map ~40 % sharper). A mirror is not a rotation, so the sonar extrinsic (sonar_planner TF, T_B_S) cannot fix it: the points
themselves are flipped here, before every consumer (sonar_surface_filter.py, sonar_freespace.py, the planner, MIMOSA, the CBF).
run_live_planner_galene.sh starts it with SONAR_FLIP=1 (default).

Header (stamp, frame_id), layout and every other field (range, intensity, ...) are kept; NaN z stays NaN. Same operation as the offline
tool flip_sonar_bag.py (uas_underwater_integration_extras/tools/mimosa_replay/).
Params (~): input (/sonar3d_driver/range_image/points), output (/sonar/points_flipped).
Python 3.8 (galene).
"""
import numpy as np


def flip_z(data, point_step, z_offset, big_endian=False):
    """Bytes of a PointCloud2 data buffer with the float32 field at z_offset negated in every point."""
    raw = np.frombuffer(data, np.uint8).reshape(-1, point_step).copy()
    dt = np.dtype(">f4" if big_endian else "<f4")
    z = np.ascontiguousarray(raw[:, z_offset:z_offset + 4]).view(dt)[:, 0]
    raw[:, z_offset:z_offset + 4] = (-z).astype(dt).view(np.uint8).reshape(-1, 4)
    return raw.tobytes()


def main():
    import rospy
    from sensor_msgs.msg import PointCloud2, PointField

    rospy.init_node("sonar_flip")
    P = {k: rospy.get_param("~" + k, v) for k, v in dict(input="/sonar3d_driver/range_image/points",
                                                            output="/sonar/points_flipped").items()}
    pub = rospy.Publisher(P["output"], PointCloud2, queue_size=2)
    stats = {"n": 0}

    def cb(m):
        fz = [f for f in m.fields if f.name == "z"]
        if not fz or fz[0].datatype != PointField.FLOAT32:
            rospy.logerr_throttle(10, "sonar_flip: no float32 z field in %s: scan dropped" % P["input"])
            return
        if m.data:
            m.data = flip_z(m.data, m.point_step, fz[0].offset, m.is_bigendian)
        pub.publish(m)
        stats["n"] += 1
        if stats["n"] == 1:
            rospy.loginfo("sonar_flip: first scan flipped (%d points, frame %s)", m.width * m.height, m.header.frame_id)

    rospy.Subscriber(P["input"], PointCloud2, cb, queue_size=2, tcp_nodelay=True)
    rospy.loginfo("sonar_flip: %s -> %s (z negated)", P["input"], P["output"])
    rospy.spin()


if __name__ == "__main__":
    main()
