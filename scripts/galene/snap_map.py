#!/usr/bin/env python3
"""Snapshot of the planner's Voxblox map next to the robot (galene planner test).
Usage: snap_map.py out.npz   (own ROS master via ROS_MASTER_URI; run with the robot env sourced)
Takes one /gbplanner_node/occupied_nodes (MarkerArray, voxel centres), one /msf_core/odometry and one /stereo/points2_filtered,
saves them, and prints how many occupied voxels lie within some radii of the robot and the distance to the nearest one.
Also takes one /gbplanner_node/tsdf_pointcloud (observed voxels + signed distance; saved as known/dist) and prints how much of the robot's planning
box and of the space ahead is observed and free (a vertex needs its whole box known free, so this tests "too little known-free space")."""
import sys
import numpy as np
import rospy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from sensor_msgs import point_cloud2 as pc2
from visualization_msgs.msg import MarkerArray

rospy.init_node("snap_map", anonymous=True, disable_signals=True)
t = 20.0
odom = rospy.wait_for_message("/msf_core/odometry", Odometry, timeout=t)
occ = rospy.wait_for_message("/gbplanner_node/occupied_nodes", MarkerArray, timeout=t)
pts = np.array([[p.x, p.y, p.z] for m in occ.markers for p in m.points], dtype=np.float32).reshape(-1, 3)
sizes = sorted({round(m.scale.x, 3) for m in occ.markers if m.points})
p = odom.pose.pose.position
q = odom.pose.pose.orientation
rob = np.array([p.x, p.y, p.z])

# Observed (known) voxels: /gbplanner_node/tsdf_pointcloud = every voxel with weight > 0, intensity = signed TSDF distance (> 0 free side).
# Optional: if it does not arrive, only the occupied snapshot is saved.
known = np.zeros((0, 3), dtype=np.float32)
dist = np.zeros(0, dtype=np.float32)
try:
    tsdf = rospy.wait_for_message("/gbplanner_node/tsdf_pointcloud", PointCloud2, timeout=t)
    arr = np.array(list(pc2.read_points(tsdf, field_names=("x", "y", "z", "intensity"), skip_nans=True)), dtype=np.float32).reshape(-1, 4)
    known, dist = arr[:, :3], arr[:, 3]
except Exception as e:
    print("no tsdf_pointcloud (%s): known-free check skipped" % e)
# Planning box (robot size + 2 x size_extension, galene config: 0.9 x 0.9 x 0.4 + 0.1 each side), rotated by the robot yaw.
BOX = np.array([1.1, 1.1, 0.6])
yaw = np.arctan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))
np.savez(sys.argv[1], occupied=pts, known=known, dist=dist, robot=rob, quat=np.array([q.x, q.y, q.z, q.w]), frame=odom.header.frame_id, stamp=odom.header.stamp.to_sec())
print("snapshot t=%.1f frame=%s robot=(%.2f, %.2f, %.2f) occupied voxels=%d (cube sizes %s)" % (odom.header.stamp.to_sec(), odom.header.frame_id, *rob, len(pts), sizes))
if len(pts):
    d = np.linalg.norm(pts - rob, axis=1)
    print("nearest occupied voxel %.2f m; within 0.5 m: %d, 1.0 m: %d, 1.5 m: %d, 2.0 m: %d, 3.0 m: %d" % (d.min(), *[(d < r).sum() for r in (0.5, 1.0, 1.5, 2.0, 3.0)]))
    print("occupied bbox min %s max %s" % (np.round(pts.min(0), 2), np.round(pts.max(0), 2)))
if len(known):
    rel = known - rob
    d = np.linalg.norm(rel, axis=1)
    free = dist > 0
    print("observed voxels %d (free side %d). Observed / free within 0.5 m: %d / %d, 1.0 m: %d / %d, 1.5 m: %d / %d, 2.0 m: %d / %d, 3.0 m: %d / %d" % (
        len(known), free.sum(), *[v for r in (0.5, 1.0, 1.5, 2.0, 3.0) for v in ((d < r).sum(), (free & (d < r)).sum())]))
    vs = sizes[0] if sizes else 0.2   # voxel edge; occupied cubes are drawn at voxel size
    c, s = np.cos(-yaw), np.sin(-yaw)
    loc = np.stack([c * rel[:, 0] - s * rel[:, 1], s * rel[:, 0] + c * rel[:, 1], rel[:, 2]], axis=1)
    inbox = np.all(np.abs(loc) <= BOX / 2, axis=1)
    expect = np.prod(BOX) / vs ** 3
    print("planning box %s m (voxel %.2f m, ~%.0f voxels): observed %d (%.0f%%), free %d (%.0f%%), occupied-side observed %d" % (
        BOX, vs, expect, inbox.sum(), 100 * inbox.sum() / expect, (inbox & free).sum(), 100 * (inbox & free).sum() / expect, (inbox & ~free).sum()))
    ahead = (loc[:, 0] > 0) & (np.abs(loc[:, 1]) < 1.0) & (np.abs(loc[:, 2]) < 1.0)
    print("observed free voxels ahead (x 0-3 m body, |y|,|z| < 1 m): %d, nearest observed ahead %.2f m" % (
        (ahead & free & (d < 3)).sum(), loc[ahead & free, 0].min() if (ahead & free).any() else float("nan")))
