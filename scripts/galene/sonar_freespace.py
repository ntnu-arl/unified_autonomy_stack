#!/usr/bin/env python3
"""Free-space cloud for the Sonar 3D-15 (2026-11-19, pool24): fake points for beams that see open water.

The planner's sonar map only has rays to the echoes that pass its range filter (0.6-5 m): in pool24 13 % of the 256 x 64 beams. Beams
with no echo, or with an echo beyond the filter's max range (far walls at 6-8 m), cast no ray, so the space in front stays UNKNOWN and
GBPlanner treats it as blocked (graph stops ~2 m ahead). This node publishes, in the sonar's frame, one point at `free_range` along every
such beam; Voxblox integrates it as a free-space cloud (gbplanner_galene.launch freespace_in:=<topic>, `use_freespace_pointcloud: True`
in the voxblox config): those rays only CLEAR voxels, nothing is marked occupied. Same idea as /stereo/freespace (raft_stereo_ros).

Beam grid (read from pool24): bearing atan2(y, x) in [-45, 45] deg, 256 beams; elevation atan2(z, hypot(x, y)) in [-20, 20] deg, 64 beams;
the cloud's "range" field = point distance. Beams with an echo nearer than r_min (robot/tether clutter) are NOT cleared (stay unknown).
Assumption: no echo = open water. A wall hit at a very grazing angle can also return nothing; such a wall would be cleared, as with the
stereo free space.

Params (~): input (/sonar3d_driver/range_image/points), output (/sonar/freespace), r_min 0.6, r_max 5.0 (= the planner's sonar range filter),
free_range 6.0 (> voxblox max_ray_length_m 5.0 + truncation 0.8: the ray end is outside the map's reach), decimate 2 (every 2nd beam
in bearing and elevation), n_az 256, n_el 64, az_max 45, el_max 20 (deg).

Wall clip (2026-11-20, pool30 wall hit): at a wall only ~60-70 % of the beams echo per scan, and every dropout became a free ray to 6 m
straight through the wall. clip_window w (beams, 0 = off = old behaviour): each free beam looks at the nearest echo (any range, also
< r_min and > r_max) within +-w beams in bearing and elevation and is shortened so the CLEARED part stops clip_margin (m) in front of it.
Voxblox clears a free-space point only up to (distance - truncation) (integrator_utils.cc RayCaster), so the point goes to
echo - clip_margin + truncation (truncation 0.8 = voxblox_config_sonar.yaml). Rays that would clear < min_clear (m) are dropped.
"""
import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs import point_cloud2 as pc2

rospy.init_node("sonar_freespace")
P = {k: rospy.get_param("~" + k, v) for k, v in dict(input="/sonar3d_driver/range_image/points", output="/sonar/freespace", r_min=0.6,
                                                         r_max=5.0, free_range=6.0, decimate=2, n_az=256, n_el=64, az_max=45.0,
                                                         el_max=20.0, clip_window=0, clip_margin=0.5, truncation=0.8,
                                                         min_clear=0.3).items()}
az = np.radians(np.linspace(-P["az_max"], P["az_max"], P["n_az"]))
el = np.radians(np.linspace(-P["el_max"], P["el_max"], P["n_el"]))
AZ, EL = np.meshgrid(az, el)                                   # (n_el, n_az)
DIR = np.stack([np.cos(EL) * np.cos(AZ), np.cos(EL) * np.sin(AZ), np.sin(EL)], axis=-1).astype(np.float32)
KEEP = np.zeros(AZ.shape, bool); KEEP[::P["decimate"], ::P["decimate"]] = True
daz, del_ = az[1] - az[0], el[1] - el[0]
FIELDS = [PointField("x", 0, PointField.FLOAT32, 1), PointField("y", 4, PointField.FLOAT32, 1), PointField("z", 8, PointField.FLOAT32, 1)]
pub = rospy.Publisher(P["output"], PointCloud2, queue_size=2)
stats = {"n": 0, "free": 0.0, "clipped": 0.0, "dropped": 0.0}
W = int(P["clip_window"])


def window_min(img, w):
    """min over +-w beams in elevation and bearing (edges padded with inf)."""
    pad = np.pad(img, w, constant_values=np.inf)
    out = np.full_like(img, np.inf)
    for di in range(2 * w + 1):
        for dj in range(2 * w + 1):
            np.minimum(out, pad[di:di + img.shape[0], dj:dj + img.shape[1]], out=out)
    return out


def cb(msg):
    pts = np.array(list(pc2.read_points(msg, field_names=("x", "y", "z"), skip_nans=True)), dtype=np.float32).reshape(-1, 3)
    near = np.zeros(AZ.shape, bool)       # beams with an echo inside r_max: normal rays (echo < r_min: leave unknown)
    echo = np.full(AZ.shape, np.inf, np.float32)   # nearest echo per beam, any range (wall clip)
    if len(pts):
        r = np.linalg.norm(pts, axis=1)
        a = np.arctan2(pts[:, 1], pts[:, 0]); e = np.arctan2(pts[:, 2], np.hypot(pts[:, 0], pts[:, 1]))
        ia = np.clip(np.rint((a - az[0]) / daz).astype(int), 0, P["n_az"] - 1)
        ie = np.clip(np.rint((e - el[0]) / del_).astype(int), 0, P["n_el"] - 1)
        s = r <= P["r_max"]
        near[ie[s], ia[s]] = True
        np.minimum.at(echo, (ie, ia), r)
    free = KEEP & ~near
    rng = np.full(AZ.shape, P["free_range"], np.float32)
    n_clip = n_drop = 0
    if W > 0:
        clear_to = window_min(echo, W) - P["clip_margin"]            # where the cleared part has to stop
        clip = free & (clear_to + P["truncation"] < P["free_range"])
        drop = clip & (clear_to < P["min_clear"])
        rng[clip] = clear_to[clip] + P["truncation"]
        free &= ~drop
        n_clip, n_drop = int((clip & ~drop).sum()), int(drop.sum())
    out = pc2.create_cloud(msg.header, FIELDS, (DIR[free] * rng[free][:, None]).tolist())
    pub.publish(out)
    nk = KEEP.sum()
    stats["n"] += 1; stats["free"] += free.sum() / nk; stats["clipped"] += n_clip / nk; stats["dropped"] += n_drop / nk
    if stats["n"] % 50 == 0:
        n = stats["n"]
        rospy.loginfo("sonar_freespace: %d scans, mean of the kept beams: %.0f %% free (%.0f %% of them shortened at an echo), %.0f %% dropped"
                      % (n, 100 * stats["free"] / n, 100 * stats["clipped"] / max(stats["free"], 1e-9), 100 * stats["dropped"] / n))


rospy.Subscriber(P["input"], PointCloud2, cb, queue_size=2, buff_size=2 ** 24)
rospy.loginfo("sonar_freespace: %s -> %s (free at %.1f m for beams without an echo <= %.1f m, decimate %d, wall clip %s)"
              % (P["input"], P["output"], P["free_range"], P["r_max"], P["decimate"],
                 "+-%d beams, stop %.2f m before the echo" % (W, P["clip_margin"]) if W > 0 else "off"))
rospy.spin()
