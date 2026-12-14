#!/usr/bin/env python
"""Headless driver for the exploration_sim.launch demo (ROS Melodic, Python 2/3).

Triggers the exploration through the README service, records ground-truth, drifted and
loop-corrected odometry, counts mock loop closures, waits until the FSM reaches FINISH
(or TIMEOUT) and compares the final occupancy map with the ground-truth point cloud.
"""
from __future__ import print_function

import os
import sys

import numpy as np
import rospy
from nav_msgs.msg import Odometry, Path
from scipy.spatial import cKDTree
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Empty


def cloud_xyz(msg):
    """Return an (N, 3) array with the x, y, z fields of a PointCloud2."""
    offs = {f.name: f.offset for f in msg.fields}
    raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, msg.point_step)
    cols = [raw[:, offs[k]:offs[k] + 4].copy().view(np.float32).ravel() for k in ("x", "y", "z")]
    pts = np.stack(cols, axis=1).astype(np.float64)
    return pts[np.isfinite(pts).all(axis=1)]


class Monitor(object):
    def __init__(self, out_dir, launch_log):
        self.out_dir = out_dir
        self.launch_log = launch_log
        self.latest = {}
        self.samples = []  # t, gt xyz, drift xyz, corrected xyz
        self.loops = 0
        self.gt_cloud = None
        self.map_cloud = None
        rospy.Subscriber("/visual_slam/odom", Odometry, self.odom_cb, "gt")
        rospy.Subscriber("/state_ukf/odom", Odometry, self.odom_cb, "drift")
        rospy.Subscriber("/mock_loop/odometry", Odometry, self.odom_cb, "corr")
        rospy.Subscriber("/loop_fusion/path_optimization_trigger", Path, self.loop_cb)
        rospy.Subscriber("/map_generator/global_cloud", PointCloud2, self.gt_cb)
        rospy.Subscriber("/sdf_map/occupancy_all", PointCloud2, self.map_cb)

    def odom_cb(self, msg, key):
        p = msg.pose.pose.position
        self.latest[key] = (p.x, p.y, p.z)
        if key == "gt" and "drift" in self.latest and "corr" in self.latest:
            t = msg.header.stamp.to_sec()
            if not self.samples or t - self.samples[-1][0] >= 0.1:
                self.samples.append((t,) + self.latest["gt"] + self.latest["drift"] + self.latest["corr"])

    def loop_cb(self, _msg):
        self.loops += 1

    def gt_cb(self, msg):
        if self.gt_cloud is None:
            self.gt_cloud = cloud_xyz(msg)

    def map_cb(self, msg):
        self.map_cloud = msg

    def fsm_finished(self):
        try:
            with open(self.launch_log) as f:
                return "to FINISH" in f.read()
        except IOError:
            return False


def main():
    out_dir = os.environ["DEMO_OUT"]
    timeout = float(os.environ.get("TIMEOUT", "600"))
    rospy.init_node("demo_monitor", anonymous=True)
    mon = Monitor(out_dir, os.path.join(out_dir, "roslaunch.log"))

    rospy.loginfo("[demo] waiting for /exploration_node/exploration_start")
    rospy.wait_for_service("/exploration_node/exploration_start", timeout=180)
    t_wait = rospy.Time.now()
    while not rospy.is_shutdown() and "corr" not in mon.latest:
        if (rospy.Time.now() - t_wait).to_sec() > 120:
            print("[demo] no /mock_loop/odometry after 120 s")
            break
        rospy.sleep(0.5)
    rospy.sleep(3.0)
    rospy.ServiceProxy("/exploration_node/exploration_start", Empty)()
    t0 = rospy.Time.now()
    print("[demo] exploration triggered")
    sys.stdout.flush()

    finished = False
    while not rospy.is_shutdown():
        el = (rospy.Time.now() - t0).to_sec()
        if mon.fsm_finished():
            finished = True
            break
        if el > timeout:
            break
        if int(el) % 30 == 0:
            print("[demo] t=%.0f s samples=%d loop_closures=%d" % (el, len(mon.samples), mon.loops))
            sys.stdout.flush()
            rospy.sleep(1.0)
        rospy.sleep(0.5)
    elapsed = (rospy.Time.now() - t0).to_sec()
    rospy.sleep(2.0)  # let the last occupancy map arrive

    s = np.array(mon.samples)
    np.savetxt(os.path.join(out_dir, "odometry.csv"), s, delimiter=",",
               header="t,gt_x,gt_y,gt_z,drift_x,drift_y,drift_z,corr_x,corr_y,corr_z", comments="")
    gt, dr, co = s[:, 1:4], s[:, 4:7], s[:, 7:10]
    dist = float(np.sum(np.linalg.norm(np.diff(gt, axis=0), axis=1)))
    e_dr = np.linalg.norm(dr - gt, axis=1)
    e_co = np.linalg.norm(co - gt, axis=1)
    print("[result] finished=%s time=%.1f s distance=%.1f m loop_closures=%d" % (finished, elapsed, dist, mon.loops))
    print("[result] drifted odometry error vs ground truth: final %.2f m, mean %.2f m, max %.2f m"
          % (e_dr[-1], e_dr.mean(), e_dr.max()))
    print("[result] loop-corrected pose error vs ground truth: final %.2f m, mean %.2f m, max %.2f m"
          % (e_co[-1], e_co.mean(), e_co.max()))

    map_ok = False
    if mon.gt_cloud is not None and mon.map_cloud is not None:
        occ = cloud_xyz(mon.map_cloud)
        gtc = mon.gt_cloud
        np.savetxt(os.path.join(out_dir, "occupancy_final.xyz"), occ, fmt="%.2f")
        d, _ = cKDTree(gtc).query(occ)
        # ground-truth points inside the explored box at the mapped heights (completeness)
        box = (gtc[:, 0] > -8) & (gtc[:, 0] < 8) & (gtc[:, 1] > -10) & (gtc[:, 1] < 10) & \
              (gtc[:, 2] > 0.1) & (gtc[:, 2] < occ[:, 2].max() if len(occ) else 1.0)
        dg, _ = cKDTree(occ).query(gtc[box]) if len(occ) else (np.array([np.inf]), None)
        print("[result] occupancy map: %d occupied voxels; distance to ground-truth cloud: mean %.3f m, "
              "median %.3f m, %.1f%% within 0.2 m, %.1f%% beyond 0.5 m"
              % (len(occ), d.mean(), np.median(d), 100.0 * np.mean(d <= 0.2), 100.0 * np.mean(d > 0.5)))
        print("[result] ground-truth obstacle points in the box covered by the map (<=0.2 m): %.1f%% of %d"
              % (100.0 * np.mean(dg <= 0.2), int(box.sum())))
        map_ok = len(occ) > 0 and np.mean(d <= 0.2) > 0.8
    else:
        print("[result] occupancy map or ground-truth cloud not received")

    ok = finished and map_ok and dist > 10.0
    print("[demo] RESULT: %s" % ("PASS" if ok else "FAIL"))
    sys.stdout.flush()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
