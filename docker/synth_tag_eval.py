#!/usr/bin/env python
"""Synthetic positive control for LiDARTag (headless).

Simulates a 32-beam Velodyne ULTRA Puck (VLP-32C) scanning one 1.22 m
tag16h6 LiDARTag (pattern read from the authors' function dictionary in
lib/2/) floating in front of a far wall, at the distances of Table I of the
paper, face-on and rotated by 45 degrees. Each scan is published on
/velodyne_points. The node publishes one detection array per processed scan
on /LiDARTag/lidar_tag/LiDARTagDetectionArray (used here to count detections
and to keep publisher and detector in step); the estimated pose and decoded ID
are only written by the node to $LIDARTAG_OUT/tag_size<s>pose.txt (log_data),
which is read at the end and compared with the known pose (the node's
LiDARTagPose topic stays empty because its _tagToRobot() call is commented out
upstream). Results are printed and written to $LIDARTAG_OUT/synth.csv.
"""
from __future__ import print_function

import csv
import itertools
import math
import os
import sys
import threading

import numpy as np
import rospy
from sensor_msgs.msg import PointCloud2, PointField
from lidartag_msgs.msg import LiDARTagDetectionArray

# VLP-32C (ULTRA Puck) elevation angles in degrees, ring 0 = lowest
ELEV = [-25.0, -15.639, -11.31, -8.843, -7.254, -6.148, -5.333, -4.667, -4.0,
        -3.667, -3.333, -3.0, -2.667, -2.333, -2.0, -1.667, -1.333, -1.0,
        -0.667, -0.333, 0.0, 0.333, 0.667, 1.0, 1.333, 1.667, 2.333, 3.333,
        4.667, 7.0, 10.333, 15.0]
AZ_RES = 0.2          # degrees, 10 Hz
SENSOR_H = 1.0        # sensor height above the ground (m)
WALL_X = 30.0         # far wall
RANGE_SIGMA = float(os.environ.get('RANGE_SIGMA', '0.01'))
I_WHITE, I_BLACK, I_BG = 180.0, 10.0, 40.0
TAG_SIZE = 1.22
TAG_ID = int(os.environ.get('TAG_ID', '0'))      # pattern file used
EXPECT_ID = int(os.environ.get('EXPECT_ID', '-1'))  # ID the decoder should report
FRAMES = int(os.environ.get('FRAMES', '10'))
DISTANCES = [float(v) for v in os.environ.get(
    'DISTANCES', '2.15,4.29,5.90,7.97,10.12,12.14,13.87').split(',')]
MIRROR = float(os.environ.get('MIRROR', '-1'))
ROLL = float(os.environ.get('ROLL', '45'))
YAWS = [float(v) for v in os.environ.get('YAWS', '0,45').split(',')]


def load_pattern(lib_dir, tag_id):
    """Return a function (u, v) -> bit for in-plane tag coordinates."""
    path = os.path.join(lib_dir, '2', 'tag16_06_%05d_geometry.csv' % tag_id)
    with open(path) as f:
        rows = [[float(x) for x in r] for r in csv.reader(f)]
    ys, zs, bits = np.array(rows[1]), np.array(rows[2]), np.array(rows[3])
    uy, uz = np.unique(np.round(ys, 6)), np.unique(np.round(zs, 6))
    grid = np.zeros((len(uy), len(uz)))
    for y, z, b in zip(ys, zs, bits):
        grid[np.argmin(abs(uy - y)), np.argmin(abs(uz - z))] = b
    n = len(uy)

    def bit(u, v):
        iu = np.clip(((u + TAG_SIZE / 2) / TAG_SIZE * n).astype(int), 0, n - 1)
        iv = np.clip(((v + TAG_SIZE / 2) / TAG_SIZE * n).astype(int), 0, n - 1)
        return grid[iu, iv]
    return bit


def rot_z(deg):
    a = math.radians(deg)
    return np.array([[math.cos(a), -math.sin(a), 0],
                     [math.sin(a), math.cos(a), 0], [0, 0, 1]])


def rot_x(deg):
    a = math.radians(deg)
    return np.array([[1, 0, 0], [0, math.cos(a), -math.sin(a)],
                     [0, math.sin(a), math.cos(a)]])


def tag_rotation(yaw):
    """Tag frame (x = normal, y/z in plane) in the LiDAR frame: the tag is
    mounted as a diamond (rolled 45 deg about its normal, as the paper
    recommends) and turned by `yaw` about the vertical axis."""
    return rot_z(yaw).dot(rot_x(ROLL))


def scan(center, yaw, bit, rng):
    """Ray-cast one sweep."""
    rt = tag_rotation(yaw)
    normal, ey, ez = rt[:, 0], rt[:, 1], rt[:, 2]
    az = np.radians(np.arange(-180.0, 180.0, AZ_RES))
    pts = []
    for ring, el in enumerate(ELEV):
        e = math.radians(el)
        d = np.stack([np.cos(e) * np.cos(az), np.cos(e) * np.sin(az),
                      np.full_like(az, math.sin(e))], 1)
        r = np.full(len(az), np.inf)
        inten = np.full(len(az), I_BG)
        # ground plane z = -SENSOR_H
        if e < 0:
            r = np.minimum(r, -SENSOR_H / d[:, 2])
        # far wall x = WALL_X (and its mirror)
        with np.errstate(divide='ignore'):
            rw = np.where(np.abs(d[:, 0]) > 1e-6, WALL_X / np.abs(d[:, 0]), np.inf)
        r = np.minimum(r, rw)
        # tag plane
        den = d.dot(normal)
        with np.errstate(divide='ignore', invalid='ignore'):
            rp = center.dot(normal) / den
        hit = rp > 0
        p = d * rp[:, None]
        u = (p - center).dot(ey)
        v = (p - center).dot(ez)
        hit &= (np.abs(u) <= TAG_SIZE / 2) & (np.abs(v) <= TAG_SIZE / 2) & (rp < r)
        r = np.where(hit, rp, r)
        inten = np.where(hit, np.where(bit(MIRROR * u, v) > 0.5, I_WHITE, I_BLACK), inten)
        ok = np.isfinite(r) & (r < 100)
        r = np.where(ok, r + rng.normal(0, RANGE_SIGMA, len(r)), 0.0)
        xyz = d * r[:, None]
        for k in np.nonzero(ok)[0]:
            pts.append((xyz[k, 0], xyz[k, 1], xyz[k, 2], inten[k], ring))
    return pts


def to_msg(pts, seq):
    dt = np.dtype([('x', '<f4'), ('y', '<f4'), ('z', '<f4'),
                   ('intensity', '<f4'), ('ring', '<u2'), ('pad', '<u2')])
    arr = np.array([p + (0,) for p in pts], dtype=dt)
    msg = PointCloud2()
    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = 'velodyne'
    msg.header.seq = seq
    msg.height, msg.width = 1, len(arr)
    msg.fields = [PointField('x', 0, PointField.FLOAT32, 1),
                  PointField('y', 4, PointField.FLOAT32, 1),
                  PointField('z', 8, PointField.FLOAT32, 1),
                  PointField('intensity', 12, PointField.FLOAT32, 1),
                  PointField('ring', 16, PointField.UINT16, 1)]
    msg.is_bigendian = False
    msg.point_step = 20
    msg.row_step = 20 * len(arr)
    msg.is_dense = True
    msg.data = arr.tobytes()
    return msg


def quat_to_r(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def axis_perms():
    out = []
    for perm in itertools.permutations(range(3)):
        for signs in itertools.product([1, -1], repeat=3):
            m = np.zeros((3, 3))
            for i in range(3):
                m[i, perm[i]] = signs[i]
            if np.linalg.det(m) > 0:
                out.append(m)
    return out


def read_poses(out_dir):
    """iter -> [(size, id, position, rotation)] from the node's pose logs."""
    poses = {}
    for name in sorted(os.listdir(out_dir)):
        if not (name.startswith('tag_size') and name.endswith('pose.txt')):
            continue
        size = float(name[len('tag_size'):-len('pose.txt')])
        with open(os.path.join(out_dir, name)) as fh:
            for line in fh:
                v = line.strip().split(',')
                if len(v) < 15 or not v[0].strip().isdigit():
                    continue
                v = [float(x) for x in v]
                poses.setdefault(int(v[0]), []).append(
                    (size, int(v[1]), np.array(v[3:6]),
                     np.array(v[6:15]).reshape(3, 3)))
    return poses


def read_timing(out_dir, iters):
    """Total per-scan duration (ms) logged by the node for the given iters."""
    path = os.path.join(out_dir, 'timing_all.txt')
    out = []
    if not os.path.exists(path):
        return out
    with open(path) as fh:
        for line in fh:
            v = line.strip().split(',')
            if len(v) > 1 and v[0].strip().isdigit() and int(v[0]) in iters:
                out.append(float(v[1]))
    return out


def geodesic_deg(r):
    return math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(r) - 1) / 2))))


class Evaluator(object):
    def __init__(self):
        self.cv = threading.Condition()
        self.last = None
        self.count = 0
        rospy.Subscriber('/LiDARTag/lidar_tag/LiDARTagDetectionArray',
                         LiDARTagDetectionArray, self.cb, queue_size=100)

    def cb(self, msg):
        with self.cv:
            self.last = msg
            self.count += 1
            self.cv.notify_all()

    def wait_new(self, n0, timeout):
        end = rospy.get_time() + timeout
        with self.cv:
            while self.count <= n0 and not rospy.is_shutdown():
                left = end - rospy.get_time()
                if left <= 0:
                    return None
                self.cv.wait(left)
            return self.last


def main():
    rospy.init_node('synth_tag_eval')
    lib_dir = rospy.get_param('~library_path')
    out_dir = os.environ.get('LIDARTAG_OUT', '.')
    bit = load_pattern(lib_dir, TAG_ID)
    pub = rospy.Publisher('/velodyne_points', PointCloud2, queue_size=5)
    ev = Evaluator()
    rng = np.random.RandomState(0)
    perms = axis_perms()
    rospy.sleep(1.0)

    # Warm-up: the node analyses the first scans (up to 100 or 3 s CPU)
    # before it starts detecting. Publish background-only scans until the
    # first detection array arrives.
    warm = to_msg(scan(np.array([200.0, 0, 0]), 0.0, bit, rng), 0)
    seq = 1
    t0 = rospy.get_time()
    while ev.count == 0 and not rospy.is_shutdown():
        warm.header.seq = seq
        warm.header.stamp = rospy.Time.now()
        pub.publish(warm)
        seq += 1
        rospy.sleep(0.05)
        if rospy.get_time() - t0 > 120:
            print('[synth] node never produced output')
            return 2
    # let the node drain the warm-up scans still queued
    last = -1
    while ev.count != last and not rospy.is_shutdown():
        last = ev.count
        rospy.sleep(2.0)
    print('[synth] node ready after %d warm-up scans (%d processed)' % (seq, ev.count))

    frames = []   # (yaw, dist, frame, iter, n_det)
    for yaw in YAWS:
        for dist in DISTANCES:
            for f in range(FRAMES):
                msg = to_msg(scan(np.array([dist, 0.0, 0.0]), yaw, bit, rng), seq)
                seq += 1
                n0 = ev.count
                pub.publish(msg)
                res = ev.wait_new(n0, 20.0)
                if res is None or res.header.stamp != msg.header.stamp:
                    print('[synth] lost sync at yaw %g dist %g frame %d' % (yaw, dist, f))
                    frames.append((yaw, dist, f, None, 0))
                    continue
                frames.append((yaw, dist, f, ev.count - 1, len(res.detections)))
    rospy.sleep(1.0)
    poses = read_poses(out_dir)
    rows = []
    for yaw, dist, f, it, ndet in frames:
        center = np.array([dist, 0.0, 0.0])
        r_true = tag_rotation(yaw)
        best = None
        for size, tid, p, r_est in poses.get(it, []):
            terr = np.linalg.norm(p - center)
            if best is None or terr < best[0]:
                best = (terr, size, tid, r_est)
        if best is None or best[0] > 0.5 or abs(best[1] - TAG_SIZE) > 1e-3:
            rows.append((yaw, dist, f, ndet, 0, -1, '', ''))
            continue
        if np.linalg.det(best[3]) < 0:
            rerr = 'improper'   # the node logged a reflection, not a rotation
        else:
            # the tag frame convention of the node is unknown: take the
            # smallest misalignment over the 24 axis relabellings
            rerr = '%.3f' % min(geodesic_deg(best[3].T.dot(r_true).dot(m))
                                for m in perms)
        rows.append((yaw, dist, f, ndet, 1, best[2],
                     '%.2f' % (best[0] * 1000), rerr))
    path = os.path.join(out_dir, 'synth.csv')
    with open(path, 'w') as fh:
        w = csv.writer(fh)
        w.writerow(['yaw_deg', 'dist_m', 'frame', 'n_det', 'detected', 'id',
                    'trans_err_mm', 'rot_err_deg'])
        w.writerows(rows)

    print('[synth] yaw  dist  frames  detected  correct_id  trans_err_mm(mean)  rot_err_deg(mean)')
    tot = det = cid = fp = 0
    terrs, rerrs = [], []
    for yaw in YAWS:
        for dist in DISTANCES:
            sel = [r for r in rows if r[0] == yaw and r[1] == dist]
            dd = [r for r in sel if r[4]]
            ok = [r for r in dd if r[5] == (TAG_ID if EXPECT_ID < 0 else EXPECT_ID)]
            te = [float(r[6]) for r in dd]
            re_ = [float(r[7]) for r in dd if r[7] != 'improper']
            tot += len(sel)
            det += len(dd)
            cid += len(ok)
            fp += sum(max(0, r[3] - r[4]) for r in sel)
            terrs += te
            rerrs += re_
            print('[synth] %4.0f %5.2f %6d %9d %11d %18s %18s' % (
                yaw, dist, len(sel), len(dd), len(ok),
                '%.2f' % np.mean(te) if te else '-',
                '%.3f' % np.mean(re_) if re_ else '-'))
    print('[synth] total scans %d, detected %d (%.1f%%), correct ID %d, extra detections %d' % (
        tot, det, 100.0 * det / max(tot, 1), cid, fp))
    if terrs:
        print('[synth] translation error mm: mean %.2f median %.2f; rotation error deg: mean %.3f median %.3f' % (
            np.mean(terrs), np.median(terrs),
            np.mean(rerrs) if rerrs else float('nan'),
            np.median(rerrs) if rerrs else float('nan')))
    iters = set(fr[3] for fr in frames if fr[3] is not None)
    durs = read_timing(out_dir, iters)
    if durs:
        print('[synth] node time per scan (timing_all.txt, %d scans): mean %.2f ms (%.1f Hz), median %.2f ms' % (
            len(durs), np.mean(durs), 1000.0 / np.mean(durs), np.median(durs)))
    with open(os.path.join(out_dir, 'synth_summary.txt'), 'w') as fh:
        fh.write('%d %d %d %d\n' % (tot, det, cid, fp))
    return 0


if __name__ == '__main__':
    sys.exit(main())
