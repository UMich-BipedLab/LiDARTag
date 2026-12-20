#!/usr/bin/env python
"""Summarise LiDARTag's own log files (stats.txt, timing_all.txt,
tag_size*pose.txt) for a false-positive run on a scene without tags.

Usage: eval_logs.py <outputs_dir> <label>
Prints one line with processed scans, remaining clusters (= detections) and
per-scan time, and exits 0 if no detection was logged, 1 otherwise.
"""
from __future__ import print_function

import os
import sys


def rows(path):
    out = []
    if not os.path.exists(path):
        return out
    with open(path) as fh:
        for line in fh:
            v = [x.strip() for x in line.strip().split(',')]
            if len(v) > 1 and v[0].isdigit():
                out.append(v)
    return out


def main():
    out_dir, label = sys.argv[1], sys.argv[2]
    stats = rows(os.path.join(out_dir, 'stats.txt'))
    timing = rows(os.path.join(out_dir, 'timing_all.txt'))
    poses = 0
    for name in os.listdir(out_dir):
        if name.startswith('tag_size') and name.endswith('pose.txt'):
            poses += len(rows(os.path.join(out_dir, name)))
    scans = len(stats)
    remaining = sum(int(r[-1]) for r in stats)
    points = sum(int(r[1]) for r in stats) / float(max(scans, 1))
    poi = sum(int(r[2]) for r in stats) / float(max(scans, 1))
    clusters = sum(int(r[3]) for r in stats) / float(max(scans, 1))
    durs = sorted(float(r[1]) for r in timing)
    mean_ms = sum(durs) / len(durs) if durs else float('nan')
    med_ms = durs[len(durs) // 2] if durs else float('nan')
    print('[fp] %s: processed scans %d, pc-size column mean %.0f (last message only), PoI/scan %.1f, '
          'clusters/scan %.1f, remaining clusters (detections) %d, logged poses %d, '
          'time/scan mean %.2f ms median %.2f ms' % (
              label, scans, points, poi, clusters, remaining, poses, mean_ms, med_ms))
    names = ['min return', 'max return', 'plane fitting', 'plane outliers',
             'boundary points', 'ring points', 'no edges', 'line fitting',
             'pose optimization', 'decoding failure']
    means = [sum(int(r[4 + k]) for r in stats) / float(max(scans, 1))
             for k in range(len(names))]
    print('[fp] %s: rejected clusters per scan (cf. paper Table III): %s' % (
        label, ', '.join('%s %.2f' % (n, m) for n, m in zip(names, means))))
    return 0 if (scans > 0 and remaining == 0 and poses == 0) else 1


if __name__ == '__main__':
    sys.exit(main())
