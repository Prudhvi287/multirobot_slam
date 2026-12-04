#!/usr/bin/env python3
"""Where do the front-end bytes go? Reads Swarm-SLAM's log.csv (written by the back end) and compares it with the descriptor traffic.

total_front_end_cumulative_communication_bytes in log.csv = descriptor bytes (global descriptors, 'detection') + verification
point-cloud bytes ('local descriptors'), summed over the robots' reports. Upper bound for descriptors: keyframes x descriptor size
(each keyframe's descriptor is published once). The rest is an upper bound for everything else the front end sent.

Usage:  python3 byte_breakdown.py SNAPSHOT_FOLDER [SNAPSHOT_FOLDER ...]  [--desc-bytes 4800]
        (a snapshot folder contains log.csv, e.g. .../<run>_experiment_robot_0/05-11-2026_19-59-28)
Caveats printed with the result: the log counts bytes only if evaluation.enable_logs was on; a 'rest' near zero or
negative means the descriptor count and the log disagree (descriptors not all sent yet, or different counting) - then
measure live with:   ros2 topic bw /cslam/local_descriptors     and     ros2 topic bw /cslam/global_descriptors  (names: ros2 topic list | grep -i cslam)
"""
import sys, os

def read_log(path):
    d = {}
    for line in open(path):
        if ',' in line:
            k, v = line.strip().split(',', 1)
            d.setdefault(k, v)
    return d

def main():
    args = sys.argv[1:]; desc = 4800
    if '--desc-bytes' in args:
        i = args.index('--desc-bytes'); desc = int(args[i + 1]); del args[i:i + 2]
    if not args: print(__doc__); return
    print('%-60s %9s %12s %14s %12s %8s' % ('snapshot', 'keyframes', 'logged B', 'descriptors<=B', 'rest B', 'rest %'))
    for p in args:
        lp = os.path.join(p, 'log.csv')
        if not os.path.exists(lp): print(p, 'has no log.csv'); continue
        L = read_log(lp)
        n = int(L.get('nb_vertices', 0)); tot = int(L.get('total_front_end_cumulative_communication_bytes', 0))
        ub = n * desc; rest = tot - ub
        print('%-60s %9d %12d %14d %12d %7.1f%%' % (p[-60:], n, tot, ub, rest, 100.0 * rest / tot if tot else float('nan')))
        print('   successful / failed registrations: %s / %s' % (L.get('total_nb_successful_matches'), L.get('total_nb_failed_matches')))
    print('\nReading: if the logged total is close to keyframes x %d B, descriptors are almost all of the front-end traffic.' % desc)

if __name__ == '__main__':
    main()
