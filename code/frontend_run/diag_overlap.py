#!/usr/bin/env python3
"""Why is the AP so low?  Three checks on the extracted descriptors.
 1. How much do the robots' trajectories overlap (nearest GPS distance between robots)?
 2. For queries that do have a true neighbour, how does the similarity to the true place rank among the whole
    bank (rank 1 = best of all keyframes), for lidar and for camera?
 3. Do the loop closures Swarm-SLAM itself accepted in the run (given with --pairs) look like true places by GPS and score?
Usage: python3 diag_overlap.py --feat feats [--radius 10] [--pairs 0:643:2:1169,0:737:2:1258,0:646:2:1172]"""
import argparse, os, sys
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sc_fast
from gps_utils import to_enu, LOW

ap = argparse.ArgumentParser()
ap.add_argument('--feat', required=True); ap.add_argument('--radius', type=float, default=10.0)
ap.add_argument('--pairs', default='')
ap.add_argument('--max-queries', type=int, default=60, help='per robot pair, evenly sampled (each query costs ~1 s)')
a = ap.parse_args()
F = {}
for r in (0, 1, 2):
    z = np.load(os.path.join(a.feat, 'robot%d.npz' % r))
    kf = z['ids'].astype(np.int64) & LOW
    if len(np.unique(kf)) < len(kf):
        print('robot %d: ids not unique, using row index' % r); kf = np.arange(len(kf), dtype=np.int64)
    F[r] = dict(kf=kf, sc=z['sc'].astype(np.float64), gps=z['gps'])
    cp = z['cp'].astype(np.float64); F[r]['cp'] = cp / np.linalg.norm(cp, axis=1, keepdims=True)
ref = F[0]['gps'][np.isfinite(F[0]['gps'][:, 0])][0]
for r in F:
    F[r]['xy'] = to_enu(F[r]['gps'], ref)[:, :2]

print('== 1. trajectory overlap: share of keyframes with another robot within R metres')
for q in F:
    for b in F:
        if q == b: continue
        d = np.linalg.norm(F[q]['xy'][:, None, :] - F[b]['xy'][None, :, :], axis=2)
        dm = np.nanmin(d, axis=1)
        print('  r%d -> r%d: within 5 m %4d, 10 m %4d, 25 m %4d of %d keyframes; median nearest %.0f m' % (
            q, b, (dm < 5).sum(), (dm < 10).sum(), (dm < 25).sum(), len(dm), np.nanmedian(dm)))

print('== 2. rank of the true place in the bank (1 = best of all), queries with a neighbour within %.0f m' % a.radius)
rows = []
for q in F:
    for b in F:
        if q == b: continue
        d = np.linalg.norm(F[q]['xy'][:, None, :] - F[b]['xy'][None, :, :], axis=2)
        cand = np.where(np.nanmin(d, axis=1) < a.radius)[0]
        if len(cand) > a.max_queries:
            cand = cand[np.linspace(0, len(cand) - 1, a.max_queries).astype(int)]
        for i in cand:
            jt = int(np.nanargmin(d[i]))
            sl = sc_fast.sc_similarity_many(F[q]['sc'][i], F[b]['sc'])
            sc_ = F[b]['cp'] @ F[q]['cp'][i]
            rows.append((q, b, i, d[i, jt], int((sl > sl[jt]).sum()) + 1, int((sc_ > sc_[jt]).sum()) + 1,
                         sl[jt], sl.max(), sc_[jt], sc_.max()))
R = np.array(rows)
if len(R):
    for name, col in (('lidar ', 4), ('camera', 5)):
        rk = R[:, col]
        print('  %s: n=%d  rank1 %.0f%%  top5 %.0f%%  top20 %.0f%%  median rank %.0f' % (
            name, len(rk), 100 * (rk == 1).mean(), 100 * (rk <= 5).mean(), 100 * (rk <= 20).mean(), np.median(rk)))
    print('  lidar sim at true place: median %.3f   best in bank: median %.3f' % (np.median(R[:, 6]), np.median(R[:, 7])))
    print('  camera sim at true place: median %.3f   best in bank: median %.3f' % (np.median(R[:, 8]), np.median(R[:, 9])))
else:
    print('  no query has a neighbour within %.0f m' % a.radius)

if a.pairs:
    print('== 3. pairs Swarm-SLAM accepted in the run (robot:kf:robot:kf)')
    for p in a.pairs.split(','):
        r0, k0, r1, k1 = [int(x) for x in p.split(':')]
        i = int(np.where(F[r0]['kf'] == k0)[0][0]); j = int(np.where(F[r1]['kf'] == k1)[0][0])
        dist = float(np.linalg.norm(F[r0]['xy'][i] - F[r1]['xy'][j]))
        sl = sc_fast.sc_similarity(F[r0]['sc'][i], F[r1]['sc'][j]); sc_ = float(F[r0]['cp'][i] @ F[r1]['cp'][j])
        print('  r%d kf%d <-> r%d kf%d: GPS distance %.1f m, lidar sim %.3f, camera sim %.3f' % (r0, k0, r1, k1, dist, sl, sc_))
