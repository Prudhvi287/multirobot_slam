#!/usr/bin/env python3
"""GAP-8: what 2-bit descriptors do at a FIXED similarity threshold, and how the number of ring-key candidates changes the result.

Uses the same model as bandwidth_study.py: for each (query robot, bank robot, keyframe) the receiver takes the ring-key top-k
neighbours in its own full-precision bank and keeps the best ScanContext similarity; the query descriptor is the quantised one
that was sent. A row is a 'candidate' if its best similarity is at least the threshold (stock Swarm-SLAM: 0.80).
Truth: GPS distance below --radius metres.

Part 1  float32 against 2-bit at the stock threshold 0.80: candidates, true candidates, precision, recall (true candidates divided by the
        number of query keyframes with a true match in the bank).
Part 2  the 2-bit threshold that gives the same number of candidates as float32 at 0.80, with precision, recall and the share of
        float32's candidates that are also 2-bit candidates. The threshold is fitted on the same data, so it is not a held-out result.
Part 3  ring-key top-k = 1, 2, 5, 10, 20, 50 with float32 descriptors at the stock threshold (candidates, true candidates, recall).

Usage:  python3 fixed_threshold.py --feat feats --out fixed_threshold      (same feats/ as bandwidth_study.py)
        python3 fixed_threshold.py --feat feats --out fixed_threshold_rkq --rk-from-quantised
        The second form derives the query ring key from the 2-bit descriptor, which is all a receiver would have.
Output: fixed_threshold/fixed_threshold.json and a printed table.
"""
import argparse, json, os, sys, time
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import bandwidth_study as B

ap = argparse.ArgumentParser()
ap.add_argument('--feat', required=True); ap.add_argument('--out', default='fixed_threshold')
ap.add_argument('--radius', type=float, default=10.0); ap.add_argument('--thr', type=float, default=0.80)
ap.add_argument('--topk', default='1,2,5,10,20,50'); ap.add_argument('--bits', type=int, default=2)
ap.add_argument('--rk-from-quantised', action='store_true', help='derive the query ring key from the quantised descriptor (the receiver only has that); default: from the full-precision one, as in bandwidth_study.py')
ap.add_argument('--stock-k', type=int, default=10); ap.add_argument('--max-queries', type=int, default=0)
a = ap.parse_args()
os.makedirs(a.out, exist_ok=True)
KS = [int(x) for x in a.topk.split(',')]; KMAX = max(KS + [a.stock_k])

sc, enu = B.load(a.feat); robots = sorted(sc)
if a.max_queries:
    for r in robots: sc[r], enu[r] = sc[r][:a.max_queries], enu[r][:a.max_queries]
allv = np.concatenate([s.ravel() for s in sc.values()]); vmax = float(np.quantile(allv[allv > 0], 0.999))
rk = {r: sc[r].mean(axis=2) for r in robots}
pairs = [(q, b) for q in robots for b in robots if q != b]
dist = {}
for q, b in pairs:
    d = np.full((len(sc[q]), len(sc[b])), np.inf)
    okq = np.isfinite(enu[q][:, 0]); okb = np.isfinite(enu[b][:, 0])
    d[np.ix_(okq, okb)] = np.linalg.norm(enu[q][okq][:, None, :2] - enu[b][okb][None, :, :2], axis=2)
    dist[(q, b)] = d
n_pos = int(sum((d.min(axis=1) < a.radius).sum() for d in dist.values()))
print('robots', robots, 'rows', sum(len(sc[q]) for q, b in pairs), 'queries with a true match', n_pos, flush=True)
if n_pos == 0: sys.exit('no query has a true match; check the GPS columns')
bank_unit = {r: [B.unit_cols(s) for s in sc[r]] for r in robots}
top = {}
for q, b in pairs:
    _, ii = cKDTree(rk[b]).query(rk[q], k=min(KMAX, len(sc[b]))); top[(q, b)] = ii.reshape(len(sc[q]), -1)

def sims_for(bits):
    """per row: similarity to each of the KMAX ring-key neighbours, and whether that neighbour is a true place"""
    S, T = [], []
    t0 = time.time()
    for q, b in pairs:
        tp = top[(q, b)]
        if a.rk_from_quantised and bits < 32:
            _, ii = cKDTree(rk[b]).query(B.quantise(sc[q], bits, vmax).mean(axis=2), k=min(KMAX, len(sc[b]))); tp = ii.reshape(len(sc[q]), -1)
        for i in range(len(sc[q])):
            qq = B.Query(B.quantise(sc[q][i], bits, vmax)); cand = tp[i]
            S.append([qq.sim(*bank_unit[b][j]) for j in cand]); T.append([dist[(q, b)][i, j] < a.radius for j in cand])
    print('  %2d-bit similarities done (%.0f s)' % (bits, time.time() - t0), flush=True)
    w = max(len(s) for s in S)
    pad = lambda L, v: np.array([x + [v] * (w - len(x)) for x in L])
    return pad(S, -1.0), pad(T, False)

def best(Sm, Tm, k):
    j = Sm[:, :k].argmax(axis=1); r = np.arange(len(Sm))
    return Sm[r, j], Tm[r, j]
def stats(score, true, thr):
    c = score >= thr; n = int(c.sum()); tp = int((c & true).sum())
    return dict(threshold=float(thr), candidates=n, true_candidates=tp, precision=(tp / n if n else float('nan')), recall=tp / n_pos)

S32, T32 = sims_for(32); S2, T2 = sims_for(a.bits)
out = dict(rk_from_quantised=a.rk_from_quantised, radius_m=a.radius, queries_with_true_match=n_pos, stock_threshold=a.thr, stock_topk=a.stock_k)
s32, t32 = best(S32, T32, a.stock_k); s2, t2 = best(S2, T2, a.stock_k)
out['part1'] = {'float32': stats(s32, t32, a.thr), '%dbit' % a.bits: stats(s2, t2, a.thr)}
n_ref = out['part1']['float32']['candidates']
thr_m = float(np.sort(s2)[::-1][n_ref - 1]) if 0 < n_ref <= len(s2) else float('nan')
m = stats(s2, t2, thr_m); A = s32 >= a.thr; Bm = s2 >= thr_m
m['same_as_float32_candidates'] = float((A & Bm).sum() / max(A.sum(), 1)); out['part2'] = m
out['part3'] = {str(k): stats(*best(S32, T32, k), a.thr) for k in KS}

print('\nPart 1: threshold %.2f, ring-key top-%d' % (a.thr, a.stock_k))
for n, v in out['part1'].items(): print('  %-8s candidates %4d  true %4d  precision %.3f  recall %.3f' % (n, v['candidates'], v['true_candidates'], v['precision'], v['recall']))
print('\nPart 2: %d-bit threshold that matches the float32 candidate count (fitted on the same data)' % a.bits)
print('  threshold %.3f  candidates %d  true %d  precision %.3f  recall %.3f  share of float32 candidates also selected %.0f%%' % (
      m['threshold'], m['candidates'], m['true_candidates'], m['precision'], m['recall'], 100 * m['same_as_float32_candidates']))
print('\nPart 3: float32, threshold %.2f' % a.thr)
for k, v in out['part3'].items(): print('  top-%-3s candidates %4d  true %4d  precision %.3f  recall %.3f' % (k, v['candidates'], v['true_candidates'], v['precision'], v['recall']))
json.dump(out, open(os.path.join(a.out, 'fixed_threshold.json'), 'w'), indent=1)
print('\nwrote %s/fixed_threshold.json' % a.out)
