"""GAP-5: order dependence of the PCM closure filter, on the bundled GRACO snapshot (no ROS needed).

Part A  pairwise verdicts: for every pair of inter-robot closures between the same robot pair, the residual r(i,j) is computed in
        both orders. The pair 'changes verdict' if one order is below the threshold and the other is not.
Part B  orderings: the closures are shuffled N times; for each order, the filter (original / symmetric / none) selects closures,
        the robots are placed by walking the kept closures (chain start) and solved with GNC (no known inliers), as in Swarm-SLAM.
        Joint ATE against GPS is reported per ordering.
Usage:  python3 order_test.py [orderings=12] [eps=20] [snapshot_dir]      -> results/order_test_out.json
"""
import sys, os, json, random, statistics as S
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, gtsam
from harness import Dataset, solve_gnc
from filters import pcm_filter, _resid
from paths import G
N = int(sys.argv[1]) if len(sys.argv) > 1 else 12
EPS = float(sys.argv[2]) if len(sys.argv) > 2 else 20.0
snap = sys.argv[3] if len(sys.argv) > 3 else G
ds = Dataset('graco', snap)
print(f'snapshot {snap}: {len(ds.inter)} inter-robot closures, eps {EPS}', flush=True)

def orient(c):
    a, b, z = c
    return (a, b, z) if ds.own[a] < ds.own[b] else (b, a, z.inverse())

# ---- Part A
groups = {}
for i, c in enumerate(ds.inter):
    a, b, z = orient(c); groups.setdefault((ds.own[a], ds.own[b]), []).append((i, a, b, z))
n_pairs = n_flip = 0
for g in groups.values():
    for i in range(len(g)):
        for j in range(i + 1, len(g)):
            r1, r2 = _resid(ds, g[i], g[j]), _resid(ds, g[j], g[i])
            n_pairs += 1; n_flip += (r1 < EPS) != (r2 < EPS)
print(f'Part A: {n_flip} of {n_pairs} closure pairs change verdict when the order is swapped', flush=True)

# ---- Part B
def start_chain(cl):
    T = {0: gtsam.Pose3()}; todo = [0]
    while todo:
        r = todo.pop(0)
        for a, b, m in cl:
            for u, w, Z in ((a, b, m), (b, a, m.inverse())):
                if ds.own[u] == r and ds.own[w] not in T:
                    s = ds.own[w]; T[s] = T[r].compose(ds.init[u]).compose(Z).compose(ds.init[w].inverse()); todo.append(s)
    return {v: T.get(ds.own[v], gtsam.Pose3()).compose(ds.init[v]) for v in ds.init}
def ate(cl):
    g, w, E = solve_gnc(ds, start_chain(cl), edges=ds.odom + ds.intra + cl, inter_only=False)
    return ds.joint_ate(g)[0]
rows = []; rng = random.Random(7)
for t in range(N):
    cl = list(ds.inter); rng.shuffle(cl); row = dict(order=t)
    row['none'] = ate(cl); row['none_kept'] = len(cl)
    for name, sym in (('orig', False), ('sym', True)):
        keep = pcm_filter(ds, cl, EPS, sym=sym)
        row[name] = ate([c for c, k in zip(cl, keep) if k]); row[name + '_kept'] = int(keep.sum())
    rows.append(row)
    print('order %2d  no filter %.1f m (%d)  original %.1f m (kept %d)  symmetric %.1f m (kept %d)' % (
          t, row['none'], row['none_kept'], row['orig'], row['orig_kept'], row['sym'], row['sym_kept']), flush=True)
print('\nSummary over %d orderings (joint ATE, m)' % N)
for name, label in (('none', 'no filter'), ('orig', 'original filter'), ('sym', 'symmetric filter')):
    v = [r[name] for r in rows]; k = [r[name + '_kept'] for r in rows]
    print('%-17s median %.1f  min %.1f  max %.1f  distinct values %d  closures kept (median) %d' % (label, S.median(v), min(v), max(v), len(set(round(x, 1) for x in v)), S.median(k)))
print('orderings where the original filter is worse than no filter by more than 5 m: %d of %d' % (sum(r['orig'] > r['none'] + 5 for r in rows), N))
os.makedirs('results', exist_ok=True)
json.dump(dict(eps=EPS, pairs=n_pairs, flipped=n_flip, rows=rows), open('results/order_test_out.json', 'w'))
