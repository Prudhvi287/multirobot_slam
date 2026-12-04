"""Hard tests for the closure filter. Usage: python3 hard_tests.py <snapshot_dir> <trials> <k list> [scenarios]
random = far random keyframe; agree = k fakes sharing ONE wrong offset; near = 5-30 keyframes off; nearfix = near, fixed shift per robot pair.
stock = Swarm-SLAM back end (raw start, GNC no known inliers); old/sym = PCM (asymmetric / symmetric, eps 20) -> chain start -> same GNC."""
import sys, os, json, random, statistics as S
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, gtsam, networkx as nx
from harness import Dataset, solve_gnc
snap, TR, KS = sys.argv[1], int(sys.argv[2]), [int(x) for x in sys.argv[3].split(',')]
SCS = (sys.argv[4] if len(sys.argv) > 4 else 'random,agree,near,nearfix').split(','); EPS = float(os.environ.get('HT_EPS', 20))
ds = Dataset('x', snap)
def orient(c):
    a, b, z = c; return (a, b, z) if ds.own[a] < ds.own[b] else (b, a, z.inverse())
def resid(c1, c2):
    _, a1, b1, z1 = c1; _, a2, b2, z2 = c2
    return float(np.linalg.norm(gtsam.Pose3.Logmap(ds.init[a2].between(ds.init[a1]).compose(z1).compose(ds.init[b1].between(ds.init[b2])).compose(z2.inverse()))))
def pcm(cl, sym):
    keep = np.zeros(len(cl), bool); groups = {}
    for i, c in enumerate(cl):
        a, b, z = orient(c); groups.setdefault((ds.own[a], ds.own[b]), []).append((i, a, b, z))
    for g in groups.values():
        G = nx.Graph(); G.add_nodes_from(range(len(g)))
        for i in range(len(g)):
            for j in range(i + 1, len(g)):
                r = resid(g[i], g[j])
                if sym: r = min(r, resid(g[j], g[i]))
                if r < EPS: G.add_edge(i, j)
        for i in max(nx.find_cliques(G), key=len): keep[g[i][0]] = True
    return keep
def start_chain(cl):
    T = {0: gtsam.Pose3()}; todo = [0]
    while todo:
        r = todo.pop(0)
        for a, b, m in cl:
            for u, w, Z in ((a, b, m), (b, a, m.inverse())):
                if ds.own[u] == r and ds.own[w] not in T:
                    s = ds.own[w]; T[s] = T[r].compose(ds.init[u]).compose(Z).compose(ds.init[w].inverse()); todo.append(s)
    return {v: T.get(ds.own[v], gtsam.Pose3()).compose(ds.init[v]) for v in ds.init}
W = gtsam.Pose3(gtsam.Rot3.Rz(np.deg2rad(20)), np.array([15., 5., 0.]))
def shift_b(rng, a, b, m, lo, hi, fixed=None):
    r = ds.own[b]; i = ds.idx[b]; n = len(ds.per[r])
    for _ in range(50):
        s = fixed if fixed is not None else rng.choice([-1, 1]) * rng.randint(lo, hi)
        if 0 <= i + s < n: return (a, ds.per[r][i + s], m)
    return (a, ds.per[r][(i + hi) % n], m)
def make(sc, k, rng):
    fk = []; fixed = {}
    for _ in range(k):
        a, b, m = rng.choice(ds.inter)
        if sc == 'random': fk.append(shift_b(rng, a, b, m, 30, 300))
        elif sc == 'agree': fk.append((a, b, m.compose(W)))
        elif sc == 'near': fk.append(shift_b(rng, a, b, m, 5, 30))
        else:
            key = (ds.own[a], ds.own[b]); fixed.setdefault(key, rng.choice([-1, 1]) * rng.randint(8, 25)); fk.append(shift_b(rng, a, b, m, 5, 30, fixed[key]))
    return fk
def ate_of(cl, keep=None, raw=False):
    kept = cl if keep is None else [c for c, k in zip(cl, keep) if k]
    st = dict(ds.init) if raw else start_chain(kept)
    g, w, E2 = solve_gnc(ds, st, edges=ds.odom + ds.intra + kept, inter_only=False)
    return ds.joint_ate(g)[0], w, E2
print(f'snapshot {snap}: {len(ds.inter)} real closures, {len(ds.per)} robots', flush=True)
rows = []; rng = random.Random(5)
for sc in SCS:
    for k in KS:
        for t in range(TR):
            real = list(ds.inter); cl = real + make(sc, k, rng); order = list(range(len(cl))); rng.shuffle(order)
            cl = [cl[i] for i in order]; fake = np.array([order[i] >= len(real) for i in range(len(cl))])
            row = dict(sc=sc, k=k, t=t)
            a, w, E2 = ate_of(cl, raw=True); ii = [i for i, e in enumerate(E2) if ds.own[e[0]] != ds.own[e[1]]]
            row['stock'] = a; row['stock_fk'] = int(sum(w[i] > .5 and fake[j] for j, i in enumerate(ii)))
            for mn, sym in (('old', False), ('sym', True)):
                keep = pcm(cl, sym); row[mn] = ate_of(cl, keep)[0]; row[mn + '_fk'] = int((keep & fake).sum()); row[mn + '_rd'] = int((~keep & ~fake).sum())
            rows.append(row); print(' '.join(f'{x}={y:.1f}' if isinstance(y, float) else f'{x}={y}' for x, y in row.items()), flush=True)
json.dump(rows, open('hard_tests_out.json', 'w'))
print('\nMEDIAN ATE (m) per scenario/k   [fakes kept / real dropped, medians]')
print('scenario   k   stock   old    sym   | stock_fk old_fk sym_fk | old_rd sym_rd')
for sc in SCS:
    for k in KS:
        R = [r for r in rows if r['sc'] == sc and r['k'] == k]
        m = lambda key: S.median(r[key] for r in R)
        print(f'{sc:9s} {k:3d} {m("stock"):6.1f} {m("old"):6.1f} {m("sym"):6.1f}  | {m("stock_fk"):6.0f} {m("old_fk"):6.0f} {m("sym_fk"):6.0f} | {m("old_rd"):5.0f} {m("sym_rd"):5.0f}')
