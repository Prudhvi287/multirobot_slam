"""GAP-3: two early offline tests on the bundled GRACO snapshot (no ROS needed).

Test 1  one false closure.  The real 39 inter-robot closures plus ONE wrong closure (a real measurement attached to a keyframe of the
        same robot that is at least MIN_M metres away by GPS). Start: chain start from the real closures. Solvers: Levenberg-Marquardt
        and GNC-TLS. In GNC, odometry and intra-robot loop closures are known inliers; the inter-robot closures (real and wrong) can
        be down-weighted. Reported per trial: joint ATE, weight of the wrong closure, number of real closures down-weighted (w < 0.5).
Test 2  closure count.  For each count c, c of the 39 real closures are drawn at random (12 draws); the robots are placed with the
        chain start from the drawn closures and solved with the chosen solver. Draws that do not connect all three robots are counted
        separately. Reported: joint ATE range per count.
Usage:  python3 false_closure_tests.py one [trials=60]      (PROTECT_TRUE=0 lets GNC down-weight every inter-robot closure)
        python3 false_closure_tests.py count [draws=12] [lm|gnc]
Output: results/false_closure_one.json, results/false_closure_count_<solver>.json
"""
import sys, os, json, random, statistics as S
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np, gtsam
from harness import Dataset, solve_lm, solve_gnc
from paths import G
ds = Dataset('graco', G); MIN_M = 50.0
def start_chain(cl):
    T = {0: gtsam.Pose3()}; todo = [0]
    while todo:
        r = todo.pop(0)
        for a, b, m in cl:
            for u, w, Z in ((a, b, m), (b, a, m.inverse())):
                if ds.own[u] == r and ds.own[w] not in T:
                    s = ds.own[w]; T[s] = T[r].compose(ds.init[u]).compose(Z).compose(ds.init[w].inverse()); todo.append(s)
    return T, {v: T.get(ds.own[v], gtsam.Pose3()).compose(ds.init[v]) for v in ds.init}
def gnc_known(start, E, known):
    g = ds.graph(E); g.add(gtsam.PriorFactorPose3(ds.first, start[ds.first], gtsam.noiseModel.Diagonal.Sigmas(np.array([1e-6] * 6))))
    v = gtsam.Values()
    for k in start: v.insert(k, start[k])
    lm = gtsam.LevenbergMarquardtParams(); lm.setMaxIterations(50)
    gp = gtsam.GncLMParams(lm); gp.setMaxIterations(100); gp.setKnownInliers(known)
    opt = gtsam.GncLMOptimizer(g, v, gp); r = opt.optimize()
    return {k: r.atPose3(k) for k in start}, opt.getWeights()
TRUE = {(a, b): t for a, b, d, t in ds.inter_labels()}   # real closure -> within TRUE_M (3 m, 3D) of GPS, or None without a fix
PROTECT = os.environ.get('PROTECT_TRUE', '1') == '1'   # 1: odometry, intra-robot loops AND real closures within 3 m of GPS are known inliers
os.makedirs('results', exist_ok=True)
mode = sys.argv[1]
if mode == 'one':
    N = int(sys.argv[2]) if len(sys.argv) > 2 else 60; rng = random.Random(3); rows = []
    for t in range(N):
        a, b, m = rng.choice(ds.inter); r = ds.own[b]
        far = [v for v in ds.per[r] if b in ds.gps and v in ds.gps and np.linalg.norm(ds.gps[v] - ds.gps[b]) >= MIN_M]
        b2 = rng.choice(far); wrong = (a, b2, m); dist = float(np.linalg.norm(ds.gps[b2] - ds.gps[b]))
        cl = list(ds.inter) + [wrong]; E = ds.odom + ds.intra + cl
        _, st = start_chain(ds.inter)
        lm, _ = solve_lm(ds, st, edges=E)
        known = [i for i, e in enumerate(E) if ds.own[e[0]] == ds.own[e[1]] or (PROTECT and i < len(E) - 1 and TRUE.get((e[0], e[1])) is True)]
        gn, w = gnc_known(st, E, known)
        ii = [i for i, e in enumerate(E) if ds.own[e[0]] != ds.own[e[1]] and i not in set(known)]; wi = [w[i] for i in ii]
        row = dict(trial=t, wrong_m=dist, lm=ds.joint_ate(lm)[0], gnc=ds.joint_ate(gn)[0], w_wrong=float(wi[-1]), real_downweighted=int(sum(x < .5 for x in wi[:-1])), free_real=len(wi) - 1)
        rows.append(row); print(' '.join(f'{k}={v:.1f}' if isinstance(v, float) else f'{k}={v}' for k, v in row.items()), flush=True)
    d = [r['wrong_m'] for r in rows]
    print('\nwrong closure distance %.0f to %.0f m' % (min(d), max(d)))
    print('LM  joint ATE: mean %.1f  median %.1f' % (np.mean([r['lm'] for r in rows]), S.median(r['lm'] for r in rows)))
    print('GNC joint ATE: mean %.1f  median %.1f' % (np.mean([r['gnc'] for r in rows]), S.median(r['gnc'] for r in rows)))
    print('GNC gave the wrong closure weight < 0.5 in %d of %d trials; real closures down-weighted per trial: median %d (min %d, max %d)' % (
        sum(r['w_wrong'] < .5 for r in rows), N, S.median(r['real_downweighted'] for r in rows), min(r['real_downweighted'] for r in rows), max(r['real_downweighted'] for r in rows)))
    json.dump(rows, open('results/false_closure_one.json', 'w'))
else:
    D = int(sys.argv[2]) if len(sys.argv) > 2 else 12; solver = sys.argv[3] if len(sys.argv) > 3 else 'gnc'; rng = random.Random(11); out = {}
    for c in (2, 3, 4, 6, 8, 12, 16, 20, 25, 30, 35, 39):
        vals, disc = [], 0
        for d in range(D):
            cl = rng.sample(ds.inter, c) if c < len(ds.inter) else list(ds.inter)
            T, st = start_chain(cl)
            if len(T) < len(ds.per): disc += 1; continue
            E = ds.odom + ds.intra + cl
            g = solve_lm(ds, st, edges=E)[0] if solver == 'lm' else solve_gnc(ds, st, edges=E, inter_only=True)[0]
            vals.append(ds.joint_ate(g)[0])
        out[c] = dict(ate=vals, disconnected=disc)
        print('closures %2d  connected draws %2d/%d  joint ATE %s' % (c, len(vals), D, ('%.1f to %.1f (median %.1f)' % (min(vals), max(vals), S.median(vals))) if vals else 'n/a'), flush=True)
    allv = [x for v in out.values() for x in v['ate']]
    print('\nall connected draws: %.1f to %.1f m  (%s)' % (min(allv), max(allv), solver))
    json.dump(out, open('results/false_closure_count_%s.json' % solver, 'w'))
