"""Merge-state test: when is it safe to declare that robots share a frame?   (GRACO, closures replayed in arrival order)

Closures arrive in order of trajectory progress: 39 real ones plus k wrong ones (right measurement attached to a keyframe 30-300 away).
Policies at every arrival:
  naive     every arrived closure goes to the robust transform solve (what Swarm-SLAM effectively does); merged as soon as all robots are linked
  gatedK    per robot pair keep the largest mutually consistent set (PCM, eps 20); a pair is Strong when that set has >= K closures;
            only the kept closures of Strong pairs are used; merged when the Strong pairs link all robots   (K = 2, 3, 4)
Per trial and policy: progress when first merged, real closures available by then, joint ATE (vs GPS) at that moment,
and the fraction of later arrivals whose merged map has ATE above 30 m / 50 m ("bad merged state served").
Env:    MS_EPS (PCM threshold, default 20), MS_SYM=1 (symmetric residual), MS_OUT (output json)
Usage:  python3 merge_state.py 30 0,5,10,20        (trials per setting, list of wrong-closure counts)   -> results/merge_state_results.json
        python3 merge_state.py --summary           (prints the table from the json)
"""
import sys, os, json, random, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
KS = [2, 3, 4]; THR = (30.0, 50.0)
EPS = float(os.environ.get('MS_EPS', 20)); SYM = os.environ.get('MS_SYM', '0') == '1'   # filter threshold and symmetric residual (default: as in the original runs)
OUTJ = os.environ.get('MS_OUT') or os.path.join(os.path.dirname(os.path.abspath(__file__)), 'results', 'merge_state_results.json')

def summary():
    R = json.load(open(OUTJ))
    print('%-4s %-8s %7s %9s %8s %11s %11s %11s %8s' % ('k', 'policy', 'merged', 'progress', 'n_real', 'bad@first30', 'bad@first50', 'bad_frac30', 'finalATE'))
    for k in R:
        for p in ['naive', 'gated2', 'gated3', 'gated4']:
            t = [x[p] for x in R[k]]; m = [x for x in t if x['merged']]
            if not m: print('%-4s %-8s never merged' % (k, p)); continue
            f = lambda key: np.mean([x[key] for x in m])
            print('%-4s %-8s %4d/%-2d %9.2f %8.1f %11.2f %11.2f %11.3f %8.1f' % (k, p, len(m), len(t), np.median([x['first_prog'] for x in m]),
                  np.median([x['n_real_by_then'] for x in m]), f('bad_first30'), f('bad_first50'), f('frac_bad30'), np.median([x['final'] for x in m])))

if __name__ == '__main__':
    if sys.argv[1] == '--summary': summary(); sys.exit()
    from harness import *
    from stage1 import start_stage1
    from filters import pcm_filter
    from paths import G
    ds = Dataset('graco', G)
    def prog(c): return max(ds.idx[c[0]] / len(ds.per[ds.own[c[0]]]), ds.idx[c[1]] / len(ds.per[ds.own[c[1]]]))
    def fake(rng):
        a, b, m = rng.choice(ds.inter); r = ds.own[b]; i = ds.idx[b]; n = len(ds.per[r])
        for _ in range(50):
            j = i + rng.choice([-1, 1]) * rng.randint(30, 300)
            if 0 <= j < n: return (a, ds.per[r][j], m)
        return (a, ds.per[r][(i + 100) % n], m)
    def linked(cl):
        seen = {0}; ch = True
        while ch:
            ch = False
            for a, b, m in cl:
                ra, rb = ds.own[a], ds.own[b]
                if (ra in seen) != (rb in seen): seen |= {ra, rb}; ch = True
        return len(seen) == len(ds.per)
    def pair(c): return tuple(sorted((ds.own[c[0]], ds.own[c[1]])))
    def trial(k, seed):
        rng = random.Random(1000 + seed)
        cl = list(ds.inter); fk = [fake(rng) for _ in range(k)]; cl += fk
        cl.sort(key=prog); isfake = [any(c is x for x in fk) for c in cl]
        pol = {'naive': dict(first=None, ate=[])}
        for K in KS: pol['gated%d' % K] = dict(first=None, ate=[])
        for i in range(len(cl)):
            arr = cl[:i + 1]
            if linked(arr):
                pol['naive']['ate'].append(ds.joint_ate(start_stage1(ds, arr, robust=True))[0])
                if pol['naive']['first'] is None: pol['naive']['first'] = i
            keep = pcm_filter(ds, arr, EPS, sym=SYM); cnt = {}
            for c, kp in zip(arr, keep):
                if kp: cnt[pair(c)] = cnt.get(pair(c), 0) + 1
            for K in KS:
                strong = [c for c, kp in zip(arr, keep) if kp and cnt.get(pair(c), 0) >= K]
                P = pol['gated%d' % K]
                if strong and linked(strong):
                    P['ate'].append(ds.joint_ate(start_stage1(ds, strong, robust=True))[0])
                    if P['first'] is None: P['first'] = i
        out = {}
        for name, P in pol.items():
            if P['first'] is None: out[name] = dict(merged=False); continue
            ate = np.array(P['ate'])
            out[name] = dict(merged=True, first_prog=prog(cl[P['first']]), n_real_by_then=int(sum(1 for j in range(P['first'] + 1) if not isfake[j])),
                             ate_first=float(ate[0]), bad_first30=bool(ate[0] > THR[0]), bad_first50=bool(ate[0] > THR[1]),
                             frac_bad30=float(np.mean(ate > THR[0])), frac_bad50=float(np.mean(ate > THR[1])), final=float(ate[-1]))
        return out
    NT = int(sys.argv[1]); ks = [int(x) for x in sys.argv[2].split(',')]
    os.makedirs(os.path.dirname(OUTJ), exist_ok=True)
    res = {}; t0 = time.time()
    for k in ks:
        res[k] = []
        for s in range(NT):
            res[k].append(trial(k, s)); print('k', k, 'trial', s + 1, '/', NT, round(time.time() - t0), 's', flush=True)
        json.dump(res, open(OUTJ, 'w'))
    summary()
