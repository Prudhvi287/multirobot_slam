#!/usr/bin/env python3
"""Lidar-descriptor bandwidth study: place-recognition quality versus bytes sent per keyframe.

Reads the per-robot feature files made by fusion_extract.py (robot<r>.npz: sc, gps). No ROS needed.

What is compared
  single-stage  every keyframe sends its full ScanContext, stored at 32/16/8/4/2 bits per cell
                (4800 / 2400 / 1200 / 600 / 300 bytes).
  two-stage     every keyframe first sends only its ring key (20 values: 80 B as float32, 20 B as uint8).
                A receiver whose best ring-key distance is below a gate asks for the full descriptor,
                which is then sent once (quantised). Sweeping the gate trades bytes for recall.
  ring key only the ring key alone is used for matching (nothing else is ever sent).

Model of the exchange: the receiver compares the quantised descriptor it received (query) with its own
full-precision descriptors (bank), exactly as in Swarm-SLAM's search (ring-key top-10, then best
ScanContext similarity). Truth: GPS distance below --radius metres (default 10).

Metrics (per query keyframe and bank robot, one candidate each, as in fusion_analyze.py)
  R@P>=0.90   recall of queries that have a true match, at the best threshold that keeps precision >= 0.90
  top1        fraction of those queries whose candidate is a true place, no threshold
  bytes/kf    average bytes sent per keyframe (ring key + full descriptor x fraction requested)

Usage:  python3 bandwidth_study.py --feat feats --out bw_results
"""
import argparse
import csv
import glob
import json
import os
import sys
import time

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sc_fast
from gps_utils import to_enu

NR, NS = sc_fast.SHAPE
CELLS = NR * NS
IDX = (np.arange(NS)[None, :] - np.arange(1, NS + 1)[:, None]) % NS  # IDX[s, k] = (k - s) % NS : np.roll by s+1


def load(feat_dir):
    sc, gps = {}, {}
    for p in sorted(glob.glob(os.path.join(feat_dir, 'robot*.npz'))):
        r = int(os.path.basename(p)[5:-4])
        z = np.load(p)
        sc[r] = z['sc'].astype(np.float64)
        gps[r] = z['gps'].astype(np.float64) if 'gps' in z.files else None
    if any(g is None for g in gps.values()):
        sys.exit('the npz files carry no gps; re-run fusion_extract.py with --gps')
    ref = None
    for r in sorted(gps):
        ok = np.isfinite(gps[r][:, 0]) & ~((gps[r][:, 0] == 0) & (gps[r][:, 1] == 0))
        if ok.any():
            ref = gps[r][ok][0]
            break
    enu = {}
    for r in sorted(gps):
        g = gps[r]
        ok = np.isfinite(g[:, 0]) & ~((g[:, 0] == 0) & (g[:, 1] == 0))
        e = np.full((len(g), 3), np.nan)
        e[ok] = to_enu(g[ok], ref)
        enu[r] = e
    return sc, enu


# ---------- quantisation ----------
def quantise(x, bits, vmax):
    """Uniform quantiser on [0, vmax]; 0 stays 0 (empty cells stay empty). bits 32 = unchanged, 16 = float16."""
    if bits >= 32:
        return x.copy()
    if bits == 16:
        return x.astype(np.float16).astype(np.float64)
    L = (1 << bits) - 1
    q = np.rint(np.clip(x / vmax, 0, 1) * L)
    return q / L * vmax


# ---------- ScanContext similarity (equal to sc_fast.sc_similarity, all shifts at once) ----------
def unit_cols(sc):
    n = np.linalg.norm(sc, axis=0)
    ok = n > 0
    u = np.zeros_like(sc)
    u[:, ok] = sc[:, ok] / n[ok]
    return u, ok


class Query:
    def __init__(self, sc):
        u, ok = unit_cols(sc)
        self.U = u[:, IDX]          # (rows, shift, col)
        self.ok = ok[IDX]           # (shift, col)

    def sim(self, u2, ok2):
        dots = np.einsum('isk,ik->sk', self.U, u2)
        both = self.ok & ok2[None, :]
        cnt = both.sum(1)
        s = np.where(cnt > 0, (dots * both).sum(1) / np.maximum(cnt, 1), 0.0)
        return float(s.max())


def pr_stats(score, true, n_pos):
    o = np.argsort(-score, kind='stable')
    t = true[o].astype(float)
    tp = np.cumsum(t)
    prec = tp / np.arange(1, len(t) + 1)
    rec = tp / max(n_pos, 1)
    out = {}
    for p in (0.9, 0.99):
        m = prec >= p
        out['R@P>=%.2f' % p] = float(rec[m].max()) if m.any() else 0.0
    return out


class Boot:
    """Block bootstrap over query-keyframe blocks. All configurations are evaluated on the SAME resamples,
    so the difference to the reference configuration has its own interval."""
    def __init__(self, blk, has_true, B, seed):
        self.has_true = has_true
        ub = np.unique(blk)
        rows = [np.flatnonzero(blk == u) for u in ub]
        rng = np.random.default_rng(seed)
        self.draws = [np.concatenate([rows[i] for i in rng.integers(len(rows), size=len(rows))]) for _ in range(B)]
    def values(self, score, true, ev, key='R@P>=0.90'):
        out = np.zeros(len(self.draws))
        for k, idx in enumerate(self.draws):
            m = ev[idx]; i2 = idx[m]
            n_pos = int(self.has_true[idx].sum())
            out[k] = pr_stats(score[i2], true[i2], n_pos)[key] if len(i2) else 0.0
        return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--feat', required=True)
    ap.add_argument('--out', default='bw_results')
    ap.add_argument('--radius', type=float, default=10.0)
    ap.add_argument('--topk', type=int, default=10, help='ring-key candidates per query (Swarm-SLAM uses 10)')
    ap.add_argument('--bits', default='32,16,8,4,2')
    ap.add_argument('--max-queries', type=int, default=0, help='debug: use only the first N keyframes per robot')
    ap.add_argument('--boot', type=int, default=200, help='block-bootstrap resamples for confidence intervals (0 = off)')
    ap.add_argument('--block', type=int, default=50, help='keyframes per bootstrap block')
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    bits_list = [int(b) for b in a.bits.split(',')]

    sc, enu = load(a.feat)
    robots = sorted(sc)
    if a.max_queries:
        for r in robots:
            sc[r], enu[r] = sc[r][:a.max_queries], enu[r][:a.max_queries]
    print('robots', robots, 'keyframes', {r: len(sc[r]) for r in robots})
    allv = np.concatenate([s.ravel() for s in sc.values()])
    nz = allv[allv > 0]
    vmax = float(np.quantile(nz, 0.999))
    print('quantiser range 0..%.2f (99.9th percentile of non-empty cells)' % vmax)

    # self-test against the cslam-equivalent implementation
    rng = np.random.default_rng(0)
    r0 = robots[0]
    worst = 0.0
    for _ in range(3):
        i, j = rng.integers(len(sc[r0]), size=2)
        u2, ok2 = unit_cols(sc[r0][j])
        worst = max(worst, abs(Query(sc[r0][i]).sim(u2, ok2) - sc_fast.sc_similarity(sc[r0][i], sc[r0][j])))
    print('similarity self-test, max difference to sc_fast: %.2e' % worst)
    if worst > 1e-9:
        sys.exit('self-test failed')

    # ring keys: stage-1 representations
    rk_full = {r: sc[r].mean(axis=2) for r in robots}                 # (N, 20)
    rk_vmax = float(np.quantile(np.concatenate([v.ravel() for v in rk_full.values()]), 0.999))
    rk_rep = {'rk32': (80, lambda v: v), 'rk8': (20, lambda v: quantise(v, 8, rk_vmax))}

    # truth: for every (query robot, bank robot, keyframe): distance of every bank keyframe
    pairs = [(q, b) for q in robots for b in robots if q != b]
    dist = {}
    for q, b in pairs:
        d = np.full((len(sc[q]), len(sc[b])), np.inf)
        okq = np.isfinite(enu[q][:, 0]); okb = np.isfinite(enu[b][:, 0])
        dd = np.linalg.norm(enu[q][okq][:, None, :2] - enu[b][okb][None, :, :2], axis=2)
        sub = d[np.ix_(okq, okb)]
        d[np.ix_(okq, okb)] = dd
        dist[(q, b)] = d
    has_true = {k: (v.min(axis=1) < a.radius) for k, v in dist.items()}
    n_pos = int(sum(h.sum() for h in has_true.values()))
    n_rows = int(sum(len(sc[q]) for q, b in pairs))
    n_kf = int(sum(len(sc[r]) for r in robots))
    print('query rows %d, with a true match in the bank %d (radius %.0f m)' % (n_rows, n_pos, a.radius))
    if n_pos == 0:
        sys.exit('no query has a true match; check the GPS columns')

    # row bookkeeping for the bootstrap (rows are ordered pair by pair, keyframe by keyframe)
    hasT_full = np.concatenate([has_true[p] for p in pairs])
    blk = np.concatenate([p[0] * 100000 + np.arange(len(sc[p[0]])) // a.block for p in pairs])
    bank_unit = {r: [unit_cols(s) for s in sc[r]] for r in robots}    # bank = receiver's own full-precision descriptors

    results = []; full = []          # full[i] = (score, true, evaluated) over all rows, for results[i]
    t0 = time.time()
    for rk_name, (rk_bytes, rk_fn) in rk_rep.items():
        # stage 1: ring-key top-k per (query robot, bank robot, keyframe) on the quantised ring key
        top, d1 = {}, {}
        for q, b in pairs:
            tree = cKDTree(rk_full[b])                                 # bank: own full-precision ring keys
            k = min(a.topk, len(sc[b]))
            dd, ii = tree.query(rk_fn(rk_full[q]), k=k)
            top[(q, b)] = ii.reshape(len(sc[q]), -1)
            d1[(q, b)] = dd.reshape(len(sc[q]), -1)[:, 0]
        # ring key only: candidate = ring-key nearest neighbour, score = -distance
        sc_l, tr_l, dq = [], [], []
        for q, b in pairs:
            j = top[(q, b)][:, 0]
            dsel = dist[(q, b)][np.arange(len(j)), j]
            sc_l.append(-d1[(q, b)]); tr_l.append(dsel < a.radius)
        st = pr_stats(np.concatenate(sc_l), np.concatenate(tr_l), n_pos)
        results.append(dict(mode='ringkey_only', rk=rk_name, bits=0, gate_pct=100, bytes_per_kf=rk_bytes,
                            top1=float(np.concatenate(tr_l).sum() / n_pos), frac_requested=0.0, **st))
        full.append((np.concatenate(sc_l), np.concatenate(tr_l), np.ones(n_rows, bool)))
        print('%-12s ring key only        bytes/kf %6.0f  top1 %.3f  R@P.90 %.3f' % (rk_name, rk_bytes, results[-1]['top1'], st['R@P>=0.90']))

        for bits in bits_list:
            desc_bytes = CELLS * bits / 8.0
            S, T = {}, {}
            for q, b in pairs:
                s_best = np.zeros(len(sc[q])); t_best = np.zeros(len(sc[q]), bool)
                for i in range(len(sc[q])):
                    qq = Query(quantise(sc[q][i], bits, vmax))
                    cand = top[(q, b)][i]
                    sims = [qq.sim(*bank_unit[b][j]) for j in cand]
                    m = int(np.argmax(sims))
                    s_best[i] = sims[m]
                    t_best[i] = dist[(q, b)][i, cand[m]] < a.radius
                S[(q, b)], T[(q, b)] = s_best, t_best
            # gate sweep (100 % = everything is requested)
            alld1 = np.concatenate([d1[p] for p in pairs])
            for pct in (5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100):
                tau = np.quantile(alld1, pct / 100.0) if pct < 100 else np.inf
                sc_all, tr_all, ev_l = [], [], []
                req = {r: np.zeros(len(sc[r]), bool) for r in robots}
                for q, b in pairs:
                    ev = d1[(q, b)] <= tau
                    req[q] |= ev; ev_l.append(ev)
                    sc_all.append(S[(q, b)][ev]); tr_all.append(T[(q, b)][ev])
                sc_all = np.concatenate(sc_all); tr_all = np.concatenate(tr_all)
                frac = float(sum(req[r].sum() for r in robots) / n_kf)
                st = pr_stats(sc_all, tr_all, n_pos)
                results.append(dict(mode='two_stage', rk=rk_name, bits=bits, gate_pct=pct,
                                    bytes_per_kf=rk_bytes + frac * desc_bytes, frac_requested=frac,
                                    top1=float(tr_all.sum() / n_pos), **st))
                full.append((np.concatenate([S[p] for p in pairs]), np.concatenate([T[p] for p in pairs]), np.concatenate(ev_l)))
            if rk_name == 'rk32':   # single stage: no ring key sent, receiver derives it from the full descriptor
                sc_all = np.concatenate([S[p] for p in pairs]); tr_all = np.concatenate([T[p] for p in pairs])
                st = pr_stats(sc_all, tr_all, n_pos)
                results.append(dict(mode='single_stage', rk='-', bits=bits, gate_pct=100, bytes_per_kf=desc_bytes,
                                    frac_requested=1.0, top1=float(tr_all.sum() / n_pos), **st))
                full.append((sc_all, tr_all, np.ones(n_rows, bool)))
                print('single stage %2d bit        bytes/kf %6.0f  top1 %.3f  R@P.90 %.3f  R@P.99 %.3f  (%.0f s)' % (
                    bits, desc_bytes, results[-1]['top1'], st['R@P>=0.90'], st['R@P>=0.99'], time.time() - t0))
        sys.stdout.flush()

    ref_i = next(i for i, r in enumerate(results) if r['mode'] == 'single_stage' and r['bits'] == max(bits_list))
    if a.boot > 0:
        print('\nbootstrap: %d resamples of %d-keyframe blocks ...' % (a.boot, a.block)); sys.stdout.flush()
        bt = Boot(blk, hasT_full, a.boot, a.seed)
        refv = bt.values(*full[ref_i])
        for r, f_ in zip(results, full):
            v = bt.values(*f_)
            r['R@P>=0.90_lo'], r['R@P>=0.90_hi'] = [float(x) for x in np.percentile(v, [2.5, 97.5])]
            d = v - refv
            r['diff_vs_ref_lo'], r['diff_vs_ref_hi'] = [float(x) for x in np.percentile(d, [2.5, 97.5])]
        ref = results[ref_i]
        print('reference R@P>=0.90 = %.3f  95%% interval [%.3f, %.3f]' % (ref['R@P>=0.90'], ref['R@P>=0.90_lo'], ref['R@P>=0.90_hi']))
        print('\n%-13s %-5s %4s %5s %9s %8s %18s %22s' % ('mode', 'rk', 'bits', 'gate', 'bytes/kf', 'R@P.90', '95% interval', 'diff to reference'))
        for r in results:
            if r['mode'] == 'two_stage' and r['gate_pct'] not in (30, 50, 100): continue
            print('%-13s %-5s %4d %4d%% %9.0f %8.3f  [%6.3f, %6.3f]  [%+.3f, %+.3f]' % (r['mode'], r['rk'], r['bits'], r['gate_pct'], r['bytes_per_kf'],
                  r['R@P>=0.90'], r['R@P>=0.90_lo'], r['R@P>=0.90_hi'], r['diff_vs_ref_lo'], r['diff_vs_ref_hi']))
    with open(os.path.join(a.out, 'bandwidth_table.csv'), 'w', newline='') as f:
        cols = ['mode', 'rk', 'bits', 'gate_pct', 'bytes_per_kf', 'frac_requested', 'top1', 'R@P>=0.90', 'R@P>=0.99'] + \
               (['R@P>=0.90_lo', 'R@P>=0.90_hi', 'diff_vs_ref_lo', 'diff_vs_ref_hi'] if a.boot > 0 else [])
        w = csv.writer(f); w.writerow(cols)
        for r in results:
            w.writerow([('%.4f' % r[c]) if isinstance(r[c], float) else r[c] for c in cols])
    json.dump(dict(radius_m=a.radius, queries=n_rows, queries_with_true_match=n_pos, keyframes=n_kf, results=results),
              open(os.path.join(a.out, 'bandwidth_results.json'), 'w'), indent=1)

    # headline: cheapest configuration that keeps 95 % of the full-float single-stage recall
    ref = next(r for r in results if r['mode'] == 'single_stage' and r['bits'] == max(bits_list))
    for key in ('R@P>=0.90', 'top1'):
        ok = [r for r in results if r['mode'] != 'ringkey_only' and r[key] >= 0.95 * ref[key]]
        best = min(ok, key=lambda r: r['bytes_per_kf']) if ok else None
        print('\nreference (%d-bit single stage, %d B/kf): %s = %.3f' % (ref['bits'], ref['bytes_per_kf'], key, ref[key]))
        if best:
            print('cheapest config with >= 95%% of that: %s, %s, %d-bit, gate %d%% -> %.0f B/kf (%.1fx less), %s = %.3f'
                  % (best['mode'], best['rk'], best['bits'], best['gate_pct'], best['bytes_per_kf'],
                     ref['bytes_per_kf'] / best['bytes_per_kf'], key, best[key]))

    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, axs = plt.subplots(1, 2, figsize=(12, 4.8))
        for ax, key, title in ((axs[0], 'R@P>=0.90', 'recall at precision >= 0.90'), (axs[1], 'top1', 'top-1 hit rate (no threshold)')):
            for bits in bits_list:
                for rk, ls in (('rk32', '-'), ('rk8', '--')):
                    pts = sorted([r for r in results if r['mode'] == 'two_stage' and r['bits'] == bits and r['rk'] == rk],
                                 key=lambda r: r['bytes_per_kf'])
                    ax.plot([p['bytes_per_kf'] for p in pts], [p[key] for p in pts], ls, marker='.',
                            label='two-stage %d-bit, %s' % (bits, rk) if True else None, alpha=.8)
            ss = [r for r in results if r['mode'] == 'single_stage']
            ax.scatter([r['bytes_per_kf'] for r in ss], [r[key] for r in ss], c='k', marker='s', zorder=5, label='single stage (no ring key)')
            ro = [r for r in results if r['mode'] == 'ringkey_only']
            ax.scatter([r['bytes_per_kf'] for r in ro], [r[key] for r in ro], c='r', marker='x', zorder=5, label='ring key only')
            ax.set_xscale('log'); ax.set_xlabel('bytes sent per keyframe'); ax.set_ylabel(key); ax.set_title(title)
            ax.grid(alpha=.3, which='both')
        axs[1].legend(fontsize=6, ncol=2)
        fig.tight_layout(); fig.savefig(os.path.join(a.out, 'bandwidth_curve.png'), dpi=140)
    except Exception as e:
        print('no plot:', e)
    print('\nwrote %s/bandwidth_table.csv, bandwidth_results.json, bandwidth_curve.png' % a.out)


if __name__ == '__main__':
    main()
