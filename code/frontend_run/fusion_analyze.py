#!/usr/bin/env python3
"""Offline test of lidar-camera fusion for inter-robot loop-closure candidates.

Question: does adding a camera (CosPlace) score to the lidar (ScanContext) score separate true from
false inter-robot candidates better than the better single sensor, and by how much do the two failure
sets overlap?  Gate for the front end: if the fused score is not clearly better than the best single
sensor, the fusion is dropped (as the warm-start idea was in the back-end study).

Inputs
  --feat  folder with robot<r>.npz from fusion_extract.py (ids, sc, cp, ...)
  --snap  Swarm-SLAM snapshot folder holding gps_robot_<r>.csv (same run as the pose_timestamps)
Output (in --out): summary.json, candidates.csv, pr_curves.png

Simplifications (documented, not hidden): the bank of a query is the whole other trajectory (the live
system only sees descriptors that have already arrived); one candidate per query and bank robot, as in
Swarm-SLAM's search_best; truth = GPS distance below --radius metres.
"""
import argparse
import csv
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sc_fast
from gps_utils import load_enu, to_enu, LOW


def unit(v):
    n = np.linalg.norm(v, axis=1, keepdims=True)
    return v / np.maximum(n, 1e-12)


def load_feats(feat_dir):
    feats = {}
    for p in sorted(glob.glob(os.path.join(feat_dir, 'robot*.npz'))):
        r = int(os.path.basename(p)[5:-4])
        z = np.load(p)
        ids = z['ids'].astype(np.int64) & LOW
        if len(np.unique(ids)) < len(ids):  # ids collapsed by an old float conversion; rows are in keyframe order
            print('robot %d: ids not unique, using row index' % r)
            ids = np.arange(len(ids), dtype=np.int64)
        feats[r] = dict(gps=(z['gps'] if 'gps' in z.files else None), kf=ids, sc=z['sc'].astype(np.float64), cp=unit(z['cp'].astype(np.float64)))
    return feats


def candidates(feats, gps, radius):
    """One row per (query, bank robot, candidate source). Returns list of dicts."""
    rows = []
    robots = sorted(feats)
    for q in robots:
        fq = feats[q]
        for b in robots:
            if b == q:
                continue
            fb = feats[b]
            rks = np.array([sc_fast.ring_key(s) for s in fb['sc']])
            kfb = fb['kf']
            gb = np.array([gps[b].get(int(k), [np.nan] * 3) for k in kfb])
            okb = ~np.isnan(gb[:, 0])
            for i, ka in enumerate(fq['kf']):
                pa = gps[q].get(int(ka))
                if pa is None:
                    continue
                # does the bank contain a true match for this query?
                d_all = np.linalg.norm(gb[:, :2] - pa[:2], axis=1)
                d_all[~okb] = np.inf
                has_true = bool(d_all.min() < radius)
                # lidar candidate (cslam search_best) and camera candidate (cosine NN)
                jl, sl = sc_fast.search_best(fq['sc'][i], fb['sc'], rks)
                cams = fb['cp'] @ fq['cp'][i]
                jc = int(np.argmax(cams))
                for src, j in (('lidar', jl), ('camera', jc)):
                    sl_j = sl if j == jl else sc_fast.sc_similarity(fq['sc'][i], fb['sc'][j])
                    sc_j = float(cams[j])
                    rows.append(dict(q=q, b=b, kq=int(ka), kb=int(kfb[j]), src=src, s_l=float(sl_j),
                                     s_c=sc_j, dist=float(d_all[j]), true=bool(d_all[j] < radius),
                                     has_true=has_true))
    return rows


def pr_stats(score, true, n_pos):
    """Precision-recall over a ranked candidate list; recall relative to queries that have a true match."""
    o = np.argsort(-score)
    t = true[o].astype(float)
    tp = np.cumsum(t)
    prec = tp / np.arange(1, len(t) + 1)
    rec = tp / max(n_pos, 1)
    ap = float(np.sum(np.diff(np.r_[0, rec]) * prec))
    out = dict(AP=ap)
    for p in (0.9, 0.95, 0.99):
        m = prec >= p
        out['recall@P>=%.2f' % p] = float(rec[m].max()) if m.any() else 0.0
    out['max_F1'] = float(np.max(2 * prec * rec / np.maximum(prec + rec, 1e-12)))
    return out, (rec, prec)


def logistic_oof(X, y, groups, folds=5):
    """Out-of-fold logistic-regression probability (temporal block folds, no leakage)."""
    from sklearn.linear_model import LogisticRegression
    from sklearn.model_selection import GroupKFold
    p = np.zeros(len(y))
    ng = len(np.unique(groups))
    gkf = GroupKFold(n_splits=min(folds, ng))
    for tr, te in gkf.split(X, y, groups):
        if len(np.unique(y[tr])) < 2:
            p[te] = y[tr].mean()
            continue
        m = LogisticRegression(C=10.0, max_iter=1000).fit(X[tr], y[tr])
        p[te] = m.predict_proba(X[te])[:, 1]
    return p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--feat', required=True)
    ap.add_argument('--snap', default=None, help='only needed if the npz files carry no gps')
    ap.add_argument('--out', default='frontend_results')
    ap.add_argument('--radius', type=float, default=10.0, help='true if GPS distance below this (m)')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    feats = load_feats(a.feat)
    robots = sorted(feats)
    if all(feats[r]['gps'] is not None for r in robots):      # GPS taken from the bag by the extractor
        ref = next(feats[r]['gps'][np.isfinite(feats[r]['gps'][:, 0])][0] for r in robots)
        gps = {}
        for r in robots:
            g = feats[r]['gps']; ok = np.isfinite(g[:, 0])
            enu = to_enu(g[ok], ref)
            gps[r] = dict(zip(feats[r]['kf'][ok].tolist(), enu))
    else:
        gps = load_enu(a.snap, robots)
    print('robots', robots, 'keyframes', {r: len(feats[r]['kf']) for r in robots})

    rows = candidates(feats, gps, a.radius)
    s_l = np.array([r['s_l'] for r in rows]); s_c = np.array([r['s_c'] for r in rows])
    true = np.array([r['true'] for r in rows]); src = np.array([r['src'] for r in rows])
    groups = np.array(['%d_%d' % (r['q'], r['kq'] // 50) for r in rows])
    X = np.c_[s_l, s_c, s_l * s_c]
    p_log = logistic_oof(X, true.astype(int), groups)
    prod = np.clip(s_l, 0, 1) * np.clip(s_c, 0, 1)

    # queries (robot, bank, keyframe) with a true match in the bank: recall denominator
    qkeys = {}
    for r in rows:
        qkeys[(r['q'], r['b'], r['kq'])] = r['has_true']
    n_pos = int(sum(qkeys.values()))
    n_q = len(qkeys)

    # per-query best candidate for each method
    def per_query(score_all, pool=None):
        best = {}
        for idx, r in enumerate(rows):
            if pool is not None and r['src'] not in pool:
                continue
            k = (r['q'], r['b'], r['kq'])
            if k not in best or score_all[idx] > score_all[best[k]]:
                best[k] = idx
        ids = np.array(list(best.values()))
        return score_all[ids], true[ids]

    methods = {
        'lidar only (ScanContext)': (s_l, {'lidar'}),
        'camera only (CosPlace)': (s_c, {'camera'}),
        'fused product, lidar candidates': (prod, {'lidar'}),
        'fused product, both candidates': (prod, {'lidar', 'camera'}),
        'fused logistic, lidar candidates': (p_log, {'lidar'}),
        'fused logistic, both candidates': (p_log, {'lidar', 'camera'}),
    }
    summary = dict(radius_m=a.radius, queries=n_q, queries_with_true_match=n_pos,
                   candidates=len(rows), methods={}, curves={})
    curves = {}
    for name, (score, pool) in methods.items():
        sc_, tr_ = per_query(score, pool)
        st, curve = pr_stats(sc_, tr_, n_pos)
        st['n_candidates'] = int(len(sc_)); st['precision_all'] = float(tr_.mean())
        summary['methods'][name] = st
        curves[name] = curve

    # failure correlation on the lidar and camera candidate lists
    neg = ~true
    out = {}
    for tag, mask in (('all', np.ones(len(rows), bool)),):
        n = neg & mask
        if n.sum() > 50:
            tl = np.quantile(s_l[n], 0.95); tc = np.quantile(s_c[n], 0.95)
            fl = n & (s_l >= tl); fc = n & (s_c >= tc)
            both = (fl & fc).sum()
            out['P(camera FP | lidar FP) at 5% FP each'] = float(both / max(fl.sum(), 1))
            out['independent expectation'] = 0.05
            out['pearson(s_l, s_c) on false candidates'] = float(np.corrcoef(s_l[n], s_c[n])[0, 1])
    summary['failure_overlap'] = out

    dim = feats[robots[0]]['cp'].shape[1]
    n_kf = sum(len(feats[r]['kf']) for r in robots)
    summary['descriptor_bytes_per_keyframe'] = dict(lidar=sc_fast.SHAPE[0] * sc_fast.SHAPE[1] * 4,
                                                    camera=dim * 4, both=sc_fast.SHAPE[0] * sc_fast.SHAPE[1] * 4 + dim * 4)
    summary['keyframes_total'] = n_kf

    json.dump(summary, open(os.path.join(a.out, 'summary.json'), 'w'), indent=1)
    with open(os.path.join(a.out, 'candidates.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['q_robot', 'bank_robot', 'q_kf', 'bank_kf', 'source', 's_lidar', 's_camera',
                    'gps_dist_m', 'true', 'fused_logistic'])
        for r, pl in zip(rows, p_log):
            w.writerow([r['q'], r['b'], r['kq'], r['kb'], r['src'], '%.4f' % r['s_l'], '%.4f' % r['s_c'],
                        '%.2f' % r['dist'], int(r['true']), '%.4f' % pl])
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(figsize=(7, 5))
        for name, (rec, prec) in curves.items():
            ax.plot(rec, prec, label='%s (AP %.2f)' % (name, summary['methods'][name]['AP']))
        ax.set_xlabel('recall of queries with a true match'); ax.set_ylabel('precision')
        ax.set_ylim(0, 1.02); ax.legend(fontsize=7); ax.grid(alpha=.3)
        fig.tight_layout(); fig.savefig(os.path.join(a.out, 'pr_curves.png'), dpi=130)
    except Exception as e:  # plotting is optional
        print('no plot:', e)

    print('\nqueries %d, with a true match %d, candidates %d (radius %.0f m)' % (n_q, n_pos, len(rows), a.radius))
    print('%-36s %6s %8s %8s %8s %7s' % ('method', 'AP', 'R@P.90', 'R@P.95', 'R@P.99', 'maxF1'))
    for name, st in summary['methods'].items():
        print('%-36s %6.3f %8.3f %8.3f %8.3f %7.3f' % (name, st['AP'], st['recall@P>=0.90'],
              st['recall@P>=0.95'], st['recall@P>=0.99'], st['max_F1']))
    print('failure overlap:', json.dumps(out))
    print('bytes per keyframe:', summary['descriptor_bytes_per_keyframe'])


if __name__ == '__main__':
    main()
