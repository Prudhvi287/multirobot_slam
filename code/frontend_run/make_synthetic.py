#!/usr/bin/env python3
"""Fake data to test the mechanics of fusion_analyze.py (NOT evidence about fusion).

Three robots drive overlapping loops; each keyframe gets a ScanContext-like and a CosPlace-like descriptor
that depends on place (so revisits match), plus noise.  Lidar is made to fail in 'open' areas and the camera
in 'dark' areas, so fusion should help when the failures are independent.
Writes feats/robot<r>.npz and snap/gps_robot_<r>.csv (lat/lon from local metres)."""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sc_fast


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='synth')
    ap.add_argument('--n', type=int, default=300)
    ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    rng = np.random.default_rng(a.seed)
    os.makedirs(a.out + '/feats', exist_ok=True); os.makedirs(a.out + '/snap', exist_ok=True)

    # place codes on a grid of 20 m cells; descriptor = f(cell code)
    codes_l = {}; codes_c = {}

    def code(table, cell, shape):
        if cell not in table:
            table[cell] = rng.random(shape) * (rng.random(shape) < 0.5)
        return table[cell]

    R = 6378137.0
    for r in range(3):
        th = np.linspace(0, 2 * np.pi, a.n, endpoint=False) + r * 0.3
        rad = 120 + 1.5 * r
        xy = np.c_[rad * np.cos(th), rad * np.sin(th)] + rng.normal(0, 1.5, (a.n, 2))
        sc = np.zeros((a.n, *sc_fast.SHAPE), np.float32); cp = np.zeros((a.n, 64), np.float32)
        for i, (x, y) in enumerate(xy):
            cell = (int(x // 20), int(y // 20))
            open_area = (cell[0] * 7 + cell[1] * 3) % 5 == 0
            dark = (cell[0] * 5 + cell[1] * 11) % 7 == 0
            base_l = code(codes_l, cell, sc_fast.SHAPE)
            base_c = rng.normal(size=64) if cell not in codes_c else codes_c[cell]; codes_c[cell] = base_c
            sc[i] = (rng.random(sc_fast.SHAPE) if open_area else base_l + 0.15 * rng.random(sc_fast.SHAPE))
            cp[i] = (rng.normal(size=64) if dark else base_c + 0.3 * rng.normal(size=64))
        ids = np.arange(a.n)
        lat = 40.0 + np.degrees(xy[:, 1] / R)
        lon = -75.0 + np.degrees(xy[:, 0] / (R * np.cos(np.radians(40.0))))
        np.savez_compressed('%s/feats/robot%d.npz' % (a.out, r), ids=ids, stamps=ids * 1.0, sc=sc, cp=cp,
                            gps=np.c_[lat, lon, np.zeros(len(ids))])
        with open('%s/snap/gps_robot_%d.csv' % (a.out, r), 'w') as f:
            f.write('vertice_id,latitude,longitude,altitude\n')
            for i in ids:
                f.write('%d,%.9f,%.9f,0.0\n' % (i, lat[i], lon[i]))
    print('wrote', a.out)


if __name__ == '__main__':
    main()
