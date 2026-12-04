import json,collections,statistics as s
for n in ['kitti','graco']:
    import os
    if not os.path.exists('out_phase4c_'+n+'.json'): continue
    R=json.load(open(f'out_phase4c_{n}.json')); g=collections.defaultdict(list)
    for r in R: g[(r['rate'],r['filter'])].append(r)
    print(n)
    for (k,f),v in sorted(g.items()):
        kept=sum(x['kept'] for x in v); real=sum(x['real_kept'] for x in v); nr=sum(x['n_real'] for x in v)
        print(f" k={k:2} {f:10} n={len(v)} prec {real/kept if kept else 0:.2f} rec {real/nr:.2f} | gnc_ok {sum(x['gnc_ok'] for x in v):2}/{len(v)} ate_med {s.median(x['gnc_ate'] for x in v):6.2f} dev_med {s.median(x['gnc_dev'] for x in v):6.2f} gnc_sec {s.median(x['gnc_sec'] for x in v):5.1f}")
