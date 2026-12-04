import json,collections,statistics as s
for n in ['kitti','graco']:
    rows=json.load(open(f'out_phase2b_{n}.json'))
    g=collections.defaultdict(list)
    for r in rows: g[(r['rate'],r['filter'])].append(r)
    print(n)
    for (k,f),v in sorted(g.items()):
        print(f" rate={k:3} {f:10} n={len(v):2} gnc_ok {sum(x['gnc_ok'] for x in v):2} ate_med {s.median(x['gnc_ate'] for x in v):7.2f} filt_kept {s.median(x['kept'] for x in v):5} gnc_kept_after {s.median(x['gnc_kept_after'] for x in v):5}")
