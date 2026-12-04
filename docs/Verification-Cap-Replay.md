# Byte-capped verification replay (2026-12-03, GRACO, stock TEASER++ on the team PC)

Scripts: `frontend_run/verify_payload_study.py --n 300 --pos-m 10 --neg-m 10 --voxels 0.5 --out payload_cap` then `cap_experiment.py payload_cap/pairs_stock.csv`. 300 true candidates (GPS distance below 10 m) from the GRACO candidate list, registered with stock cslam TEASER++ (min inliers 60, 0.5 m voxel, float32 clouds, 72,290 B each). Candidates are replayed best-similarity-first. No false candidates were available (the candidate file has none beyond 10 m), so false accepts are 0 by construction and were not measured.

Stock: 162 of 300 registrations succeed (54%) for 21.69 MB of clouds (7.5 closures per MB).

| Rule | Clouds | MB | True closures kept | Closures per MB |
|---|---|---|---|---|
| similarity >= 0.70 | 262 | 19.01 | 162 (100%) | 8.5 |
| similarity >= 0.75 | 244 | 17.68 | 160 (99%) | 9.0 |
| similarity >= 0.78 | 220 | 15.98 | 154 (95%) | 9.6 |
| similarity >= 0.80 | 195 | 14.22 | 144 (89%) | 10.1 |
| similarity >= 0.82 | 154 | 11.32 | 122 (75%) | 10.8 |
| similarity >= 0.84 | 113 | 8.43 | 95 (59%) | 11.3 |
| budget 2 MB | 26 | 2.00 | 26 (16%) | 13.0 |
| budget 4 MB | 52 | 3.97 | 48 (30%) | 12.1 |
| budget 6 MB | 79 | 5.97 | 71 (44%) | 11.9 |
| budget 8 MB | 106 | 7.97 | 89 (55%) | 11.2 |
| budget 10 MB | 135 | 9.97 | 110 (68%) | 11.0 |
| send all | 300 | 21.69 | 162 (100%) | 7.5 |

Reading: ordering clouds by descriptor similarity raises closures per MB from 7.5 to about 10-13 (1.3 to 1.7 times). A threshold of 0.75 to 0.78 saves 18 to 26% of the cloud bytes and loses 1 to 5% of the closures; 0.80 saves a third and loses 11%. The earlier 150-pair sample suggested no loss at the top 75%; the 300-pair sample shows a small loss, so use this table. Clouds are the byte cost that dominates once descriptors are 2-bit, so this is the lever that is left; it is a modest one (about 1.3x on cloud bytes at no meaningful loss), not an order of magnitude.

Limits: true pairs within 10 m only, so the effect on false closures (probably favourable, since false pairs score low) is not measured; one dataset and one robot's bag; thresholds are sample values, not tuned on held-out data; the effect on final map accuracy is not tested; registration success is itself fragile (3 mm of noise drops it from 53% to 40%).
