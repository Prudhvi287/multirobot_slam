# Offline tests added on 2026-12-03

## 1. Merge rule: when to declare the maps merged (done, GRACO replay; reproduced on the team PC)

Script: `backend_run/merge_state.py` (uses the bundled GRACO snapshot; `python3 merge_state.py 30 0,5,10,20`, about 3 minutes). Closures replayed in arrival order, 0/5/10/20 wrong ones added, 30 trials each. Naive = every arrived closure feeds the robust transform solve. Gated K = per robot pair the largest mutually consistent set (PCM, eps 20); a pair is Strong at K or more closures; merged when Strong pairs link all robots. Bad merge = joint ATE above 30 m at the first merge.

| Wrong closures | Naive: bad first merge | Gate 2 | Gate 3 | Gate 4 | Merge progress naive / gate 4 | Real closures at merge naive / gate 4 |
|---|---|---|---|---|---|---|
| 0 | 0% | 0% | 0% | 0% | 0.92 / 0.93 | 22 / 25 |
| 5 | 93% | 27% | 3% | 0% | 0.87 / 0.93 | 17 / 25 |
| 10 | 97% | 67% | 10% | 0% | 0.86 / 0.93 | 13 / 25 |
| 20 | 100% | 90% | 47% | 10% | 0.86 / 0.93 | 12 / 25 |

Reading: a gate of 4 mutually consistent closures avoids a bad first merge in all trials with up to 10 wrong closures and 90% of trials with 20; the cost is a later merge (about 0.06 of progress) and about 25 real closures needed. The headline columns were identical on the team PC; the naive rule's later-state numbers differ slightly (GTSAM build) and are not quoted. Limits: one dataset (GRACO, 3 robots), one kind of wrong closure, GPS-judged ATE, final ATE of gated runs (21.4 m) is not distinguishable from naive (16.8 to 24.0 m) given GPS noise.

## 2. Byte breakdown from the saved logs (inconclusive, replaced by 2b)

Script: `frontend_run/byte_breakdown.py`. GRACO stock run: log.csv total_front_end_cumulative_communication_bytes = 13,284,600 B; keyframes 2,672 x 4,800 B = 12,825,600 B; remainder 459,000 B over 177 registrations (117 successful, 60 failed) = about 2.6 kB each. A 0.5 m voxel cloud at 12 B per point would be far larger, so the log undercounts verification clouds. KITTI: logged 16.3 MB against 17.8 MB expected for descriptors alone (negative remainder: not all descriptors counted at snapshot time). So the log cannot give the breakdown. Source facts: Swarm-SLAM sends the voxel-downsampled keyframe cloud (frontend.voxel_size 0.5 m default) as float32 xyz (lidar_handler_node.py send_local_descriptors_request).

## 2b. Verification clouds are about half the traffic (measured on the GRACO-0 bag)

Script: `frontend_run/cloud_size.py` (100 scans, median per-cloud size). Raw cloud 28,935 points. Per cloud at voxel 0.25 / 0.5 / 1.0 / 2.0 m: 114,114 / 73,332 / 43,002 / 21,006 B as float32 (compressed with 0.1 m quantisation + delta + zlib: 22,655 / 16,841 / 11,070 / 6,124 B). With 177 registrations at the stock 0.5 m voxel the clouds total about 13.0 MB, the same as the descriptors (2,672 x 4,800 B = 12.8 MB). A descriptor-only cut (to 300 B) therefore reduces the total from about 25.8 MB to about 13.5 MB (1.9x), not 16x. Caveats: 177 may count some clouds that serve several matches; sample from robot 0 only; the live `ros2 topic bw` check was not possible (no cslam run was active).

## 2c. Can the verification clouds be shrunk? (done, GRACO, stock TEASER++ on the team PC)

Script: `frontend_run/verify_payload_study.py` (true pairs from candidates.csv with GPS distance below 5 m, n = 40; later below 10 m, n = 150; both robots' clouds from the bags; registration through cslam `compute_transform`, min inliers 60). No false pairs were available, so false-accept rates were not measured.

| Variant (n = 40, pairs within 5 m) | B per cloud | Registration succeeds | Agrees with stock pose |
|---|---|---|---|
| stock (0.5 m, float32) | 70,926 | 0.53 | 1.00 |
| stock, repeated | 70,926 | 0.53 | 1.00 |
| stock, points reordered | 70,926 | 0.53 | 1.00 |
| stock + 3 mm noise | 70,926 | 0.40 | 0.76 |
| quantised 0.02 m + zlib | 23,348 | 0.25 | 0.48 |
| quantised 0.05 m + zlib | 19,638 | 0.17 | 0.29 |
| quantised 0.1 m + zlib | 16,620 | 0.15 | 0.29 |
| quantised 0.1 m, voxel 0.75 / 1.0 / 1.5 / 2.0 m | 13,234 to 6,088 | 0.20 to 0.28 | 0.38 to 0.48 |

On the 150-pair set (within 10 m): stock 0.48, quantised 0.1 m 0.09.

Reading: lossy compression of the clouds is not usable. Registration is deterministic and order-independent, but stock results flip with 3 mm of noise, so many successes are close to the 60-inlier threshold. The 53% and 48% stock success rates also mean about half of the cloud traffic is already spent on registrations that fail. Small sample (21 vs 16 successes of 40 for the noise test).

## 2d. A similarity cut-off before sending clouds (done, 150 true pairs within 10 m, stock registration)

Script: `frontend_run/success_predictor.py` on `payload_pos/pairs_stock.csv`.

| True distance | n | Success |
|---|---|---|
| 0 to 2 m | 69 | 0.77 |
| 2 to 4 m | 51 | 0.35 |
| 4 to 6 m | 17 | 0.06 |
| 6 to 10 m | 13 | 0.00 |

| ScanContext similarity tercile | Range | n | Success |
|---|---|---|---|
| low | 0.539 to 0.784 | 51 | 0.08 |
| middle | 0.784 to 0.838 | 51 | 0.55 |
| high | 0.838 to 0.918 | 50 | 0.80 |

Correlation of success with similarity 0.59, with distance -0.52.

| Clouds sent, best similarity first | Clouds | MB | Successes kept | Successes per MB |
|---|---|---|---|---|
| top 25% | 37 | 2.80 | 46% | 11.8 |
| top 50% | 75 | 5.53 | 78% | 10.1 |
| top 75% | 112 | 8.16 | 100% | 8.8 |
| all | 150 | 10.90 | 100% | 6.6 |

Reading: the descriptor similarity predicts whether verification will succeed. Skipping the bottom quarter of candidates removes a quarter of the cloud bytes and none of the successes in this sample; skipping the bottom half removes half the bytes and a fifth of the successes. Caveats: only true pairs within 10 m were available (real candidate lists also contain false pairs with low similarity, so the saving there is probably larger, not measured); the cut-offs here are sample quantiles, a deployed rule needs an absolute similarity threshold (about 0.78 to 0.80 on this dataset) tuned on held-out data; one dataset, one robot's bag. Not yet shown: that the lost successes matter for the final map.

## 3. Bandwidth study with confidence intervals (done, GRACO, run on the team PC)

`frontend_run/bandwidth_study.py --boot 200` (block bootstrap, 50-keyframe blocks, all configurations on the same resamples). Recall at precision 0.90; "diff" = paired 95% interval of the difference to float32 (4,800 B).

| Configuration | Bytes/kf | Recall 10 m | diff 10 m | Recall 5 m | diff 5 m |
|---|---|---|---|---|---|
| float32 single stage | 4,800 | 0.798 [0.669, 0.906] | reference | 0.898 [0.814, 0.960] | reference |
| 8-bit | 1,200 | 0.798 | [0.000, +0.001] | 0.899 | [-0.001, +0.004] |
| 4-bit | 600 | 0.802 | [-0.002, +0.005] | 0.898 | [-0.006, +0.003] |
| 2-bit | 300 | 0.810 | [-0.003, +0.019] | 0.901 | [-0.002, +0.016] |
| two-stage 2-bit, uint8 ring key, gate 50% | 239 | 0.804 | [-0.007, +0.017] | 0.903 | [-0.007, +0.015] |
| two-stage 2-bit, uint8 ring key, gate 30% | 175 | 0.778 | [-0.051, +0.002] | 0.880 | [-0.040, +0.001] |
| ring key only (uint8) | 20 | 0.405 | [-0.566, -0.228] | 0.347 | [-0.688, -0.305] |

Reading: no loss is detectable from quantisation down to 2 bits (300 B, 16x) or with a 50% ring-key gate (239 B, 20x); the 30% gate (175 B, 27x) loses up to about 5 points. The absolute recall interval is wide because trajectory segments differ; the paired differences are tight. Flag: at the 5 m radius, recall at precision 0.99 fell from 0.767 (float32) to 0.741 (4-bit) and 0.742 (2-bit); no interval was computed for that metric, and it matters because false closures are costly (check before choosing 2-bit). Top-1 at the 50% gate is lower than float32 (0.875 against 0.914 at 10 m) because the gate skips some queries; top-1 is not the operating metric.

## 4. Not feasible offline

Weighting each closure by its registration quality: the saved snapshots store fixed edge noise (no inlier counts), so it needs a logging patch in the live run first.
