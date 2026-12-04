# Lidar descriptor bandwidth study (offline, GRACO)

Status: 2026-12-03. Offline result only (place-recognition quality against bytes). Not yet tested in the live back end, so no ATE number yet. Script: `frontend_run/bandwidth_study.py` (reads `feats/robot*.npz`, no ROS). Outputs: `bw_results/bandwidth_table.csv`, `bandwidth_results.json`, `bandwidth_curve.png`.

## 1. Question

How few bytes per keyframe can the lidar descriptor use before inter-robot place recognition degrades? This is the "error against bytes" part of the problem statement. Swarm-SLAM sends the full ScanContext (20 x 60 float32 = 4,800 B) per keyframe.

## 2. Setup

* Data: GRACO ground sequences 01, 04, 05 as robots 0, 1, 2 (2,833 keyframes). 5,666 query rows (query keyframe x other robot); 1,220 have a true match within 10 m by GPS.
* Receiver model: the received descriptor (quantised) is compared with the receiver's own full-precision descriptors, using Swarm-SLAM's search (ring-key top-10, then best ScanContext similarity over all yaw shifts). Our vectorised similarity equals `sc_fast` / cslam to 2e-16.
* Variants:
  * Single stage: full ScanContext at 32, 16, 8, 4, 2 bits per cell (4,800 / 2,400 / 1,200 / 600 / 300 B). Zero cells stay zero.
  * Two stage: the ring key (20 values; 80 B as float32, 20 B as uint8) is sent for every keyframe; a receiver whose best ring-key distance is under a gate asks for the full descriptor, which is then sent once. The gate is swept (5% to 100% of rows).
  * Ring key only.
* Metrics: R@P>=0.90 (recall of queries with a true match at the best threshold keeping precision >= 0.90), top-1 hit rate (no threshold), bytes per keyframe (ring key + full descriptor x fraction requested).

## 3. Result

| Configuration | Bytes / keyframe | R@P>=0.90 | top-1 |
|---|---|---|---|
| Full float32 (baseline) | 4,800 | 0.798 | 0.914 |
| 16-bit | 2,400 | 0.798 | 0.914 |
| 8-bit | 1,200 | 0.798 | 0.914 |
| 4-bit | 600 | 0.802 | 0.914 |
| 2-bit | 300 | 0.810 | 0.912 |
| Two stage, 2-bit, uint8 ring key, gate 50% | 239 | 0.804 | 0.875 |
| Two stage, 2-bit, uint8 ring key, gate 30% | 175 | 0.778 | 0.795 |
| Ring key only (uint8) | 20 | 0.405 | 0.865 |
| Ring key only (float32) | 80 | 0.397 | 0.866 |

* **Quantisation is almost free.** Down to 2 bits per cell (16x fewer bytes) the recall and top-1 are equal to float32 within noise (the +1 point at 2-bit is about 13 queries of 1,220; do not read it as a gain).
* **Cheapest configuration keeping 95% of the float32 recall at P>=0.90:** two stage, 2-bit, uint8 ring key, gate 30%: 175 B/keyframe, 27x fewer bytes, R@P>=0.90 = 0.778. For top-1 the same 95% rule gives 239 B (20x).
* **The ring-key gate adds only a modest saving on top of quantisation.** Against single-stage 2-bit (300 B), the 50% gate gives 239 B at the same R@P>=0.90 (0.804 vs 0.810) but loses top-1 (0.875 vs 0.912). The gate is weak because the ring key alone ranks well (top-1 0.87) but separates true from false badly (R@P>=0.90 only 0.40), so the gate cannot tell which queries to skip. A gate "any receiver wants it" also requests more keyframes than the nominal percentage (a 50% gate requests 73%).
* **Ceiling.** Recall at P>=0.90 tops out near 0.80 and top-1 near 0.91 at every precision of the descriptor. That is the ScanContext limit on this data, not a bandwidth effect.

## 4. Caveats

* Descriptor payload only: message headers, keyframe ids and poses are not counted (tens of bytes per message), which matters at 175 B.
* The quantiser range is the 99.9th percentile of the data; a deployment needs a fixed constant (check that it holds on other data).
* One dataset, one environment (outdoor, 3 robots), GPS truth at 10 m, no confidence intervals yet.
* Place recognition only. Whether the accepted closures and the final ATE are unchanged needs the back end run with the quantised descriptor.
* Total bytes: the descriptor is only one of three costs (descriptors, verification point clouds, pose-graph messages). Until the breakdown is measured, "27x on descriptors" must not be read as "27x on total traffic".

## 5. What it supports for the novelty claim

Supported: a measured error-against-bytes curve for the lidar front end, showing the descriptor can be cut 16x to 27x at about the same recall on GRACO, which neither baseline reports (check this against the Swarm-SLAM and DiSCo-SLAM papers before stating it). Not supported: a new algorithm; quantisation and ring keys are standard, so the claim is the measured operating curve and its use under a hard byte cap.

## 6. Next steps

1. Measure the byte breakdown (descriptor vs verification clouds vs graph messages) in a live run.
2. Run the back end at three operating points (float32 4,800 B; 2-bit 300 B; two stage 175 B) and report ATE and the injected-false-closure effect.
3. Add bootstrap intervals and a 5 m radius; repeat on a second dataset (S3E) to answer the dataset-specific question.
