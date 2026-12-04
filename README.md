# Multi-robot mapping under a bandwidth budget

Mobile Robotics project (Manjunath D, Prudhvi T, Yash Mani Prakash). We measure what Swarm-SLAM sends between robots, then test changes to its front end and back end that send and solve less, or protect the map from wrong closures.

Swarm-SLAM is the running baseline. From DiSCo-SLAM we re-implemented its PCM filter and first (transform-graph) stage; we report no DiSCo-SLAM measurements of our own. maplab 2.0, Kimera-Multi and LAMP 2.0 are related work only. Kimera-RPGO is used only as a comparison solver in section 4.2.

This README shows how to reproduce each result. The project report and the detailed project documentation (PDF) are in `documentation/`; the dated working notes are in `docs/` (some early numbers in them were later corrected; the report and this README are authoritative). Step-by-step commands for the newest experiments are also in [REPRODUCE.md](REPRODUCE.md). Items marked **GAP-n** still need a script or confirmation (list in section 10). The project is classical SLAM with no model training, so there are no Weights & Biases or Hugging Face projects.

## 1. Layout

| Folder | Content |
|---|---|
| `code/frontend_run/` | Descriptor, cloud-payload and fusion studies; `feats/*.npz` (extracted descriptors); result CSVs |
| `code/backend_run/` | Back-end experiments on saved pose graphs; `data/` (GRACO, KITTI snapshots); `results/`; hard tests and solver comparison |
| `code/rpgo/` | `RpgoDriver.cpp`, the command-line driver for the Kimera-RPGO comparison |
| `code/live_test/` | Notes on the live ROS 2 experiments, first version of the patch |
| `code/swarm_slam_changes/` | Diffs against upstream, new headers, configs, launch files |
| `code/eval_and_run_configs/` | Visualisation scripts, RViz configs, bag metadata |
| `results/experiments/` | Live runs: `all_log.csv` and the last snapshot of each |
| `results/experiments_nov5_graco3/` | Baseline runs |
| `results/kitti_results/`, `results/admm_results/` | KITTI snapshot; offline ADMM prototype |
| `results/new_tests/` | Hard tests, solver comparison and equal-progress comparison (4 December 2026) |
| `logs/` | Live-run logs, gzipped |
| `docs/`, `documentation/`, `figures/` | Working notes, PDF reports, figures |
| `wandb_upload.py` | Optional upload of saved results to Weights & Biases. No Weights & Biases logs exist. |
| `run_admm.sh` | Re-runs the offline ADMM prototype on the bundled snapshots (section 4.1) |

## 2. Setup

**Offline (sections 3 to 5): no ROS needed.**

```bash
pip install gtsam numpy scipy networkx matplotlib scikit-learn
```

All commands start from the repository root. Results in `code/backend_run/results/` and the other output folders are overwritten when you rerun.

**Live runs and bag-based scripts (sections 6 and 7):** Ubuntu 22.04, ROS 2 Humble, GTSAM 4.1.1 from source, TEASER++, the Swarm-SLAM workspace, torch for CosPlace.

| Project | Commit |
|---|---|
| MISTLab/Swarm-SLAM | af17c4b |
| lajoiepy/cslam | fccf887 |
| lajoiepy/cslam_experiments | 0b5fc6c |
| lajoiepy/cslam_interfaces | 0e6bb91 |
| lajoiepy/cslam_visualization | 7f43b32 |
| borglab/gtsam | 4.1.1 (69a3a7519) |
| MIT-SPARK/TEASER-plusplus | 52a9c52 |

**Data (not in the repository):** [GRACO](https://sites.google.com/view/graco-dataset) ground sequences 01, 04, 05 as `Graco-0`, `Graco-1`, `Graco-2`; KITTI 08 as the two-robot ROS 2 bag `kitti08_2` (topics `jackal0/...` and `jackal1/...`, 2,601 and 2,576 scans, 270 s; a ROS 1 `kitti08_2.bag` sits next to it). The robots were already separate in the bag; its origin (presumably the DiSCo-SLAM example data) is to be confirmed (**GAP-1**). ROS bags, build folders, model weights and point-cloud files are also excluded. Set the data paths in `code/backend_run/paths.py` and at the top of the front-end scripts.

**Checked** means the command was rerun from this repository's files on a clean Linux machine (Python 3.13, pip GTSAM, no ROS) and matched the quoted numbers. **Not rechecked** means the numbers come from our notes and saved outputs.

## 3. Baseline accuracy

| Result | GRACO (3 robots) | KITTI 08 (2 robots) | Status |
|---|---|---|---|
| Joint ATE, robots not merged | 139.1 m | 229.6 m | Checked |
| Joint ATE, Swarm-SLAM merged | 20.5 m | 11.4 m | Checked |
| Inter-robot closures | 39 | 4 | Checked |
| Closures within 3 m of GPS, horizontal | 39 of 39 (largest rounds to 3.0 m) | 3 of 4 | Checked |
| Closures within 3 m of GPS, 3D | 33 of 39 | 1 of 4 | Checked |

Always state which distance (horizontal or 3D) a closure-precision figure uses. GPS is the reference, and on the GRACO live runs the error against GPS has a floor of about 19.6 m. Small false closures therefore cannot be seen in ATE alone, so the hard tests (section 4.2) also report how many false closures were kept and how many real ones were dropped.

```bash
cd code/backend_run
python3 - <<'PY'
import numpy as np
from harness import *; from paths import K, G
for name, snap in (('graco', G), ('kitti', K)):
    ds = Dataset(name, snap)
    unmerged = ds.joint_ate({v: ds.init[v] for v in ds.init})[0]
    merged = ds.joint_ate({v: P(ds.opt[v]) for v in ds.opt})[0]
    d = np.array([np.array(ds.gps[a]) - np.array(ds.gps[b]) for a, b, _ in ds.inter if a in ds.gps and b in ds.gps])
    h, f = np.linalg.norm(d[:, :2], axis=1), np.linalg.norm(d, axis=1)
    print(name, 'unmerged %.1f merged %.1f closures %d  <3m horizontal %d (max %.2f)  <3m 3D %d'
          % (unmerged, merged, len(f), (h.round(1) <= 3).sum(), h.max(), (f < 3).sum()))
PY
```

**GAP-2:** scripts for per-robot ATE (2.1 / 3.9 / 10.8 m), route overlap and closure coverage tables, and the inter-robot point-cloud consistency table. `eval_and_run_configs/eval/gps_overlap*.py` need the bags and have hard-coded paths.

**One false closure, 60 trials, and closure-count sweep** (bundled GRACO snapshot, no ROS):
```bash
cd code/backend_run
python3 false_closure_tests.py one 60 2>&1 | grep -v setMax | tee ../../results/new_tests/false_closure_one_out.txt      # about 8 minutes
python3 false_closure_tests.py count 12 gnc 2>&1 | grep -v setMax | tee ../../results/new_tests/false_closure_count_out.txt   # about 5 minutes
```
Checked (first command): the wrong closure is 62 to 340 m away; Levenberg-Marquardt gives a mean joint ATE of 93.7 m; GNC gives 21.7 m and down-weights the wrong closure in 60 of 60 trials, but also 5 or 6 of the 6 real closures that are not protected (those more than 3 m from GPS in 3D). In this test, odometry, intra-robot loops and real closures within 3 m of GPS are known inliers, which the real back end does not do (section 4.1). The sweep (second command, not yet rerun on our machine) gave 15.9 to 25.7 m from 6 closures on (19.1 m with all 39), while draws with 2 to 4 closures often left a robot unconnected and reached 43 m.

## 4. Back end, offline

### 4.1 Starts, filters, schedule and merge rule

```bash
cd code/backend_run
./check.sh                 # expect joint ATE about 11.5 (KITTI) and 19.0 (GRACO)
python3 baselines.py       # LM and GNC baselines
```
Status: checked.

**Merge rule** (bad first merge = joint ATE above 30 m). Checked, table matched exactly; about 3 minutes.
```bash
python3 merge_state.py 30 0,5,10,20
```

| Wrong closures | Naive | K=2 | K=3 | K=4 |
|---|---|---|---|---|
| 0 | 0% | 0% | 0% | 0% |
| 5 | 93% | 27% | 3% | 0% |
| 10 | 97% | 67% | 10% | 0% |
| 20 | 100% | 90% | 47% | 10% |

**Phases 1 to 4** (warm start, filters, two-tier schedule, real solver settings). Not rechecked, apart from `phase1a.py`, which runs. Run from `results/`, because the scripts write to the current folder. Trial counts below are the ones in `docs/Backend-Novelty-Documentation.md`.
```bash
cd results
python3 ../phase1a.py
python3 ../phase1b.py kitti 15 1,2,4   && python3 ../phase1b.py graco 15 5,10,20     # starts under injected closures
python3 ../phase2.py  kitti 15 1,2,4   && python3 ../phase2.py  graco 15 5,10,20     # filter precision / recall
python3 ../phase2b.py kitti 15 1,2,4   && python3 ../phase2b.py graco 15 5,10,20     # filter then GNC (known inliers)
python3 ../phase3.py 3 10                                                            # two-tier schedule
P3_REAL=1 python3 ../phase3.py 1 10                                                  # two-tier, real GNC settings
python3 ../phase4.py  kitti 10 0,1,2,4 && python3 ../phase4.py  graco 10 0,5,10,20   # starts, real GNC settings
python3 ../phase4c.py kitti 8 1,2,4    && python3 ../phase4c.py graco 8 5,10,20      # filters, real GNC settings
cd .. && ./summarize.sh
```
`./run_all.sh quick` runs a reduced version (a few tens of minutes). It does not run `phase2b.py`, so the Phase 2b part of `summarize.sh` needs the commands above.

**Order dependence of the filter.** The PCM residual `r(i,j)` is asymmetric: swapping the two closures changes its value. The fix treats a pair as consistent if the smaller of `r(i,j)` and `r(j,i)` is below the threshold. It is the `sym=True` option of `pcm_filter` in `filters.py` (default `False`, so phases 1 to 4 reproduce as before), of `pcm()` in `hard_tests.py`, and of `closure_filter.h` in `code/swarm_slam_changes/cslam_untracked/include/cslam/back_end/`. The live runs C, F, G and K2 (section 6.4) used the earlier, order-dependent filter.
```bash
cd code/backend_run
python3 order_test.py 12 20 2>&1 | grep -v setMax | tee ../../results/new_tests/order_test_out.txt      # about 2 minutes
```
Checked: 57 of 363 closure pairs change verdict when the order is swapped. Over 12 random orderings of the 39 real closures (threshold 20), joint ATE with no filter is 20.5 m; with the original filter it is 43.9 to 44.0 m in 7 of 12 orderings and 19.3 to 19.7 m in the others; with the symmetric filter it is 19.2 to 19.3 m in all 12.

**Merge rule with the symmetric filter** at thresholds 5, 20 and 100 (about 12 minutes; writes `results/merge_grid_out.txt`):
```bash
./merge_grid.sh 30 0,5,10,20
```
Checked. Share of 30 trials whose first merge has joint ATE above 30 m, threshold 20 (original filter in brackets):

| Wrong closures | K=2 | K=3 | K=4 |
|---|---|---|---|
| 5 | 27% (27%) | 7% (3%) | 0% (0%) |
| 10 | 67% (67%) | 13% (10%) | 0% (0%) |
| 20 | 93% (90%) | 50% (47%) | 10% (10%) |

At threshold 5, K=3 and K=4 gave no bad first merge up to 20 wrong closures; at threshold 100 the rule fails (K=4: 40% and 87% bad with 10 and 20 wrong closures). Threshold 5 was also the least robust against exactly consistent wrong closures (section 4.2).

**ADMM prototype** (`results/admm_results/results/`): not converged on GRACO (40 m RMS from the central solve after 800 iterations; KITTI 4 m after 60). Re-run from the repository root (about 5 minutes):
```bash
./run_admm.sh 2>&1 | tee results/new_tests/admm_rerun_out.txt
```
Checked: KITTI (rho 1, 60 iterations) 4.00 m RMS from the central solve and 23,040 B of separator messages; GRACO (rho 10, 800 iterations) 40.3 m and 2,841,600 B.

### 4.2 Hard tests of the closure filter and solver comparison (4 December 2026)

These tests use the last snapshot of live run E (`results/experiments/02-12-2026_11-38-59_experiment_robot_0/02-12-2026_12-06-03`: 2 robots, 90 real inter-robot closures). Fake closures are injected in five forms:

| Scenario | Fake closure |
|---|---|
| `random` | to a keyframe 30 to 300 away |
| `near` | to a keyframe 5 to 30 away |
| `nearfix` | as `near`, with one fixed shift per robot pair |
| `agree`, `agree40` | the real measurement composed with a fixed offset (15 m, 20° and 40 m); these are not exactly consistent with each other |
| `agreeT` | exactly consistent fakes: one false inter-robot transform (30° yaw, 40 m, 10 m) applied to every pair |

Methods compared: stock Swarm-SLAM (raw start, GNC without known inliers), the old (asymmetric) and the symmetric PCM filter with threshold 20 followed by the same GNC, and, for the solver comparison, Kimera-RPGO.

```bash
cd code/backend_run
SNAP=../../results/experiments/02-12-2026_11-38-59_experiment_robot_0/02-12-2026_12-06-03
python3 hard_tests.py $SNAP 6 10,40,100,200                  # k = number of fakes; writes hard_tests_out.json
python3 hard_tests.py $SNAP 6 150 agreeT                     # exactly consistent fakes
HT_EPS=5   python3 hard_tests.py $SNAP 6 150 agreeT          # threshold sweep: 5, 20, 100
HT_EPS=100 python3 hard_tests.py $SNAP 6 150 agreeT
NO_RPGO=1 python3 rpgo_compare.py $SNAP 6 60,150             # four-solver comparison without the Kimera-RPGO binary
python3 progress_curve.py ../../results/experiments 20,30,42,60   # live runs at equal closure counts
```
For the Kimera-RPGO runs, build `code/rpgo/RpgoDriver.cpp` against Kimera-RPGO and set `RPGO_BIN` and `RPGO_LD` (see [REPRODUCE.md](REPRODUCE.md)). Outputs are in `results/new_tests/`.

Findings, as measured:
- Against random, near-miss and non-consistent agreeing fakes, the symmetric filter keeps the error within about 2 m of the clean solution, against 75 to 840 m for stock GNC.
- It keeps real closures that the old filter dropped.
- It fails when exactly consistent fakes outnumber the real closures. With 150 consistent fakes against 90 real closures, 3 of 6 draws failed at thresholds 20 and 100 and 6 of 6 at threshold 5. In the failed draws the filter kept 91 to 94 fakes, dropped all 90 real closures, and the error was 165.3 m. Stock GNC was also bad in all 6 draws.
- At equal numbers of closures, the live runs that used the filter are not worse than the baseline runs.
- Kimera-RPGO: GNC-only failed on every run in our driver and PCM alone kept all random fakes. We judge these integration problems, so we report no Kimera-RPGO result and make no claim about how our filter compares with it.
- The threshold sweep covers one snapshot and 6 repeats; why 3 of 6 draws hold is not explained.

## 5. Front end, offline

```bash
cd code/frontend_run
```

**Descriptor bytes against recall** (checked at 10 m and 5 m):
```bash
python3 bandwidth_study.py --feat feats --boot 200 --out bw_ci               # 10 m truth
python3 bandwidth_study.py --feat feats --boot 200 --radius 5 --out bw_ci5   # 5 m truth
```

| Configuration | Bytes / keyframe | Recall at precision 0.90 (10 m) |
|---|---|---|
| float32 | 4,800 | 0.798 |
| 2-bit | 300 | 0.810 |
| two stage, 2-bit, gate 50% | 239 | 0.804 |
| two stage, 2-bit, gate 30% | 175 | 0.778 |

These recalls choose the best threshold separately for each configuration. At the fixed stock threshold of 0.80, 2-bit recall falls from 0.584 to 0.330; a threshold of about 0.761 restores the candidate count (fitted on the same data). Fixed-threshold and ring-key top-k analyses (checked):
```bash
python3 fixed_threshold.py --feat feats --out fixed_threshold_rkq --rk-from-quantised 2>&1 | tee ../../results/new_tests/fixed_threshold_rkq_out.txt
python3 fixed_threshold.py --feat feats --out fixed_threshold 2>&1 | tee ../../results/new_tests/fixed_threshold_out.txt
```
With the query ring key taken from the received 2-bit descriptor (`--rk-from-quantised`, as a receiver would): recall at 0.80 is 0.584 (float32, 713 candidates) against 0.330 (2-bit, 402); a 2-bit threshold of 0.761 restores 713 candidates, 93% of them the same, precision 1.00; with ring-key top-k from 1 to 50 the float32 candidate count goes from 478 to 726 (713 at the stock value 10). Taking the ring key from the full-precision descriptor instead gives 0.368 (449 candidates) and a threshold of 0.767 (96% overlap).

**Camera fusion** (checked at 10 m and 5 m; no gain):
```bash
python3 fusion_analyze.py --feat feats --radius 10 --out results10
python3 fusion_analyze.py --feat feats --radius 5  --out results5
```
Average precision at 10 m: lidar 0.855, camera 0.192, logistic fusion 0.850 (0.849 on our recheck); at 5 m: lidar 0.914, logistic fusion 0.910.

**Does similarity predict registration success** (checked):
```bash
python3 success_predictor.py payload_pos/pairs_stock.csv
```

**Similarity cut-off before sending clouds** (checked):
```bash
python3 cap_experiment.py payload_cap/pairs_stock.csv
python3 - <<'PY'
import csv
r = [x for x in csv.DictReader(open('payload_cap/pairs_stock.csv')) if x['s_lidar'] and float(x['s_lidar']) >= 0.80]
mb = sum(float(x['bytes']) for x in r); ok = sum(int(x['ok']) for x in r)
for t in (0.80, 0.82, 0.84):
    s = [x for x in r if float(x['s_lidar']) >= t]
    print(t, 'bytes saved %.0f%%' % (100 - 100 * sum(float(x['bytes']) for x in s) / mb),
          'successes kept %.0f%%' % (100 * sum(int(x['ok']) for x in s) / ok))
PY
```
Stock Swarm-SLAM already drops candidates below 0.80 (`graco_lidar.yaml` sets `similarity_threshold` to 0.8; the generic `example.yaml` uses 0.1). Quote savings against that baseline (second command), not against all 300 pairs (first command):

| Cut-off | Cloud bytes saved over stock | Successful closures kept |
|---|---|---|
| 0.80 (stock) | 0% | 100% |
| 0.82 | 20% | 85% |
| 0.84 | 41% | 66% |

Only true pairs were available, so false-accept rates are not measured. Combined with the 2-bit descriptor, the estimated reduction in total logged bytes is 1.9x from the descriptor change alone and 2.3x with the 0.82 cut-off. These are estimates from replayed pairs, not a measured end-to-end run.

**Logged bytes** (the log undercounts verification clouds):
```bash
python3 byte_breakdown.py ../../results/kitti_results/results/28-11-2026_11-36-05_experiment_robot_0/28-11-2026_11-54-10
```
The GRACO figure of 13,284,600 B comes from:
```bash
python3 byte_breakdown.py ../../results/experiments_nov5_graco3/05-11-2026_19-46-36_experiment_robot_0/last_snapshot_05-11-2026_19-59-28
```

## 6. Live runs in ROS 2

### 6.1 Build

```bash
# inside the Swarm-SLAM workspace, with the commits from section 2
REPO=/path/to/mutlirobot_slam/code/swarm_slam_changes
cd src/cslam
git apply $REPO/cslam_local_changes.diff
cp -r $REPO/cslam_untracked/include/. include/
cd ../cslam_experiments
git apply $REPO/cslam_experiments_local_changes.diff
cp -r $REPO/cslam_experiments_untracked/. .
cd ../.. && colcon build
```
Both diffs were checked to apply to the listed commits. The build itself was not rechecked. `cslam_local_changes.diff` already contains `live_test/cslam_experiment.patch` plus the v2 patch, so do not apply those as well.

Put the GRACO bags at `share/cslam_experiments/data/Graco_Ground/Graco-{0,1,2}`. The config diff turns on logs, GPS recording and keyframe timestamps.

### 6.2 Switches (environment variables, all off by default)

| Variable | Effect |
|---|---|
| `CSLAM_INJECT=N` | robot 0 adds N wrong inter-robot closures |
| `CSLAM_FILTER=1`, `CSLAM_FILTER_EPS=20` | max-clique consistency filter before each solve |
| `CSLAM_SKIP_IDLE=1`, `CSLAM_SKIP_IDLE_MAX_S=30` | skip a solve when the graph is unchanged |

### 6.3 Run commands

Source the workspace (`source env.sh`), export the switches of section 6.2, then launch. The GRACO launch file staggers the robots by `robot_delay_s` (default 400 s; runs A to F used 60 s; run G and the symmetric-filter repeats C-sym and F-sym used the default). The two KITTI robots come from one bag and start together.
```bash
# GRACO, three robots, 60 s apart
ros2 launch cslam_experiments graco_lidar.launch.py robot_delay_s:=60 2>&1 | tee runA.log
# GRACO with 10 wrong closures and the filter (run C); add CSLAM_SKIP_IDLE=1 for run F
CSLAM_INJECT=10 CSLAM_FILTER=1 CSLAM_FILTER_EPS=20 ros2 launch cslam_experiments graco_lidar.launch.py robot_delay_s:=60 2>&1 | tee runC.log
# KITTI 08, two robots (bag default: 'Kitti Datasets/kitti08_2'; override with bag_file:=...)
ros2 launch cslam_experiments kitti08_lidar.launch.py 2>&1 | tee runK1.log
CSLAM_INJECT=2 CSLAM_FILTER=1 CSLAM_FILTER_EPS=20 CSLAM_SKIP_IDLE=1 CSLAM_SKIP_IDLE_MAX_S=30 ros2 launch cslam_experiments kitti08_lidar.launch.py 2>&1 | tee runK2.log
```
Variables left exported in a shell stay active for later launches (run G inherited them).

### 6.4 Score the saved runs (checked, no ROS needed)

```bash
cd code/backend_run
python3 eval_run.py ../../results/experiments/<folder>_experiment_robot_0
```

| Run | Folder | Settings | Closures | Joint ATE (m) | Idle solves/min |
|---|---|---|---|---|---|
| A | `02-12-2026_02-59-35` | GRACO stock | 87 | 19.44 | 6.0 |
| E | `02-12-2026_11-38-59` | GRACO stock, repeat | 90 | 19.60 | 6.0 |
| B2 | `02-12-2026_08-29-26` | 10 wrong | 95 | 59.30 | 2.4 |
| C | `02-12-2026_08-52-27` | 10 wrong + filter | 74 | 19.51 | 6.0 |
| D | `02-12-2026_09-15-37` | skip idle | 83 | 22.88 | 1.5 |
| F | `02-12-2026_12-09-17` | 10 wrong + filter + skip | 75 | 18.99 | 1.9 |
| K1 | `02-12-2026_14-45-25` | KITTI stock | 2 | 12.96 | no idle phase |
| K-B | `02-12-2026_14-57-14` | KITTI, 2 wrong | 5 | 120.97 | 1.5 |
| K2 | `03-12-2026_11-03-15` | KITTI, 2 wrong + filter + skip | 3 | 13.54 | 1.9 |
| C-sym | `04-12-2026_13-40-26` | 10 wrong + symmetric filter (400 s offset, 26 min) | 43 | 22.23 | not computed |
| F-sym | `04-12-2026_14-06-57` | 10 wrong + symmetric filter + skip (400 s offset, 26 min) | 42 | 19.51 | not computed |
| K2-sym | `04-12-2026_13-13-52` | KITTI, 2 wrong + symmetric filter + skip | 7 | 17.54 | not computed |

C, F and K2 used the order-dependent filter. C-sym, F-sym and K2-sym repeat them with the symmetric filter (injected closures kept: 0 of 10, 0 of 10, 0 of 2), but C-sym and F-sym used the default 400 s robot offset and all three were stopped after 26 minutes, so they ended with fewer closures. Compare runs at equal closure counts (`progress_curve.py`, run from the folder that holds the full snapshot sequences). At 42 closures on GRACO: stock 19.6 to 19.7 m, unfiltered with 10 wrong closures 56.5 m, original filter 23.0 and 19.0 m (C, F), symmetric filter 22.2 and 19.5 m (C-sym, F-sym). Each configuration ran once, except the GRACO baseline. Whole-run solver time depends on run length, so compare only idle-solve rates.

Two runs are in the repository but in no table. `02-12-2026_03-39-33` (run B) was the first injection run and was discarded: all 10 wrong closures joined the robot 1 to robot 2 pair, which never entered the evaluated graph (ATE 18.9 m), so the injection code was corrected and the run repeated as B2. `03-12-2026_13-29-37` (log `runG_frontend`) was made to record keyframe timestamps for the front-end study; it ran with the switches still exported from the preceding KITTI run (filter threshold 20, skip idle, 2 injected closures, order-dependent filter), a 400 s robot offset, 63 closures and ATE 22.6 m.

Idle-solve rate, from the repository's `all_log.csv` files (`idle_stats.py` expects the raw run folders instead):
```bash
cd results/experiments
python3 - *_robot_0/all_log.csv <<'PY'
import csv, sys, datetime
for path in sys.argv[1:]:
    snaps = {}
    for r in csv.reader(open(path)):
        if len(r) == 3 and r[0] != 'snapshot':
            snaps.setdefault(r[0], {})[r[1]] = r[2]
    rows = sorted((datetime.datetime.strptime(k, '%d-%m-%Y_%H-%M-%S'), (v.get('nb_vertices'), v.get('nb_edges'))) for k, v in snaps.items())
    changed = max((rows[i][0] for i in range(1, len(rows)) if rows[i][1] != rows[i-1][1]), default=rows[0][0])
    idle = sum(t > changed for t, _ in rows); minutes = (rows[-1][0] - changed).total_seconds() / 60
    print(path.split('/')[0][:19], 'idle solves/min %.1f' % (idle / minutes) if minutes else 'no idle phase')
PY
```

The GRACO and KITTI configs start a solve every 10,000 ms (500 ms is only `example.yaml`). `graco_lidar.yaml` also sets `registration_min_inliers` to 60.

## 7. Steps that need the bags

Run on a machine with ROS 2, cslam and torch. Not rechecked.

```bash
cd code/frontend_run
python3 fusion_extract.py --bag <bag> --list

# for each robot r = 0, 1, 2
python3 fusion_extract.py --bag <Graco-r> --robot r --lidar /velodyne/points \
    --image /camera_left/image_raw --gps /gnss/gps --keyframes kf/pose_timestamps<r>.csv --out feats

# robot 1 had no keyframe timestamps, so they were generated from GPS spacing
python3 make_keyframes.py --bag <Graco-1> --lidar /velodyne/points --gps /gnss/gps --dist 0.5 --out kf/pose_timestamps1.csv

# size of the verification clouds (0.5 m voxel: 73,332 B median, 100 scans of robot 0)
python3 cloud_size.py --bag <Graco-0> --lidar /velodyne/points --npz feats/robot0.npz --n 100

# registration under compressed or noisy clouds, and the pair lists used in section 5 (flags as run)
D=/path/to/datasets/Graco_Ground
BAGS="0=$D/Graco-0,1=$D/Graco-1,2=$D/Graco-2"
COMMON="--feat feats --cand results10/candidates.csv --bags $BAGS --lidar /velodyne/points"
python3 -u verify_payload_study.py $COMMON --n 40  --out payload_results --registrations 177 --keyframes 2672
python3 -u verify_payload_study.py $COMMON --n 40  --diag --voxels 0.5 --out payload_diag
python3 -u verify_payload_study.py $COMMON --n 40  --q 0.02 --voxels 0.5 --out payload_q02
python3 -u verify_payload_study.py $COMMON --n 40  --q 0.05 --voxels 0.5 --out payload_q05
python3 -u verify_payload_study.py $COMMON --n 150 --pos-m 10 --voxels 0.5 --out payload_pos
python3 -u verify_payload_study.py $COMMON --n 300 --pos-m 10 --neg-m 10 --voxels 0.5 --out payload_cap
```
The defaults are `--pos-m 5` and `--neg-m 30`. The CosPlace weights are `Swarm-SLAM/install/cslam/share/cslam/models/resnet18_64.pth`.

Visualisation scripts are in `code/eval_and_run_configs/eval/`. Several have hard-coded `/media/...` paths. `frontend_run/test_sc_fast.py` also has a hard-coded path to a cslam checkout.

## 8. Summary of results

| Result | Value | Evidence |
|---|---|---|
| Swarm-SLAM joint ATE, GRACO (3 robots) | 139.1 m unmerged, 20.5 m merged | Section 3 |
| Swarm-SLAM joint ATE, KITTI 08 | 229.6 m unmerged, 11.4 m merged | Section 3 |
| Live, 10 wrong closures on GRACO, then max-clique filter | 59.3 m, then 19.5 m (clean run 19.4 m) | Section 6.4, one run each, order-dependent filter |
| Live, 2 wrong closures on KITTI, then filter | 121.0 m, then 13.5 m (clean run 13.0 m) | Section 6.4, one run each, order-dependent filter |
| Live, symmetric filter (C-sym, F-sym, K2-sym) | 0 of 10, 0 of 10 and 0 of 2 injected closures kept; at 42 closures on GRACO 22.2 m and 19.5 m against 56.5 m unfiltered with 10 wrong closures | Section 6.4, one run each, different robot offsets and 26-minute cutoff |
| Idle re-solves per minute with skip-idle | 6.0, then 1.5 to 1.9 | Section 6.4 |
| One false closure, 60 trials | LM 93.7 m mean; GNC 21.7 m, wrong closure zero-weighted in 60 of 60 | Section 3 |
| Hard tests, symmetric filter against non-consistent fakes | error within about 2 m of clean, against 75 to 840 m for stock GNC | Section 4.2 |
| Hard tests, consistent fakes outnumbering real closures | filter fails (3 of 6 draws at threshold 20 and 100; 6 of 6 at threshold 5) | Section 4.2 |
| 2-bit ScanContext (300 B instead of 4,800 B) | recall at precision 0.90 not lower (0.810 against 0.798); at the fixed stock threshold 0.80, recall falls from 0.584 to 0.330 | Section 5 |
| Camera fusion with lidar | no gain (AP 0.850 against 0.855) | Section 5 |
| Cloud compression for verification | breaks registration (53% to 15% success) | Section 7 |
| Similarity cut-off 0.82 before sending clouds | 20% fewer cloud bytes, 85% of successful closures kept, against the stock 0.80 cut-off | Section 5 |
| Estimated reduction in total logged bytes | 1.9x (descriptor change alone), 2.3x (with the 0.82 cut-off); estimates, true pairs only | Section 5 |

## 9. Figures

Figures are in `figures/`.

| File | Shows |
|---|---|
| `eval__single_robot.png`, `eval__two_robots.png` | Estimated trajectories against GPS, one and two robots |
| `eval__gps_overlap.png`, `eval__gps_overlap2.png` | Route overlap between robots |
| `frontend_run__bw_ci__bandwidth_curve.png`, `frontend_run__bw_ci5__bandwidth_curve.png`, `frontend_run__bw_bandwidth_curve.png` | Descriptor bytes against recall (10 m truth, 5 m truth, earlier version) |
| `frontend_run__results10__pr_curves.png`, `frontend_run__results5__pr_curves.png` | Precision-recall curves for lidar, camera and fusion (10 m and 5 m truth) |
| `slides__three_robots_merged.png`, `slides__pointcloud_test_merged.png`, `slides__pointcloud_test_before_after.png` | Merged three-robot map and point-cloud map before and after merging |

## 10. Known limits and open items

- One main dataset (GRACO); KITTI has only 4 closures offline; the wheelchair two-session run produced no accepted closure.
- The symmetric-filter live repeats used different robot offsets (400 s) and were stopped after 26 minutes; they are compared at equal closure counts only.
- GPS is the reference and is accurate to metres.
- Payload and cut-off studies use true pairs only, so false-accept rates are not measured.
- No end-to-end byte-capped run, so there is no measured total traffic reduction.
- Descriptor byte counts exclude message headers and poses.
- GRACO live results mostly cover two robots: robot 1 reached robot 0's optimised graph in 1 of 161 snapshots.
- The hard tests use one snapshot and 6 repeats; the closure filter does not protect against consistent false closures that outnumber the real ones.
- DiSCo-SLAM was not run; only the PCM filter and Stage 1 were re-implemented. No comparison with Kimera-RPGO is claimed.

| Open item | What is needed |
|---|---|
| GAP-1 | Confirm the origin of the two-robot bag `kitti08_2` |
| GAP-2 | Per-robot ATE, route overlap, closure coverage (computable from the snapshots) and the point-cloud consistency table (needs the bags) |
| Closure-count sweep | Run `false_closure_tests.py count 12 gnc` on our machine and save the output |
| Live repeats | Repeat C-sym and F-sym with `robot_delay_s:=60` and no cutoff, so they compare like for like with C and F; compute their idle-solve rates |
| Other | Items listed under "Not done" in the report's future-work section |

Closed since the previous version: the symmetric filter in Python and C++ (`filters.py`, `closure_filter.h`), the order-dependence test, the merge-rule grid, the ADMM run commands, the fixed-threshold and ring-key analyses, the byte-breakdown folder, the live launch commands, runs B and G, and the payload-study flags and checkpoint path.
