# Multi-robot mapping under a bandwidth budget

Semester Mobile Robotics project (Manjunath D, Prudhvi T, Yash Mani Prakash). We measure what Swarm-SLAM sends between robots, then change the front end and the back end to send and solve less without hurting the map. Baselines: Swarm-SLAM and DiSCo-SLAM. Related work only: maplab 2.0, Kimera-Multi, LAMP 2.0.

Start with `documentation/` (project report, detailed documentation, slide deck as PDF) and `docs/` (the per-experiment notes with limits).

## Pipeline in one paragraph
Front end: detect candidate loop closures with ScanContext, select which to verify, verify by sending a voxel point cloud and registering with TEASER++ then ICP. Back end: filter closures (max-clique consistency), solve the pose graph with GTSAM GNC, re-solve only when the graph changed, and merge maps only after K mutually consistent closures. Our changes to Swarm-SLAM are patches in `code/swarm_slam_changes/`.

## Headline results
| Result | Number |
|---|---|
| Swarm-SLAM joint ATE, GRACO (3 robots) | 139.1 to 20.5 m |
| Swarm-SLAM joint ATE, KITTI 08 | 229.6 to 11.4 m |
| Live: 10 wrong closures on GRACO, then max-clique filter | 59.3 to 19.5 m (clean 19.4 m) |
| Live: 2 wrong closures on KITTI, then filter | 121.0 to 13.5 m (clean 13.0 m) |
| Idle re-solves per minute with skip-idle | 6.0 to 1.5-1.9 |
| 2-bit ScanContext (300 B instead of 4,800 B) | no detectable recall loss |
| Camera fusion with lidar | no gain (AP 0.850 against 0.855) |
| Cloud compression for verification | breaks registration (53% to 15%) |
| Similarity cut-off 0.78 | 26% fewer cloud bytes, 95% of true closures kept |
| Estimated total traffic reduction | about 2.5x (extrapolation, true pairs only) |

## Repository layout
| Folder | Content |
|---|---|
| `code/frontend_run/` | Front-end experiments: descriptor bandwidth, payload study, fusion. Includes `feats/*.npz` (extracted descriptors) and result CSVs and curves. |
| `code/backend_run/` | Back-end experiments on saved Swarm-SLAM pose graphs (phases 0-4, merge rule). `data/` has the bundled GRACO and KITTI snapshots, `results/` the outputs. |
| `code/live_test/` | The live-run patch (closure filter, skip-idle, injection), its notes and the scorer. |
| `code/swarm_slam_changes/` | Our changes to `cslam` and `cslam_experiments` as diffs, plus helper scripts. |
| `code/eval_and_run_configs/` | Visualisation and evaluation scripts, run configs. |
| `results/experiments*/` | Live-run outputs: per experiment `all_log.csv` (log of every snapshot) and the last snapshot in full. |
| `results/kitti_results, admm_results, new_tests` | Earlier result sets. |
| `figures/` | Graphs and map renders. |
| `logs/` | Raw run logs, gzipped. |
| `documentation/`, `docs/` | PDF reports and markdown notes. |

## Figures
**eval__gps_overlap.png**

![eval__gps_overlap.png](figures/eval__gps_overlap.png)

**eval__gps_overlap2.png**

![eval__gps_overlap2.png](figures/eval__gps_overlap2.png)

**eval__single_robot.png**

![eval__single_robot.png](figures/eval__single_robot.png)

**eval__two_robots.png**

![eval__two_robots.png](figures/eval__two_robots.png)

**frontend_run__bw_bandwidth_curve.png**

![frontend_run__bw_bandwidth_curve.png](figures/frontend_run__bw_bandwidth_curve.png)

**frontend_run__bw_ci5__bandwidth_curve.png**

![frontend_run__bw_ci5__bandwidth_curve.png](figures/frontend_run__bw_ci5__bandwidth_curve.png)

**frontend_run__bw_ci__bandwidth_curve.png**

![frontend_run__bw_ci__bandwidth_curve.png](figures/frontend_run__bw_ci__bandwidth_curve.png)

**frontend_run__results10__pr_curves.png**

![frontend_run__results10__pr_curves.png](figures/frontend_run__results10__pr_curves.png)

**frontend_run__results5__pr_curves.png**

![frontend_run__results5__pr_curves.png](figures/frontend_run__results5__pr_curves.png)

**slides__pointcloud_test_before_after.png**

![slides__pointcloud_test_before_after.png](figures/slides__pointcloud_test_before_after.png)

**slides__pointcloud_test_merged.png**

![slides__pointcloud_test_merged.png](figures/slides__pointcloud_test_merged.png)

**slides__three_robots_merged.png**

![slides__three_robots_merged.png](figures/slides__three_robots_merged.png)

## What each script does
| File | What it does |
|---|---|
| `code/backend_run/DOCS.md` | notes |
| `code/backend_run/README.md` | notes |
| `code/backend_run/baselines.py` | Phase 0 baselines: chain start, centralised LM, centralised GNC. |
| `code/backend_run/check.sh` | shell script |
| `code/backend_run/common.py` | g2o and GPS parsing, Umeyama alignment. |
| `code/backend_run/eval_run.py` | Scores a live run (joint ATE against GPS). |
| `code/backend_run/filters.py` | PCM max-clique filter and robust Stage 1 consensus filter. |
| `code/backend_run/harness.py` | Back-end harness: loads a saved Swarm-SLAM run, GPS mapping, joint ATE, LM and GNC solvers. |
| `code/backend_run/idle_stats.py` | Counts idle re-solves per minute from live-run logs. |
| `code/backend_run/merge_state.py` | Merge rule replay: Disjoint/Weak/Strong states, K-closure gate against naive merge, with injected wrong closures. |
| `code/backend_run/paths.py` | Paths to the bundled snapshots used by the scripts. |
| `code/backend_run/phase1a.py` | Clean-data comparison of starts. |
| `code/backend_run/phase1b.py` | Stress test of starts with injected wrong closures. |
| `code/backend_run/phase2.py` | Filter precision and recall with injected wrong closures. |
| `code/backend_run/phase2b.py` | Filtered closures followed by GNC, scored against the clean solution and GPS. |
| `code/backend_run/phase3.py` | Two-tier update schedule replay (cheap transform solve plus occasional full solve). |
| `code/backend_run/phase4.py` | Starts re-tested under the real Swarm-SLAM GNC configuration. |
| `code/backend_run/phase4c.py` | Filters re-tested under the real GNC configuration. |
| `code/backend_run/results/RESULTS.md` | notes |
| `code/backend_run/run_all.sh` | Runs all back-end phases (quick mode available). |
| `code/backend_run/stage1.py` | Transform-graph starts (chain, last closure, Stage 1 LM, Stage 1 GNC). |
| `code/backend_run/sum2b.py` | Summary tables for phase 2b. |
| `code/backend_run/sum4.py` | Summary tables for phase 4. |
| `code/backend_run/sum4c.py` | Summary tables for phase 4c. |
| `code/backend_run/summarize.sh` | Prints summary tables from the outputs. |
| `code/eval_and_run_configs/eval/cloud_viz3.py` | Show the lidar point clouds, maps and trajectories of 3 robots together in RViz. |
| `code/eval_and_run_configs/eval/gps_overlap.py` | see source |
| `code/eval_and_run_configs/eval/gps_overlap2.py` | see source |
| `code/eval_and_run_configs/eval/kitti_viz.py` | Live multi-robot viewer helper for the Swarm-SLAM GRACO replays. |
| `code/eval_and_run_configs/eval/live_viz.py` | see source |
| `code/eval_and_run_configs/eval/make_rviz3.py` | Write an RViz2 config for the 3-robot viewer (cloud_viz3.py). Fixed Frame = viz. |
| `code/eval_and_run_configs/eval/merged_viz.py` | Show the MERGED result of a Swarm-SLAM run in RViz (all robots in one common frame). |
| `code/eval_and_run_configs/eval/multi_viz.py` | Live multi-robot viewer helper for the Swarm-SLAM GRACO replays. |
| `code/eval_and_run_configs/eval/patch_viz.py` | see source |
| `code/eval_and_run_configs/eval/plot_graph.py` | see source |
| `code/eval_and_run_configs/eval/pointcloud_map.py` | Merged lidar point-cloud map of a Swarm-SLAM run, for slides. |
| `code/eval_and_run_configs/eval/traj_path.py` | see source |
| `code/eval_and_run_configs/run_kitti/metadata.yaml` | config |
| `code/eval_and_run_configs/run_single_01/metadata.yaml` | config |
| `code/eval_and_run_configs/run_three/metadata.yaml` | config |
| `code/eval_and_run_configs/run_two_sessions/metadata.yaml` | config |
| `code/eval_and_run_configs/run_two_sessions_2/metadata.yaml` | config |
| `code/eval_and_run_configs/run_two_sessions_3/metadata.yaml` | config |
| `code/eval_and_run_configs/run_two_sessions_4/metadata.yaml` | config |
| `code/eval_and_run_configs/run_wheelchair/metadata.yaml` | config |
| `code/eval_and_run_configs/rviz/kitti_two_robots.rviz` | RViz config |
| `code/eval_and_run_configs/rviz/lidar_slam.rviz` | RViz config |
| `code/eval_and_run_configs/rviz/merged.rviz` | RViz config |
| `code/eval_and_run_configs/rviz/three_robots.rviz` | RViz config |
| `code/frontend_run/README.md` | notes |
| `code/frontend_run/bandwidth_study.py` | Descriptor bytes against place-recognition recall (quantisation, two-stage ring-key gate), with bootstrap intervals. |
| `code/frontend_run/byte_breakdown.py` | Splits logged front-end bytes into descriptors and registrations from log.csv. |
| `code/frontend_run/cap_experiment.py` | Replays candidates under a similarity threshold or byte budget; reports true closures kept per MB. |
| `code/frontend_run/cloud_size.py` | Measures per-cloud bytes at several voxel sizes, raw and compressed. |
| `code/frontend_run/diag_overlap.py` | Why is the AP so low?  Three checks on the extracted descriptors. |
| `code/frontend_run/fusion_analyze.py` | Lidar-camera fusion analysis: AP and recall at fixed precision. |
| `code/frontend_run/fusion_extract.py` | Extracts per-keyframe ScanContext and CosPlace descriptors from the bags (writes feats/*.npz). |
| `code/frontend_run/gps_utils.py` | GPS helpers (same conventions as the back-end work: gps_robot_<r>.csv rows are indexed by the |
| `code/frontend_run/make_keyframes.py` | Build a keyframe list straight from a bag (for a robot whose Swarm-SLAM run wrote no pose_timestamps). |
| `code/frontend_run/make_synthetic.py` | Fake data to test the mechanics of fusion_analyze.py (NOT evidence about fusion). |
| `code/frontend_run/sc_fast.py` | Vectorised ScanContext similarity (checked equal to cslam). |
| `code/frontend_run/success_predictor.py` | Tests whether descriptor similarity or distance predicts verification success; byte savings of a similarity cut-off. |
| `code/frontend_run/test_sc_fast.py` | Checks sc_fast.py against the cslam implementation. |
| `code/frontend_run/verify_payload_study.py` | Registers true candidate pairs with stock TEASER++ under payload variants (quantised or noisy clouds, voxel sizes); writes pairs_stock.csv. |
| `code/live_test/LIVE_TEST.md` | notes |
| `code/live_test/cslam_experiment.patch` | patch |
| `code/live_test/eval_run.py` | Scores a live run (joint ATE against GPS). |
| `code/live_test/test_clique.cpp` | C++ source |
| `code/swarm_slam_changes/cslam_experiments_local_changes.diff` | patch |
| `code/swarm_slam_changes/cslam_experiments_untracked/config/kitti08_lidar.yaml` | config |
| `code/swarm_slam_changes/cslam_experiments_untracked/config/wheelchair_lidar.yaml` | config |
| `code/swarm_slam_changes/cslam_experiments_untracked/launch/datasets_experiments/kitti08_lidar.launch.py` | see source |
| `code/swarm_slam_changes/cslam_experiments_untracked/launch/datasets_experiments/wheelchair_lidar.launch.py` | Single-robot run of Swarm-SLAM (cslam) on a Livox lidar wheelchair bag. |
| `code/swarm_slam_changes/cslam_experiments_untracked/launch/datasets_experiments/wheelchair_two_sessions.launch.py` | Two wheelchair bags treated as two robots (r0 = run_01, r1 = small_run_01). |
| `code/swarm_slam_changes/cslam_local_changes.diff` | patch |
| `code/swarm_slam_changes/root_cslam_experiment_v2.patch` | patch |
| `code/swarm_slam_changes/root_env.sh` | shell script |
| `code/swarm_slam_changes/root_shift_bag.py` | Shift every timestamp in a ROS 2 bag so it starts at the same time as another bag. |

## Not in this repo
Datasets (GRACO ground sequences 01, 04, 05; KITTI 08 as a DiSCo bag), ROS bags, build folders, model weights and point-cloud files. Download GRACO from https://sites.google.com/view/graco-dataset and KITTI from its own page, then set the paths in `code/backend_run/paths.py` and at the top of the front-end scripts.

## Upstream versions used
| Project | Commit |
|---|---|
| MISTLab/Swarm-SLAM | af17c4b |
| lajoiepy/cslam | fccf887 (plus our diff) |
| lajoiepy/cslam_experiments | 0b5fc6c (plus our diff) |
| lajoiepy/cslam_interfaces | 0e6bb91 |
| lajoiepy/cslam_visualization | 7f43b32 |
| borglab/gtsam | release 4.1.1 (69a3a7519) |
| MIT-SPARK/TEASER-plusplus | 52a9c52 |

## Limits
True closure pairs only for the payload study, one dataset and one robot bag, the 2.5x total is an estimate, live runs once each, wheelchair data gave no accepted closures. See `docs/`.

## Hard tests and solver comparison (2026-12-04)
- `code/backend_run/hard_tests.py` adds random, near-miss and agreeing fake closures and compares stock Swarm-SLAM GNC with the old and symmetric PCM filters.
- `code/backend_run/rpgo_compare.py` plus `code/rpgo/RpgoDriver.cpp` run the same scenarios through Kimera-RPGO (PCM and GNC modes).
- `code/backend_run/progress_curve.py` compares live runs at equal closure counts.
- Results are in `results/new_tests/`. Main findings: the symmetric filter keeps real closures the old one dropped and holds the error within about 2 m of clean against uncorrelated and near-miss fakes. It fails when exactly consistent fakes outnumber real closures. No claim that it beats Kimera-RPGO. The byte reductions are 1.9x (2-bit descriptors) and 2.3x (with a 0.82 cut-off), as estimates.

See [REPRODUCE.md](REPRODUCE.md) for step-by-step reproduction.
