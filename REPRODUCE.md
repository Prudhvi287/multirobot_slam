# Reproducing the results

Project: multi-robot mapping under a bandwidth budget (Swarm-SLAM, commit fccf887). Team: Manjunath D, Prudhvi T, Yash Mani Prakash.

## Environment
Ubuntu 22.04, ROS 2 Humble, Python 3.10 with `gtsam`, `numpy`, `networkx`, `matplotlib`, `wandb`.
Live runs need Swarm-SLAM (cslam) built with `code/swarm_slam_changes` and `code/live_test/cslam_experiment_v2.patch`.
Kimera-RPGO (optional, for `rpgo_compare.py`) is built from github.com/MIT-SPARK/Kimera-RPGO with `code/rpgo/RpgoDriver.cpp` added to `examples/` and to its CMakeLists.

## Data (not in the repository, too large)
GRACO ground-01, 04 and 05 (three robots), KITTI 08 as `kitti08_2.bag` (from the DiSCo-SLAM release), S3E (held-out, optional). Download from each dataset's official page and set the paths in `code/eval_and_run_configs`.

## Offline back-end results (no ROS needed)
```bash
cd code/backend_run
./run_all.sh quick                       # phases 0-4, schedule, filters
python3 merge_state.py 30 0,5,10,20      # merge rule, about 3 minutes
```
Each script reads a Swarm-SLAM snapshot folder (`optimized_global_pose_graph.g2o`, `initial_global_pose_graph.g2o`, gps csv files), taken from `results/experiments*`.

## Hard tests, order dependence, equal-progress comparison
```bash
cd code/backend_run
SNAP=$(ls -d ../../results/experiments/02-12-2026_11-38-59_experiment_robot_0/*/ | sort | tail -1)   # last snapshot of a GRACO run with 90 closures
python3 hard_tests.py "$SNAP" 3 10,30                       # random, agreeing, near-miss fakes (about 10 min)
python3 hard_tests.py "$SNAP" 2 100,200 agree,nearfix       # fakes outnumber real closures
python3 progress_curve.py ../../results/experiments 20,30,42,60
```
Seeds are fixed in the scripts (`random.Random(5)`). Outputs: `hard_tests_out.json`, printed tables saved in `results/new_tests/`.

## Kimera-RPGO comparison
```bash
export RPGO_BIN=<RPGO build>/RpgoDriver RPGO_LD=<gtsam build>/gtsam:<RPGO build>
python3 rpgo_compare.py "$SNAP" 2 30,150 random,agree40,nearfix
python3 rpgo_compare.py "$SNAP" 2 60,150 agreeT
```

## Live experiments
Apply `code/live_test/cslam_experiment_v2.patch` to cslam, rebuild, then use the environment variables `CSLAM_INJECT`, `CSLAM_FILTER`, `CSLAM_FILTER_EPS`, `CSLAM_SKIP_IDLE`; see `code/live_test/LIVE_TEST.md`. Score a run with `code/backend_run/eval_run.py 02-12-2026_11-38-59_experiment_robot_0`. Single runs vary; compare at equal closure counts with `progress_curve.py`.

## Front end and bandwidth studies
`code/frontend_run/README.md` lists fusion, descriptor quantisation, cloud-size and registration scripts with their commands.

## Logs
Optional: result tables, hard-test runs and figures can be published to Weights & Biases: `pip install wandb && wandb login && python3 wandb_upload.py`, from the repository root.
