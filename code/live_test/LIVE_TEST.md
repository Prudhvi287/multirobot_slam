# Live test inside Swarm-SLAM (GRACO, 3 robots)

Patch: `cslam_experiment.patch` (against cslam commit fccf887, which is what your copy is). Adds, all OFF by default and
switched by environment variables read when the pose-graph node starts:

| Variable | Effect |
|---|---|
| `CSLAM_INJECT=N` | robot 0 adds N wrong inter-robot closures, one after each real one (same measurement, other keyframe 30-300 away) |
| `CSLAM_FILTER=1` , `CSLAM_FILTER_EPS=20` | PCM consistency filter (max clique, as in DiSCo-SLAM) on inter-robot closures before every optimization |
| `CSLAM_SKIP_IDLE=1` , `CSLAM_SKIP_IDLE_MAX_S=30` | skip an optimization when robot 0's own keyframes and closures did not change, but run at least every 30 s |

Log lines starting with `[EXP]` show what the patch did (injected closures, closures kept by the filter).
Tested here: the max-clique routine against networkx on 300 random graphs (0 mismatches) and that the patch applies cleanly.
NOT tested here: compilation (needs ROS 2 + GTSAM headers) and any run.

Runs (same launch each time, from the same directory): A baseline; B `CSLAM_INJECT=10`; C `CSLAM_INJECT=10 CSLAM_FILTER=1`; D `CSLAM_SKIP_IDLE=1`.
Score each run folder with `python3 eval_run.py <folder>`.
