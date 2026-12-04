# Back-end experiments: run on your machine
Needs: Python 3.8+, `pip install gtsam numpy scipy networkx matplotlib` (the pip `gtsam` wheel is enough; no ROS needed).
Data (KITTI and GRACO snapshots) is bundled in `data/`. To use your own snapshots: `KITTI_SNAP=/path/to/<timestamp> GRACO_SNAP=/path/to/<timestamp> ./run_all.sh`.

    ./check.sh          # 1-2 min: imports, data loading, one GNC solve per dataset
    ./run_all.sh quick  # reduced trials, a few tens of minutes (use `full` for the trial counts in DOCS.md)
    ./summarize.sh      # writes results/RESULTS.md

Compare your numbers with the ones in DOCS.md (sections 4, 5b-5d). Expect the same pattern, not identical digits
(injected-closure draws are seeded, but timings depend on the CPU and GTSAM version).
