#!/bin/bash
# GAP-7: re-run the offline consensus-ADMM prototype on the bundled GRACO and KITTI snapshots (no ROS needed).
# Run from the repository root. Outputs (CSVs, summary JSON, PNG) are written to results/admm_results/results/.
# Expected: KITTI  rho 1,  60 iterations: RMS 4.0 m from the central solve, 23,040 B of separator messages.
#           GRACO  rho 10, 800 iterations: RMS 40.5 m, 2,841,600 B (not converged). GRACO takes about 4 minutes.
set -e
cd "$(dirname "$0")/results/admm_results"
python3 results/export.py kitti ../../code/backend_run/data/kitti 1 60
python3 results/export.py graco ../../code/backend_run/data/graco 10 800
cat results/kitti_summary.json results/graco_summary.json
