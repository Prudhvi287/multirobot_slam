#!/bin/bash
# GAP-6: merge-rule replay with the symmetric closure filter at thresholds 5, 20 and 100.
# Usage: ./merge_grid.sh [trials=30] [wrong-closure counts=0,5,10,20]      (about 3 minutes per threshold at 30 trials)
cd "$(dirname "$0")"; mkdir -p results
T=${1:-30}; K=${2:-0,5,10,20}
for E in 5 20 100; do
  echo "=== symmetric filter, threshold $E ==="
  MS_SYM=1 MS_EPS=$E MS_OUT=results/merge_state_sym_eps$E.json python3 merge_state.py $T $K
done 2>&1 | grep -v setMax | tee results/merge_grid_out.txt
