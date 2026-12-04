#!/usr/bin/env bash
# Re-runs the back-end experiments on this machine. Usage: ./run_all.sh [quick|full]
#   quick (default): fewer trials, ~25-40 min on a laptop.   full: the trial counts used in DOCS.md, several hours.
# Every step writes JSON + a log into ./results ; run ./summarize.sh afterwards.
set -u
MODE=${1:-quick}; HERE=$(cd "$(dirname "$0")" && pwd); cd "$HERE/results"
if [ "$MODE" = full ]; then T1=15; T4=10; T4C=8; NS=3; else T1=4; T4=3; T4C=3; NS=1; fi
py="python3"; run(){ echo "[$(date +%T)] $*"; "$@"; }
echo "mode=$MODE  trials: phase1b/2=$T1 phase4=$T4 phase4c=$T4C phase3 fake scenarios=$NS"
run $py ../baselines.py                                   > baselines.log 2>&1
run $py ../phase1a.py                                     > phase1a.log 2>&1
# long jobs: KITTI and GRACO in parallel (timings in phase3 are measured alone, at the end)
( run $py ../phase1b.py kitti $T1 1,2,4 > p1b_kitti.log 2>&1; run $py ../phase2.py kitti $T1 1,2,4 > p2_kitti.log 2>&1
  run $py ../phase4.py kitti $T4 0,1,2,4 > p4_kitti.log 2>&1; run $py ../phase4c.py kitti $T4C 1,2,4 > p4c_kitti.log 2>&1 ) &
( run $py ../phase1b.py graco $T1 5,10,20 > p1b_graco.log 2>&1; run $py ../phase2.py graco $T1 5,10,20 > p2_graco.log 2>&1
  run $py ../phase4.py graco $T4 0,5,10,20 > p4_graco.log 2>&1; run $py ../phase4c.py graco $T4C 5,10,20 > p4c_graco.log 2>&1 ) &
wait
run $py ../phase3.py $NS 10                               > p3.log 2>&1
P3_REAL=1 run $py ../phase3.py $NS 10                     > p3_real.log 2>&1
echo "[$(date +%T)] done. Run ./summarize.sh"
