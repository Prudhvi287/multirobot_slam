#!/usr/bin/env bash
HERE=$(cd "$(dirname "$0")" && pwd); cd "$HERE/results"
{ echo "# Results on this machine"; echo; echo '## Phase 0 baselines'; python3 -c "import json;print(json.dumps(json.load(open('out_baselines.json')),indent=1)[:3000])"
  echo; echo '## Phase 2b (known-inlier harness, GNC after filter)'; python3 ../sum2b.py
  echo; echo '## Phase 4 (real GNC config: starts)'; python3 ../sum4.py
  echo; echo '## Phase 4c (real GNC config: filter then GNC)'; python3 ../sum4c.py
} > RESULTS.md 2>&1; cat RESULTS.md
