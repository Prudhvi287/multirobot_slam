frontend_run/bandwidth_study.py   v2: adds block-bootstrap 95% intervals and the difference to the float32 reference (--boot 200)
frontend_run/cloud_size.py        measures the verification point-cloud size on your bags (needs ROS 2 + cslam, like fusion_extract.py)
frontend_run/byte_breakdown.py    reads log.csv of a Swarm-SLAM snapshot and compares with keyframes x 4800 B (no ROS)
backend_run/merge_state.py        when to declare the maps merged; uses the bundled GRACO snapshot (no ROS), ~3 min
