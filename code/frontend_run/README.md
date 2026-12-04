# Front-end fusion: offline gate

Question: does a camera (CosPlace) score added to the lidar (ScanContext) score separate true from false
inter-robot candidates better than the best single sensor? If not, fusion is dropped before touching cslam.

1. Rerun the GRACO Swarm-SLAM baseline with `evaluation.enable_pose_timestamps_recording: true`
   (each robot's folder then holds `pose_timestamps<r>.csv`; the saved snapshots have it empty).
2. On the PC with ROS 2 + cslam + torch:
   `python3 fusion_extract.py --bag <bag> --list` (find lidar and left-camera topics), then per robot
   `python3 fusion_extract.py --bag <bag> --robot 0 --lidar <topic> --image <topic> --keyframes pose_timestamps0.csv --out feats`
3. Anywhere (numpy, scipy, scikit-learn, matplotlib):
   `python3 fusion_analyze.py --feat feats --snap <snapshot dir with gps_robot_<r>.csv> --out results [--radius 10]`
4. Mechanics check without data: `python3 make_synthetic.py && python3 fusion_analyze.py --feat synth/feats --snap synth/snap`

Files: sc_fast.py (vectorised ScanContext, equal to cslam's within 6e-16; test_sc_fast.py), gps_utils.py,
fusion_extract.py (untested: no ROS/torch in the sandbox), fusion_analyze.py, make_synthetic.py.
Gate: fused AP / recall at precision >= 0.95 must clearly beat the best single sensor on real data.
