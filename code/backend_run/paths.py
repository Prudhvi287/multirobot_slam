"""Single place for data paths. Data (the two saved Swarm-SLAM snapshots) is bundled in ./data.
Override with env vars KITTI_SNAP / GRACO_SNAP to point at your own snapshot folders
(a snapshot = one timestamped folder inside <run>_experiment_robot_0/, containing
initial_global_pose_graph.g2o, optimized_global_pose_graph.g2o, gps_robot_*.csv, log.csv)."""
import os
HERE = os.path.dirname(os.path.abspath(__file__))
K = os.environ.get('KITTI_SNAP', os.path.join(HERE, 'data', 'kitti'))
G = os.environ.get('GRACO_SNAP', os.path.join(HERE, 'data', 'graco'))
OUT = os.path.join(HERE, 'results')
