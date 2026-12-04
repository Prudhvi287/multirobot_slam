# Front end: lidar-camera fusion for loop closure candidates

Status: 2026-12-03. Plan, code reading and the offline test (section 7) are done. The offline test did not show a gain from fusing the camera with lidar on GRACO (details in section 7). Nothing has been ported into the live node. Source: the front-end description pasted by the team, plus a read of upstream `lajoiepy/cslam` at commit `fccf887` (the same commit as our back-end work).

## 1. What the code does today (checked in the repo)

| Question | Answer | Where |
|---|---|---|
| Can lidar and camera descriptors run side by side? | No. One `frontend.global_descriptor_technique` per node: `cosplace` or `netvlad` (RGB keyframes), or `scancontext` (point-cloud keyframes). | `global_descriptor_loop_closure_detection.py` lines 41-60 |
| Why not just run two nodes? | The keyframe stream is one topic, `cslam/keyframe_data`, with one message type (`KeyframeRGB` or `KeyframePointCloud`). The lidar handler and the RGB-D/stereo handlers both publish there. | lines 85-93; `lidar_handler_node.py` line 35; `rgbd_handler.cpp` line 77 |
| What is the similarity score? | ScanContext: `1 - distance` of the best of 10 ring-key candidates. Camera: cosine similarity from nearest-neighbor search. Candidates pass if above `frontend.similarity_threshold`. | `scancontext_matching.py`; `nns_matching.py`; `loop_closure_sparse_matching.py` lines 36-72 |
| Where does the score go? | Into `EdgeInterRobot.weight`, which the spectral selection (`algebraic_connectivity_maximization.py`) uses as the edge weight. Accepted closures later get a fixed weight of 1.0. | `loop_closure_sparse_matching.py` line 50; `global_descriptor_loop_closure_detection.py` line 447 |
| What is exchanged? | `GlobalDescriptor` holds one float vector. ScanContext is 20 x 60 float32 = 4,800 B per keyframe; CosPlace at its default 64 dimensions is 256 B (logging counts `len(descriptor) * 4`). | `loop_closure_detection_node.py` line 41; `global_descriptor_loop_closure_detection.py` lines 216-220 |
| How is lidar geometry verified? | `icp_utils.compute_transform` with `frontend.registration_min_inliers` (60), then an `InterRobotLoopClosure` goes to the back end. This is where a cross-modal check (Level B) would hook in. | `lidar_handler_node.py` lines 106-126 |
| How do cameras get local matching? | The C++ stereo/RGB-D handlers use RTAB-Map `Feature2D` keypoints with 3D depth. The lidar path does not use images at all. | `rgbd_handler.cpp` lines 305-309 |

## 2. What this means for the plan

* **Level A (fused candidate confidence) is not a config change.** Needed: a second keyframe stream carrying the camera image for the same keyframe id, a second descriptor in the exchange, and a fused score in `add_local_global_descriptor` and `add_other_robot_global_descriptor`.
* **Simplest version for Level A.** Keep the lidar handler and ScanContext as they are. Subscribe to the left camera image in the same node, compute the CosPlace descriptor, and fuse after the lidar search: rank candidates by ScanContext, then rescore the best one with the image cosine similarity. This needs no C++ and no RTAB-Map stereo handler. (This is the variant the offline test in section 7 evaluated.)
* **Bandwidth angle.** The camera descriptor is about 19 times smaller than ScanContext (256 B against 4,800 B). A cascade (send the 256 B camera descriptor first, the lidar descriptor only for ambiguous candidates) was a hypothesis. Section 7 shows the 64-d camera descriptor alone is too weak to drive it.
* **Level B** hooks in at `receive_local_descriptors` in `lidar_handler_node.py`: after `compute_transform`, compare the lidar relative pose with a pose from image keypoints (essential matrix, or PnP with lidar-projected depth) and down-weight or reject inconsistent closures. It needs lidar-camera extrinsics and time sync. Not tested; the offline harness does not cover it.
* **Level C** stays an extension after A and B.

## 3. Data

* **GRACO** ground sequences (the ones we already ran) do contain both modalities in our bags. Verified on all three (`Graco-0/1/2`): `/velodyne/points` (about 10 Hz), `/camera_left/image_raw` and `/camera_right/image_raw` (about 20 Hz), `/gnss/gps` (about 10 Hz), `/gnss/ground_truth`, `/gnss/imu`. Header stamps are the original recording times and differ by robot (the bags are not time-shifted); bag record times are a different clock and must not be used for matching.
* **KITTI 08 (DiSCo example bag)** has no camera topics (lidar, GPS, IMU), so it cannot be used for fusion.
* **S3E** (used in the Swarm-SLAM paper) has 360 degree lidar, stereo images, IMU and UWB across 13 outdoor and 5 indoor sequences; not downloaded.

## 4. Order of work

1. Done: camera topics confirmed in the GRACO bags.
2. Done: offline test (section 7).
3. Level A port into the node: only if a stronger camera descriptor or a different dataset shows a gain over lidar alone (section 7, next steps).
4. Level B is independent of the Level A result and still untested.

## 5. Open questions

* Is the weakness of the camera score due to the descriptor (CosPlace ResNet-18, 64-d) or to the data (ground robot, different sessions)? A larger CosPlace or another VPR model would tell.
* Does any sequence pair with more overlap give the camera a better chance?
* Field-of-view mismatch: forward cameras against 360 degree lidar means image evidence should be a soft score, not a gate.
* GPS labels are coarse (metres); results are reported at 10 m and 5 m.

## 6. Sources

* GRACO dataset page: https://sites.google.com/view/graco-dataset
* S3E dataset: https://arxiv.org/abs/2210.13723
* CosPlace weights used (ResNet-18, 64-d): https://github.com/gmberton/CosPlace

## 7. Offline test result (2026-12-03)

**Setup.** GRACO ground sequences 01, 04, 05 as robots 0, 1, 2. Per keyframe: ScanContext (20 x 60, our vectorised copy checked equal to cslam's within 6e-16) and CosPlace ResNet-18 64-d from `/camera_left/image_raw`, computed from the bags. Keyframes: 771 (r0), 1,269 (r2) from the Swarm-SLAM run's own keyframe timestamps; 793 (r1) generated from the bag's GPS with a 0.5 m spacing rule (calibrated on r0: 773 against the real 771), because robot 1's run wrote no timestamp file. Every keyframe has a lidar scan, an image and a GPS fix. Truth: GPS distance below 10 m (also 5 m). Each query keyframe is compared against the whole trajectory of each other robot; one candidate per query and bank robot. Fusion variants: product of the two scores, and a logistic regression on the two scores and their product, evaluated out of fold (blocks of 50 keyframes held out).

**Result.** 5,666 query-bank pairs; 1,220 have a true match within 10 m (1,041 within 5 m).

| Method | AP @10 m | recall at precision >= 0.95 @10 m | AP @5 m | recall at precision >= 0.95 @5 m |
|---|---|---|---|---|
| Lidar only (ScanContext) | 0.855 | 0.789 | 0.914 | 0.885 |
| Camera only (CosPlace 64-d) | 0.192 | 0.161 | 0.174 | 0.043 |
| Fused, product, lidar candidates | 0.583 | 0.340 | 0.621 | 0.366 |
| Fused, logistic, lidar candidates | 0.850 | 0.775 | 0.910 | 0.881 |
| Fused, logistic, both candidate lists | 0.849 | 0.775 | 0.911 | 0.881 |

* **Gate not passed.** The fused score does not beat lidar alone: logistic fusion is level with it or slightly below (0.850 against 0.855; 0.910 against 0.914), and the product is clearly worse. By the rule set in the plan, Level A as designed is dropped on this data.
* **The camera is weak here, not wrong.** Its false positives are not correlated with the lidar's (a camera false positive co-occurs with a lidar one 1.4% of the time against 5% if independent; correlation -0.19 on false candidates). That is the favourable condition for fusion. The camera score simply carries too little signal on its own (AP 0.19) to add to a lidar score that already separates well.
* **Lidar is strong.** At precision 0.95 it recovers 79% (10 m) to 89% (5 m) of the true places with the unmodified ScanContext score.
* **Bandwidth.** Per keyframe: lidar 4,800 B, camera 256 B, both 5,056 B. A camera-first cascade would miss most true places given the camera recall above.

**Caveats.** One sequence trio, one camera model, GPS-based labels, one candidate per query. The test covers Level A only (candidate scoring); Level B and Level C are untested. The offline analysis ranks candidates against the full trajectory of the other robot, which is more than a live system sees at once.

**Next steps (not yet done).** (1) Repeat the camera side with a stronger descriptor (CosPlace ResNet-50 at 512-d is the next available size; the bytes would still be below ScanContext) to see whether the weakness is the descriptor. (2) Check where lidar fails and whether the camera recovers any of those places. (3) Decide on Level B, which does not depend on this result.

**Process note.** An earlier version of this analysis looked up GPS by keyframe id and gave wrong labels, because the 64-bit ids were read through a float conversion and collapsed. That was fixed (ids parsed as integers; analysis uses row index when ids are not unique). All numbers above are from the fixed version.

**Related work, for positioning.** maplab 2.0 weights loop closures from different sensors with fixed, hand-chosen covariances and does not quantify bandwidth; SGM-SLAM (arXiv 2606.16881) and LAMP 2.0 are the nearest multi-robot multi-sensor systems; none is a baseline (baselines remain Swarm-SLAM and DiSCo-SLAM).
