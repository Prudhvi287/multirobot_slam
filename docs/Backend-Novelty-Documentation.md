# Back-end novelty: transform-graph warm start, consensus filtering, two-tier schedule

Working documentation. Written as the work is done; every number comes from a script output in this folder.
Scope: back-end only (the front-end belongs to a teammate). Offline Python + GTSAM on saved Swarm-SLAM pose graphs.

Last updated: 2026-12-03 (Phases 0-4 complete; reproduced on the user's PC, section 5e; live runs on GRACO and KITTI, section 5f)

---

## 1. Goal and hypotheses

Swarm-SLAM solves one elected robot's merged pose graph with GNC-TLS. DiSCo-SLAM (Huang et al., RA-L 2022) first solves a
tiny "transform graph" (one SE(3) per robot) and uses it to place robots in a common frame.

| # | Idea | Hypothesis | Status |
|---|------|-----------|--------|
| 1 | Transform-graph warm start | Starting the robust solve from a solved transform graph gives a better start and a more reliable result than the chain start or DiSCo's last-closure start | Phase 1 done: **not supported** as a stand-alone gain (5.3); still not supported under the real config (5d), except that on a 4-closure set the start changes the local minimum |
| 2 | Consensus filter | Filtering closures by agreement on the robot-to-robot transform removes aliased closures better than PCM | Phase 2 (known-inlier harness): does not beat PCM (5b). Phase 4 (real GNC config): **equal to PCM (within trial noise); any pre-filter is worth 4-10x in ATE** (5d, 5e) |
| 3 | Two-tier schedule | A cheap transform solve at every new closure plus a full solve only occasionally cuts compute with no loss of accuracy | Phase 3 done: **4-8x less compute, same final result** (see 5c) |

## 2. What the DiSCo-SLAM paper and code actually do (checked, not assumed)

Source: the paper PDF (pages 1151-1154) and `mapFusion.cpp` in github.com/RobustFieldAutonomyLab/DiSCo-SLAM (ROS 1, GTSAM, 1,453 lines).

* **Stage 1 (Eqs. 12-16)**: each inter-robot closure gives an estimate of the frame transform T between two robots;
  one SE(3) variable per robot, solved with Levenberg-Marquardt (`mapFusion.cpp` ~lines 1196-1230, an `ExpressionFactorGraph`).
* **Start of that solve**: `initial.insert(0, initial_pose_1 * initial_pose_0.inverse())`, i.e. the transform of the
  **latest accepted closure**. So the paper's "warm start" is the last-closure guess, not a solved graph.
* **Outlier filter (Eq. 20)**: incremental PCM. A consistency matrix over all pairs of closures
  (`computePCMMatrix`, `residualPCM`), then the **maximum clique** of consistent closures is kept (`incrementalPCM`, ~lines 1085-1117).
  It only starts after more than `pcm_start_threshold` closures; threshold `pcm_thres` is hand-set (eps = 5 in the paper).
* **Stage 2 (Eqs. 17-21)**: other robots' separator poses are mapped into the local frame, virtual intra-robot closures are added,
  ordinary LM runs. Not used here.

Consequences for our plan: Idea 1's baseline is the last-closure start (B), and Idea 2 must be compared with PCM (a consensus filter already exists).

## 3. Data

| Dataset | Robots (keyframes) | Odometry edges | Intra loops | Inter-robot closures | Source |
|---------|--------------------|----------------|-------------|----------------------|--------|
| KITTI 08 (DiSCo example bag, split into 2 robots) | 2 (1960, 1739) | 3,697 | 1 | 4 | our Swarm-SLAM run, snapshot `28-11-2026_11-54-10` |
| GRACO ground 01/04/05 | 3 (726, 723, 1223) | 2,669 | 0 | 39 | our Swarm-SLAM run, snapshot `05-11-2026_19-59-28` |

The wheelchair data is not used yet: its two-session run has no accepted inter-robot closures (front-end issue).

## 4. Phase 0: harness (`harness.py`)

One `Dataset` class loads a saved run and defines everything once, so all experiments use the same rules.

* Edges are split into odometry (consecutive keyframes), intra-robot loops, and inter-robot closures.
* `init[v]`: pre-merge pose in the robot's own local frame (`initial_global_pose_graph.g2o`).
* Edge noise: sigma rotation 0.01, translation 0.1 (information 10,000 / 100 as in Swarm-SLAM).
* **GPS mapping**: the GPS files are indexed by per-robot keyframe number, not by the g2o vertex id; rows with lat = lon = 0 mean "no fix". (A first version missed this and found no GPS; fixed and checked: all keyframes of both datasets have a fix except 1 in GRACO robot 1.)
* **True-closure rule**: the GPS distance between a closure's endpoints is below 3 m. **Caveat**: GPS noise is metres, so this rule is only a coarse label (see 5.2).
* **Error metric**: joint ATE = RMS position error against GPS after one rigid (3D Umeyama) alignment for all robots.
* Solvers: `solve_lm` (Levenberg-Marquardt, first-pose prior) and `solve_gnc` (GTSAM GNC with TLS; odometry and intra loops are declared known inliers, only inter-robot closures can be down-weighted).

### 4.1 Baselines (`baselines.py`, `out_baselines.json`)

| | KITTI cost | KITTI joint ATE | GRACO cost | GRACO joint ATE |
|---|---|---|---|---|
| Chain start (before any solve) | 2,606 | 11.2 m | 9.87 M | 43.7 m |
| Centralized LM (6 iterations, 0.2-0.3 s) | 24.4 | 16.4 m | 1,034 | 22.0 m |
| Centralized GNC-TLS | 763 | 11.5 m | 10,447 | 19.1 m |

Observations:
* LM converges in 6 iterations from the chain start on both datasets, so a better start cannot save LM iterations. The test must be on GNC and on damaged inputs.
* On KITTI, lower cost gives a **higher** GPS error (11.2 to 16.4 m). The four closures are 2.2-5.8 m apart by GPS, so fitting them tightly does not match GPS. Costs of different solvers (LM vs GNC) are not comparable: GNC down-weights closures.
* GNC keeps 3 of 4 KITTI closures and 18 of 39 GRACO closures.

### 4.2 True/false labels of the real closures

| Dataset | Closures | GPS distance < 3 m | 3-6 m |
|---|---|---|---|
| KITTI | 4 | 1 (2.2 m) | 3 (4.4, 4.7, 5.8 m) |
| GRACO | 39 | 33 | 6 (3.2-4.1 m) |

The "false" ones are only a few metres off, within GPS noise, so they are probably real closures. We therefore do not report precision/recall on the real closures with the 3 m rule alone; filter experiments use injected wrong closures where the truth is known.
Observation (not a conclusion): on KITTI the one closure closest by GPS (2.2 m) is the one GNC gives weight 0.

## 5. Phase 1: transform-graph warm start

### 5.1 Starts compared (`stage1.py`)

A start places each robot in robot 0's frame with one rigid transform T_r applied to the robot's local poses.

| Name | How T_r is found |
|------|------------------|
| A chain | First closure found for each robot (BFS over robots). Used so far in the ADMM experiment |
| B last | Same, but the last closure (DiSCo's code) |
| C1 Stage 1, LM | DiSCo Stage 1: one SE(3) per robot, one factor per closure with measurement x_a z x_b^-1, LM, first robot fixed |
| C2 Stage 1, GNC | Same transform graph solved with GNC-TLS (**our proposal**: robust transform graph) |

Derivation of the factor: global pose of vertex a is T_i x_a; of b is T_j x_b = T_i x_a z; so T_i^-1 T_j = x_a z x_b^-1.
Option `time_cov`: noise grows with keyframe index (paper: covariance linear in time); no effect in 5.2, so it is not used further.
The Stage 1 solve is initialised from the chain start; with outlier closures that initialisation can itself be wrong (relevant to 5.3).

### 5.2 Clean data (`phase1a.py`, `out_phase1a.json`)

Start quality (before any full solve):

| Start | KITTI cost | KITTI ATE | GRACO cost | GRACO ATE |
|---|---|---|---|---|
| A chain | 2,606 | 11.2 m | 9,874,215 | 43.7 m |
| B last | 277,001 | 66.1 m | 771,729 | 20.6 m |
| C1 Stage 1 LM | 175,871 | 40.2 m | 208,886 | 18.9 m |
| C2 Stage 1 GNC | 130,994 | 28.5 m | 41,257 | 16.8 m |

Final result after the full GNC solve: **identical for every start** (KITTI cost 761-763, ATE 11.5 m, 3 closures kept; GRACO cost 10,447, ATE 19.05 m, 18 kept).
Findings: Stage 1 gives a much better start on GRACO, a worse one on KITTI (4 closures that partly disagree); on clean data the start does not change the final answer.
Wall-clock times of single runs (1.3-6.8 s) vary too much to compare; timing is judged only over repeated trials (5.3).

### 5.3 Stress test with injected wrong closures (`phase1b.py`)

Setup: for each trial, k wrong closures are added to the real ones, the closure order is shuffled, and each start (A, B, C1, C2) is followed by the same GNC full solve. 15 trials per setting, fixed seed. Success = final solution within 3 m RMS of the clean reference solution.

**Success count (out of 15) and median final deviation from the reference (m):**

| Dataset | Wrong closures k (of real) | A chain | B last | C1 Stage 1 LM | C2 Stage 1 GNC |
|---|---|---|---|---|---|
| KITTI (4 real) | 1 (20% wrong) | 14 / 0.26 | 14 / 0.02 | 14 / 0.26 | 15 / 0.26 |
| KITTI | 2 (33%) | 6 / 11.6 | 5 / 13.2 | 5 / 12.9 | 5 / 11.4 |
| KITTI | 4 (50%) | 0 / 194 | 0 / 181 | 0 / 221 | 0 / 176 |
| GRACO (39 real) | 5 | 15 / 0.31 | 15 / 0.31 | 15 / 0.32 | 15 / 0.25 |
| GRACO | 10 | 15 / 0.28 | 15 / 0.33 | 15 / 0.28 | 15 / 0.21 |
| GRACO | 20 | 15 / 0.34 | 15 / 0.33 | 15 / 0.42 | 15 / 0.40 |

**Start quality (median RMS deviation of the start from the reference, m):** GRACO k=5/10/20: A 40/42/65, B 29/33/74, C1 27/54/60, **C2 13/22/30**. KITTI k=1: A 4.5, B 4.5, C1 141, C2 44; k=2 and k=4: A 118, B 118, C1 219 / 576, C2 36 / 82.

**Time of the full GNC solve:** medians 5-9 s for every start and setting, with no consistent ordering (shared CPU, two jobs in parallel). No timing claim is made.

**What the data show**

1. **The start does not decide the outcome.** All four starts agree on success or failure in 87 of 90 trials (42/45 KITTI, 45/45 GRACO). On GRACO every start succeeds in every trial, even with 20 wrong closures added to 39 real ones.
2. **KITTI failures come from GNC rejecting everything.** In every failed KITTI trial GNC kept 0 inter-robot closures: real and wrong ones were all given zero weight, so the robots stay untied and the result is just the start frame. Kept-closure counts for the chain start: k=1: 0 kept in 4 trials, 3 kept in 11; k=2: 0 kept in 9, 3 kept in 6; k=4: 0 kept in all 15. No wrong closure was ever kept (accepted wrong closures: 0 in all trials). A start cannot repair a decision made inside the robust solver.
3. **C2 (robust Stage 1) gives the best start on GRACO**, about half the deviation of the chain start, but this does not change the final answer. On KITTI k=1, C2 passed 15/15 against 14/15 for the others: one trial out of 15, not a significant difference.
4. Stage 1 with plain LM (C1) can be a worse start than the chain start when closures include wrong ones (KITTI median 141-576 m), because a single wrong closure drags the whole transform graph. Robustness has to come before averaging.

**Gate decision (Phase 1 to Phase 2): Idea 1 as a stand-alone contribution is not supported by this evidence.** A better start does not improve the final result on either dataset. What the data do point to is a different weakness: with few real closures (KITTI, 4), GNC discards all closures once there are wrong ones among them. That is the case a consensus filter (Idea 2) targets, and the robust Stage 1 solve (C2) is a natural, very cheap (milliseconds) place to compute that consensus. Phase 2 therefore tests: does filtering closures by agreement on the robot-to-robot transform (robust Stage 1 weights) keep the real KITTI closures where GNC alone throws them away, and how does it compare with DiSCo's PCM (max clique)?

**Caveats:** one kind of wrong closure (right measurement, wrong keyframe, 30-300 keyframes away); KITTI has only 4 real closures, so its failure pattern is that of a very small closure set; 15 trials per setting; reference solution is our own clean GNC solve, not ground truth.


## 5b. Phase 2: consensus filter vs PCM vs GNC alone

**Question.** Does a transform-consensus filter (our idea) reject wrong inter-robot closures better than PCM (DiSCo-SLAM's max-clique test) or GNC alone?
**Gate set beforehand.** Our filter must beat PCM on precision or recall, otherwise the idea drops out.

**Implementation** (`filters.py`, `phase2.py`, `phase2b.py`)
* `pcm_filter(ds, closures, eps)`: closures oriented to robot i<j; for each robot pair, build the consistency matrix (residual = norm of Logmap(z_ai_aj · z_jk · z_bk_bl · z_il^-1) <= eps) and keep the maximum clique (networkx). A pair with one closure keeps it. We tried eps 5 (paper), 20 and 100 (the two values in the repo configs).
* `s1_gnc_filter(ds, closures, scale)`: robust Stage 1 (one SE(3) per robot) with GNC; closures with final weight > 0.5 are kept. Noise sigma: trans 0.1·scale, rot min(0.01·scale, 0.3).
* Same injected wrong closures as Phase 1b (seed 7), 15 trials per setting. Wrong closure = right measurement attached to the wrong keyframe.
* Downstream: filtered set -> chain start -> GNC (`phase2b.py`), scored two ways: deviation from the clean-set GNC solution (<= 3 m = ok) and joint ATE against GPS.

### Filter quality
**KITTI** (15 trials per row)

| fakes/real | filter | precision | recall | median kept |
|---|---|---|---|---|
| 1 | PCM_eps100 | 1.00 | 1.00 | 4 |
| 1 | PCM_eps20 | 1.00 | 0.82 | 3 |
| 1 | PCM_eps5 | 1.00 | 0.82 | 3 |
| 1 | S1GNC_s10 | 1.00 | 0.70 | 3 |
| 1 | S1GNC_s50 | 1.00 | 0.75 | 3 |
| 1 | none | 0.80 | 1.00 | 5 |
| 2 | PCM_eps100 | 0.95 | 0.98 | 4 |
| 2 | PCM_eps20 | 1.00 | 0.87 | 3 |
| 2 | PCM_eps5 | 1.00 | 0.87 | 3 |
| 2 | S1GNC_s10 | 1.00 | 0.60 | 3 |
| 2 | S1GNC_s50 | 1.00 | 0.75 | 3 |
| 2 | none | 0.67 | 1.00 | 6 |
| 4 | PCM_eps100 | 0.97 | 1.00 | 4 |
| 4 | PCM_eps20 | 1.00 | 0.78 | 3 |
| 4 | PCM_eps5 | 1.00 | 0.78 | 3 |
| 4 | S1GNC_s10 | 1.00 | 0.60 | 3 |
| 4 | S1GNC_s50 | 1.00 | 0.75 | 3 |
| 4 | none | 0.50 | 1.00 | 8 |

**GRACO** (15 trials per row)

| fakes/real | filter | precision | recall | median kept |
|---|---|---|---|---|
| 5 | PCM_eps100 | 0.96 | 0.96 | 39 |
| 5 | PCM_eps20 | 1.00 | 0.73 | 28 |
| 5 | PCM_eps5 | 1.00 | 0.56 | 22 |
| 5 | S1GNC_s10 | 1.00 | 0.37 | 15 |
| 5 | S1GNC_s50 | 0.99 | 0.56 | 23 |
| 5 | none | 0.89 | 1.00 | 44 |
| 10 | PCM_eps100 | 0.93 | 0.95 | 39 |
| 10 | PCM_eps20 | 1.00 | 0.73 | 28 |
| 10 | PCM_eps5 | 1.00 | 0.56 | 22 |
| 10 | S1GNC_s10 | 1.00 | 0.37 | 15 |
| 10 | S1GNC_s50 | 0.99 | 0.56 | 23 |
| 10 | none | 0.80 | 1.00 | 49 |
| 20 | PCM_eps100 | 0.89 | 0.95 | 42 |
| 20 | PCM_eps20 | 0.99 | 0.72 | 28 |
| 20 | PCM_eps5 | 1.00 | 0.57 | 22 |
| 20 | S1GNC_s10 | 1.00 | 0.35 | 13 |
| 20 | S1GNC_s50 | 0.98 | 0.54 | 21 |
| 20 | none | 0.66 | 1.00 | 59 |


### Downstream GNC (success = within 3 m of clean-set solution)

| dataset | fakes/real | GNC alone | PCM eps20 -> GNC | S1-GNC s50 -> GNC |
|---|---|---|---|---|
| KITTI | 1 | 14/15 | 15/15 | 15/15 |
| KITTI | 2 | 6/15 | 15/15 | 15/15 |
| KITTI | 4 | 0/15 | 15/15 | 15/15 |
| GRACO | 5 | 15/15 | 0/15 | 10/15 |
| GRACO | 10 | 15/15 | 0/15 | 10/15 |
| GRACO | 20 | 15/15 | 0/15 | 4/15 |

### GRACO: what the drop really is
Median joint ATE against GPS on GRACO: GNC alone 19.04 m, S1-GNC -> GNC 19.0 m (16.8 m at 20 fakes), PCM eps20 -> GNC 21.97 m.
The "0/15" comes from the metric: it compares to the clean solution that uses all 44 real closures, and the filters keep only 28 (PCM) or 23 (S1-GNC) of them, so the solution moves. Against GPS, S1-GNC loses nothing and PCM loses about 3 m. So the GRACO drop is lost recall, not wrong closures getting through. GNC alone is best on GRACO because 39 real closures outvote the fakes.

### Findings
1. A pre-filter fixes GNC's failure on tiny closure sets. On KITTI (4 real closures) GNC alone rejects all of them once 2+ wrong ones are present (6/15, 0/15). Either filter gives 15/15.
2. Our consensus filter does not beat PCM. Precision is 1.0 for both at eps<=20; PCM recall is higher on KITTI (0.78-0.87 vs 0.60-0.75). **By the gate, the consensus-filter idea drops out as a replacement for PCM.**
3. PCM threshold matters. eps 100 has near-full recall but lets fakes through (KITTI precision 0.95-0.97); eps 5 and 20 behave the same on KITTI and lose about 27% of real closures on GRACO.
4. On GRACO (many closures) a filter before GNC costs accuracy; GNC alone is enough.

### Caveats
* Metric against the clean solution penalizes any recall loss; GPS ATE is noisy (several metres).
* Two datasets, 15 trials each; one kind of injected error.
* Paper uses eps 5; repo configs use 20 and 100. We do not know which the authors ran for their results.
* "LM downstream" columns in the JSON files are not comparable on GRACO (no clean LM reference) and are not used here.

**Decision.** Keep PCM as the filter. The remaining back-end contribution is the two-tier schedule (Phase 3), plus the observation that a PCM pre-filter should be applied only when closures are few.

## 5c. Phase 3: two-tier update schedule

**Question.** Can a cheap transform-level update at every closure plus an occasional full GNC solve match the accuracy of solving fully at every closure, with much less compute?

**Implementation** (`phase3.py`, `phase4.py`, `phase4c.py`, `sum4.py`, `sum4c.py`, `out_phase3.json`, `out_phase3_real.json`, `out_phase4_*.json`, `out_phase4c_*.json`, `p3.log`). GRACO only (39 real closures; KITTI has 4, too few to schedule). Closures are replayed in arrival order (progress of the later endpoint through its robot's trajectory).
* Tier 1: robust Stage 1 (one SE(3) per robot, GNC) on the closures arrived so far. Milliseconds.
* Tier 2: GNC-TLS pose-graph solve on the closures arrived so far, chain start (what Swarm-SLAM runs at each update).
* Policies: `full_every1` (baseline), `twotier_5` / `twotier_10` (Tier 1 at every closure, Tier 2 every 5th / 10th and at the last), `tier1_only`, `full_end` (one Tier 2 at the end).
* Scenarios: clean, and 10 injected wrong closures (3 seeds). Single run per scenario; timings from a shared sandbox CPU, so only ratios of several-fold are meaningful.
* "Mean ATE after all robots linked": mean joint ATE vs GPS of the current estimate over the arrivals after the third robot is connected (arrival 22 in the clean replay). Before that, one robot is unplaced and ATE is about 100 m for every policy, so those arrivals are excluded. For `full_end` the column is only the final estimate (it has no estimate earlier) and is not comparable.

| scenario | policy | compute (s) | full solves | final ATE (m) | final dev vs full-every-closure (m) | mean ATE after all robots linked (m) |
|---|---|---|---|---|---|---|
| clean | full_every1 | 129.1 | 39 | 19.03 | 0.00 | 19.1 |
| clean | twotier_5 | 30.3 | 8 | 19.03 | 0.00 | 17.5 |
| clean | twotier_10 | 16.2 | 4 | 19.03 | 0.00 | 17.3 |
| clean | tier1_only | 0.3 | 0 | 16.84 | 13.21 | 17.1 |
| clean | full_end | 2.8 | 1 | 19.03 | 0.00 | 19.0 |
| 10 wrong added (mean of 3 seeds) | full_every1 | 242.6 | 49 | 19.05 | 0.00 | 29.1 |
| 10 wrong added (mean of 3 seeds) | twotier_5 | 51.1 | 10 | 19.05 | 0.00 | 27.2 |
| 10 wrong added (mean of 3 seeds) | twotier_10 | 26.5 | 5 | 19.05 | 0.00 | 27.2 |
| 10 wrong added (mean of 3 seeds) | tier1_only | 0.4 | 0 | 20.35 | 20.26 | 26.7 |
| 10 wrong added (mean of 3 seeds) | full_end | 6.6 | 1 | 19.05 | 0.00 | 19.0 |


### Findings
1. **Compute drops 4-8x with no change in the final solution.** `twotier_5` / `twotier_10` use 30 s / 16 s against 129 s clean (51 s / 27 s against 243 s with wrong closures added), and their final solution is identical to solving fully at every closure (0.00 m deviation, same ATE).
2. **Between full solves the Tier 1 estimate is as good as the full one against GPS** (17.1-17.5 m vs 19.1 m clean). Tier 1 alone is not the same solution though: it differs from the full solution by 13 m (clean) to 20 m (with wrong closures) RMS, because it only places robots and does not refine the trajectories. GPS ATE is too noisy here to say which is closer to the truth.
3. **Solving once at the end is cheapest (2.8 s) and equally accurate at the end**, but gives no estimate before then. The schedule is worth it only when a live map is needed during the mission.
4. With 10 wrong closures added, the mean ATE after linking rises for every policy (26.7-29.1 m vs 17.1-19.1 m clean), so the schedule neither causes nor fixes that; the cause (wrong closures arriving early, before the robots are linked) was not checked. All policies that end with a full solve reach the same final result (19.05 m).

### Caveats
* One dataset, one closure order, one timing run per policy: a replay on offline files, not the live ROS 2 system (message passing and the real optimiser schedule are not modelled).
* Tier 2 is rerun from scratch in every policy; real Swarm-SLAM keeps a warm incremental state, so its per-update cost would be lower and the saving smaller.
* The 3 m / GPS-based accuracy notions from section 4 apply.

**Decision.** The schedule is the one back-end idea with a measured benefit (same final result, 4-8x less compute). Next: Phase 4 (read Swarm-SLAM's ROS 2 back-end and decide whether to port) or Phase 5 (report and ablations).

## 5d. Phase 4: what Swarm-SLAM's back-end really does, and re-test under it

**Source read.** `cslam/src/back_end/decentralized_pgo.cpp` (926 lines) and `decentralized_pgo.h` in github.com/lajoiepy/cslam, commit `fccf887` (10 Apr 2025), plus `config/cslam/example.yaml`. (The `MISTLab/Swarm-SLAM` repo is only a wrapper whose `cslam.repos` points to this one.) We did not run the ROS 2 nodes in the sandbox; the offline replay uses the same factors and solver call.

### 5d.1 How the back-end works (checked in the code)
| Fact | Where | Consequence for our work |
|---|---|---|
| A wall timer starts an optimization every `pose_graph_optimization_start_period_ms` (500 ms in the example config) whenever the state is IDLE and odometry exists. No test for new closures. | `optimization_callback`, lines 544-553; example.yaml line 35 | Optimizations repeat on an unchanged graph. In our GRACO run, 70 optimizations were logged (`total_pgo_time` 70,967 ms) and **31 of them re-solved a graph identical to the previous one** (726 vertices, 725 edges, no inter-robot closure) before robots 1 and 2 joined; during the multi-robot phase every one added closures (22, 23, 27, 31, 35, 39). The idle repeats are partly because our robots were started late, so this is an upper bound on redundant solves |
| Each optimization solves the whole aggregated graph from scratch (`std::async`), no warm start from the previous result. Last solve in our GRACO run: 11.2 s (`latest_pgo_time`) | `start_optimization`, lines 829-856; log.csv | A cheap tier between solves has something to save |
| Initial values = every robot's **own odometry poses**, not aligned to one frame | `aggregate_pose_graphs`, lines 566-ff (`estimates->insert(*odometry_pose_estimates_)` and neighbours' value messages) | The real start is our "raw" start (identity transforms), not the chain start used in Phases 1-3 |
| Solver = `gtsam::GncOptimizer` with **default** `GncParams` (LM inside, TLS loss); **no known inliers** | `optimize`, lines 797-827 | Odometry and intra-robot factors can be down-weighted too. Our harness declared them known inliers (Phases 1-3), which is **more protective than the real system** |
| Inter-robot closures are accepted by the front-end (registration inliers threshold) and added with fixed noise (sigma 0.01 rot, 0.1 trans); there is **no consistency/outlier filter** before the solve | `inter_robot_loop_closure_callback`, lines 290-320 | Idea 2 has an empty slot to fill; PCM is not in Swarm-SLAM |
| Prior on the first pose of own robot with the default noise model | `start_optimization` | Our 1e-6 prior is stricter, which only fixes the gauge |

### 5d.2 Re-test of Phases 1 and 2 with the real configuration (`phase4.py`, `phase4c.py`, `out_phase4*.json`, `sum4.py`, `sum4c.py`)
Same injected wrong closures as before (right measurement, wrong keyframe 30-300 away), 10 trials (starts) / 8 trials (filters) per cell, GNC without known inliers. Success is judged by joint ATE vs GPS because the clean reference itself changes under this config (see caveats).

**Starts (Idea 1)**

**KITTI**, median joint ATE vs GPS (m), real GNC config (k = wrong closures added to 4 real; k=0 is the clean run):

| start | k=0 | k=1 | k=2 | k=4 |
|---|---|---|---|---|
| raw | 27.8 | 105.9 | 101.9 | 162.9 |
| chain | 16.4 | 105.9 | 102.2 | 171.7 |
| stage1 | 27.8 | 105.9 | 119.4 | 173.9 |

**GRACO** (k wrong closures added to 39 real):

| start | k=0 | k=5 | k=10 | k=20 |
|---|---|---|---|---|
| raw | 20.5 | 63.7 | 102.3 | 122.5 |
| chain | 20.5 | 58.1 | 90.2 | 107.3 |
| stage1 | 20.5 | 59.7 | 87.3 | 112.9 |

**Filters (Idea 2) followed by the real GNC**

**KITTI**, median joint ATE vs GPS (m) after the real GNC config, 8 trials per cell (precision / recall of the filter in brackets):

| filter | k=1 | k=2 | k=4 |
|---|---|---|---|
| none | 111.2 (0.80/1.00) | 135.6 (0.67/1.00) | 172.7 (0.50/1.00) |
| PCM_eps20 | 11.5 (1.00/0.78) | 11.5 (1.00/0.81) | 11.5 (1.00/0.75) |
| PCM_eps100 | 16.3 (1.00/1.00) | 16.3 (0.97/1.00) | 13.9 (0.91/1.00) |
| S1GNC_s50 | 11.5 (1.00/0.75) | 11.5 (1.00/0.75) | 11.5 (1.00/0.75) |

**GRACO**, median joint ATE vs GPS (m) after the real GNC config, 8 trials per cell (precision / recall of the filter in brackets):

| filter | k=5 | k=10 | k=20 |
|---|---|---|---|
| none | 87.9 (0.89/1.00) | 93.0 (0.80/1.00) | 105.3 (0.66/1.00) |
| PCM_eps20 | 19.6 (1.00/0.74) | 43.9 (1.00/0.72) | 31.9 (1.00/0.74) |
| PCM_eps100 | 40.0 (0.96/0.96) | 39.7 (0.93/0.96) | 37.0 (0.88/0.95) |
| S1GNC_s50 | 20.9 (0.99/0.57) | 20.9 (0.98/0.56) | 22.0 (0.96/0.53) |

### 5d.3 Findings
1. **Under the real configuration a handful of wrong closures breaks the map.** Without a filter, ATE rises from 16-20 m (clean) to 88-173 m with wrong closures on both datasets, and GNC keeps wrong closures while dropping 10-30 odometry/intra-robot factors (`local_dropped` in the JSON). With our known-inlier harness this did not happen, so **Phases 1-3 understate the problem**.
2. **A pre-filter is worth a lot under the real configuration.** KITTI: 11.5 m with PCM ε=20 or our filter vs 111-173 m without. GRACO: 20.9-22.0 m with our filter vs 88-105 m without.
3. **The start still does not rescue GNC.** raw, chain and stage1 give similar ATE once wrong closures are present (e.g. GRACO k=10: 102 / 90 / 87 m in our runs, 75 / 75 / 75 m in the user's re-run). On the clean runs all three agree on GRACO (20.5 m). On clean KITTI the raw start ends at 27.8 m against 16.4 m for chain (final cost 763 vs 24): a different local minimum, so the start can matter on a 4-closure set. The robust Stage 1 start ended at 27.8 m in our sandbox but at 16.4 m on the user's PC (different GTSAM build), so that result depends on the GTSAM version and is not a finding.
4. **Our consensus filter and PCM are indistinguishable downstream at these trial counts.** Filter quality reproduces on both machines (S1GNC_s50 recall 0.53-0.75 at precision >= 0.98; PCM eps20 recall 0.73-0.94 at precision 1.0). Downstream, our sandbox run (8 trials) had S1GNC ahead on GRACO (20.9-22.0 m vs PCM eps20 31.9-43.9 m), but the user's re-run (3 trials, different draws) had PCM eps20 slightly ahead (19.3-19.8 m vs 20.1-23.6 m). The ordering flips between runs, so no claim is made. What is stable: PCM eps100 is worse on GRACO (30-49 m, it lets wrong closures through), and every filter beats no filter by 4-10x.
5. **Redundant solves are real** (5d.1): the timer re-solves unchanged graphs. A trigger that starts a full solve only when new closures have arrived, with the cheap Tier 1 estimate in between, is a measured improvement opportunity for the schedule (Phase 3).

### 5d.4 Caveats
* Offline replay, not the ROS 2 system. Real front-end verification means wrong closures are rarer than our injections (20-50% in the most extreme cells).
* Under the real config the clean reference solution is itself unstable on GRACO (GNC drops 15 of 39 closures and 4-5 local factors); the "dev from clean solution" metric of Phases 1-2 is therefore not used here, only ATE vs GPS (noisy at the metre level).
* Eight to ten trials per cell, medians reported; one dataset per size class.
* Medians over 3-8 trials move by several metres between runs (see 5e); only differences of several times are treated as real.

### 5d.5 Phase 3 repeated with the real GNC configuration (`P3_REAL=1 python3 phase3.py 1 10`, `out_phase3_real.json`)
Tier 2 = GNC without known inliers; everything else as in 5c. One clean replay and one replay with 10 wrong closures (one seed).

| scenario | policy | compute (s) | full solves | final ATE (m) | final dev vs full-every-closure (m) |
|---|---|---|---|---|---|
| clean | full_every1 | 126.0 | 39 | 20.50 | 0.00 |
| clean | twotier_5 | 26.3 | 8 | 20.50 | 0.00 |
| clean | twotier_10 | 13.8 | 4 | 20.50 | 0.00 |
| clean | tier1_only | 0.3 | 0 | 16.84 | 78.83 |
| clean | full_end | 3.0 | 1 | 20.50 | 0.00 |
| 10 wrong added (1 seed) | full_every1 | 771.2 | 49 | 71.35 | 0.00 |
| 10 wrong added (1 seed) | twotier_5 | 173.7 | 10 | 71.35 | 0.00 |
| 10 wrong added (1 seed) | twotier_10 | 87.7 | 5 | 71.35 | 0.00 |
| 10 wrong added (1 seed) | tier1_only | 0.4 | 0 | 20.17 | 108.02 |
| 10 wrong added (1 seed) | full_end | 21.3 | 1 | 71.35 | 0.00 |

* Compute drops 4.7-8.8x as before (clean 126 s -> 26 / 14 s; with wrong closures 771 s -> 174 / 88 s) and the final solution is identical to solving at every closure.
* With wrong closures the **full GNC solution itself is poor** (ATE 71 m), while the Tier 1 robust transform placement alone gives 20.2 m against GPS. Tier 1 only places each robot rigidly (it does not refine trajectories), so this is not a like-for-like win, but it shows the cheap robust tier is the more reliable of the two here, which supports using Tier 1 (and its weights) as the consensus filter in front of the full solve.
* Single seed: treat as indicative.

## 5e. Reproduction on the user's PC (2 Dec 2026, `backend_run.zip`, `./run_all.sh quick`)

Same scripts and bundled snapshots, run on the user's Legion 5 laptop (system Python, numpy 1.26.4, networkx 3.4.2, a different GTSAM build from the sandbox's 4.3.0). Quick mode: 4 trials (phases 1b, 2), 3 trials (phases 4, 4c), phase 3 with one wrong-closure scenario. Output pasted from `./summarize.sh` and a short script; raw files stay on the user's machine.

| Check | Sandbox | User's PC | Verdict |
|---|---|---|---|
| Phase 0: GNC ATE KITTI / GRACO | 11.53 / 19.05 m | 11.53 / 19.05 m | identical |
| Phase 0: GNC solve time KITTI / GRACO | 0.9 / 4.2 s | 1.2 / 4.2 s | same speed |
| Phase 4, no filter, real solver, with wrong closures | KITTI 111-173 m, GRACO 88-105 m | KITTI 122-178 m, GRACO 94-126 m | reproduced |
| Phase 4c, any filter then real solver | 11.5-22 m | 11.5-28 m (KITTI), 19-24 m (GRACO, PCM eps20 / S1GNC) | reproduced |
| Phase 2: filter recall, GRACO PCM eps5 / eps20 / eps100, S1GNC_s50 | 0.56 / 0.73 / 0.95 / 0.54-0.56 | 0.56 / 0.73-0.74 / 0.94-0.97 / 0.53-0.55 | reproduced |
| Phase 3 clean (known-inlier Tier 2): full every closure / every 5th / every 10th | 129 / 30 / 16 s | 135 / 28 / 14 s | 4.8x / 9.4x, same final 19.03 m |
| Phase 3 with 10 wrong closures (same seed), real Tier 2: full / every 5th / every 10th | 771 / 174 / 88 s (1 seed) | 861 / 196 / 99 s | 4.4x / 8.7x, final identical |

Differences found (each is recorded as a caveat above):
* Robust Stage 1 start on clean KITTI: 27.8 m (sandbox) vs 16.4 m (user's PC). GNC outcome on a 4-closure set depends on the GTSAM build.
* Full GNC with 10 wrong closures (real config): ATE 71.4 m (sandbox) vs 67.2 m (user's PC). Tier 1 alone: 20.2 m vs 16.8 m (the user's value equals its clean value, i.e. the robust transform solve rejected all ten wrong closures for that seed).
* Our filter vs PCM ordering on GRACO flips between runs (5d.3 item 4).
* Medians over 3 trials differ from 8-trial medians by several metres on KITTI (e.g. PCM eps100 at k=2: 16.3 m vs 27.9 m).

The pattern holds on both machines: wrong closures break the real solver, a pre-filter removes most of the damage, the start does not matter once wrong closures are present, and the two-tier schedule cuts full-solve compute 4-9x without changing the final map.

## 5f. Live runs in the ROS 2 back end (GRACO and KITTI 08, Nov-Dec 2026)

**Question.** Do the filter (Idea 2) and the skip-idle rule (live form of Idea 3) work inside the running Swarm-SLAM back end, and what does a wrong inter-robot closure do to the stock back end?

**Patch.** An experiment patch to `decentralized_pgo.cpp`, switched on by environment variables, so the same build runs stock or modified: `CSLAM_INJECT` (inject wrong inter-robot closures), `CSLAM_FILTER` and `CSLAM_FILTER_EPS` (max-clique closure filter, eps 20), `CSLAM_SKIP_IDLE` and `CSLAM_SKIP_IDLE_MAX_S` (skip a full solve when the graph is unchanged). It logs `[EXP]` lines. It is an experiment patch, not a clean integration.

**Metrics.** Joint ATE vs GPS (one rigid alignment, all robots); inter-robot closures in the final graph; total solver time (`total_pgo_time`); idle solves per minute (a solve on a graph identical to the previous snapshot, counted after the graph last changed; script `idle_stats.py`).

| Run | Settings | Closures in graph | Error (m) | Solver time (s) | Idle solves/min |
|---|---|---|---|---|---|
| A | GRACO baseline | 87 | 19.44 | 327 | 6.0 |
| E | GRACO baseline, repeat | 90 | 19.60 | 351 | 6.0 |
| B2 | GRACO, 10 wrong closures | not recorded | 59.30 | 498 | 2.4 |
| C | GRACO, 10 wrong + filter | 74 | 19.51 | 224 | 6.0 |
| D | GRACO, skip idle | 83 | 22.88 | 151 | 1.5 |
| F | GRACO, 10 wrong + filter + skip | 75 | 18.99 | 319 at 25 min | 1.9 |
| K1 | KITTI baseline | 2 | 12.96 | 145 | no idle phase |
| K-B | KITTI, 2 wrong closures | 5 | 120.97 | 424 | no idle phase |
| K2 | KITTI, 2 wrong + filter + skip | 3 | 13.54 | 223 | 1.9 |

B2 ran 100 optimizations; its last solve took 19.3 s against 4.2 s for the baseline. K-B's last solve took 32.1 s against 11.2 s for K1.

### Findings
1. **Wrong closures break the stock back end live.** 10 wrong closures raise GRACO error from 19.4 to 59.3 m; 2 wrong closures raise KITTI error from 13.0 to 121.0 m.
2. **The filter repairs it.** GRACO 59.3 to 19.5 m (run C) and 18.99 m with skip as well (run F); KITTI 121.0 to 13.5 m (K2). In run F the filter log read: 100 closures in, 75 kept, all 10 injected wrong closures removed (`injected present 10, kept 0`). In K2 it kept 3 of 5.
3. **Skip-idle cuts idle re-solves.** From 6.0 per minute (A, E, C) to 1.5 (D) and 1.9 (F, K2), without a clear accuracy cost (D is 22.88 m against 19.4-19.6 m for the baselines; one run, so not a conclusion).
4. **Baseline repeatability.** A and E agree within 0.16 m in error and 3 closures.

### Caveats
* **Whole-run solver time is not a reliable saving.** The apparent drop (327 s to 151 s for D) mostly reflects different run lengths; only the idle-solve rate is a valid comparison.
* Each live configuration ran once, apart from the GRACO baseline (A, E).
* The filter needs more real closures than wrong ones: on KITTI it had 3 against 2, and on GRACO it also dropped 15 real closures.
* GRACO robot 1 reached robot 0's optimized graph in only 1 of 161 snapshots; robot 1 overlaps only robot 2 and shares closures with it. So GRACO results mostly cover two robots. The root cause is not found.
* Bandwidth was not measured; these changes save compute and protect accuracy, not bytes.

**Deliverables.** Two Claude Docs (a detailed documentation and a 6-page report) and a 15-slide deck cover these runs.

## 6. How to reproduce

```
cd /home/claude/backend
python3 baselines.py                 # Phase 0 baselines
python3 phase1a.py                   # clean-data comparison of starts
python3 phase1b.py kitti 15 1,2,4    # stress test, args: dataset trials rates
python3 phase1b.py graco 15 5,10,20
```
Inputs are the saved snapshots listed in section 3 (paths are set at the top of each script). Requires `gtsam` (Python) and numpy.

## 7. Files

Phase 2 files: `filters.py`, `phase2.py`, `phase2b.py`, `phase3.py`, `out_phase3.json`, `out_phase2_*.json`, `out_phase2b_*.json`, `sum2b.py`. Run: `python3 phase2.py kitti 15 1,2,4`, `python3 phase2.py graco 15 5,10,20`, same for `phase2b.py`.


| File | Purpose |
|---|---|
| `common.py` | g2o/GPS parsing and Umeyama alignment (from earlier analysis) |
| `harness.py` | Dataset class, GPS mapping, metrics, LM and GNC solvers, chain start |
| `stage1.py` | Starts A, B, C1, C2 |
| `baselines.py`, `phase1a.py`, `phase1b.py` | experiments (1b logs: `p1b_*.log`) |
| `out_*.json` | raw results |

## 8. Limitations (so far)

* Phases 1-3 used a harness that protected odometry from GNC (known inliers); Phase 4 re-tests with the real configuration. Where they disagree, trust 5d.

* Two datasets, one run each, 4 and 39 real closures: small.
* GPS is the only reference and is noisy at the scale of the closure test.
* Timing is from a shared sandbox CPU.
* Injected wrong closures are one kind of aliasing (right measurement, wrong keyframe); real aliasing may differ.
* Wheelchair data not yet usable.

## 9. Open items

* Phase 2: done (section 5b). Consensus filter did not beat PCM.
* Phase 3: done (section 5c).
* Phase 4: done (section 5d): Swarm-SLAM back-end read, real configuration re-tested.
* Phase 5: back-end addendum PDF written (`Backend_Addendum_MR2026.pdf`).
* Done (section 5f): the filter and the skip-idle rule were ported as an env-var experiment patch and tested live on GRACO and KITTI.
* Open: replace the env-var patch with proper configuration parameters; measure bandwidth together with the front end; test where wrong closures outnumber real ones; repeat each live configuration; test on closures with real (not injected) aliasing; wheelchair two-session data still has no accepted closures.
* Port to Swarm-SLAM's ROS 2 back-end only if the offline results justify it (its back-end source has not been read yet).
