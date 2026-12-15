# Experimental Results

## Setup
* **Robot:** WHILL Model CR2 powered wheelchair, Velodyne VLP-16 LiDAR, Intel RealSense D435i camera
* **Base model:** OmniVLA-7.5B (about 1 Hz on a GPU workstation); safety layer at 10 Hz on the robot laptop
* **Place:** indoor laboratory, Suzuki Lab, Nagoya University
* **Path conditions:** Easy (straight, no obstacle), Moderate (curved, left turn), Hard (straight, person standing in the way)
* **Goals:** image goal (photo of target chair) and language goal ("go to the chair")
* **Trials:** 72 = 4 variants x 2 goal types x 3 paths x 3 repetitions
* **Success:** reaches the goal without collision and stops automatically via ArUco detection

## Success rate and time

| Variant | Easy img | Easy lang | Mod img | Mod lang | Hard img | Hard lang | Avg time |
|---|---|---|---|---|---|---|---|
| V1 Baseline | 100% | 67% | 100% | 33% | 0%* | 0%* | 26 s |
| V2 MPPI basic | 100% | 100% | 0% | 0% | 100% | 100% | 214 s |
| V3 MPPI tuned | 100% | 100% | 0% | 0% | 100% | 100% | 153 s |
| V4 Gradient MPC | 100% | 100% | 67% | 0% | 100% | 67% | 51 s |

\*Reached the goal but hit the obstacle, so it is marked as a failure.

## Parameters

| Parameter | V2 | V3 | V4 (MPC) |
|---|---|---|---|
| Samples K | 1000 | 1000 | - |
| Horizon H | 20 | 25 | 25 |
| w_obs | 12.0 | 12.0 | 12.0 |
| w_goal | 1.0 | 1.5 | 1.5 |
| Obstacle radius r (m) | 0.6 | 0.6 | 0.6 |
| sigma_v / sigma_w | 0.1 / 0.3 | 0.2 / 0.3 | - |
| Lambda | 1.0 | 1.0 | - |
| Adam steps / learning rate | - | - | 15 / 0.05 |
| Goal stop radius (m) | 0.6 | 0.8 | 0.8 |

## Findings
1. The safety layer lifts hard-path success from 0% to 100% (MPPI) without retraining OmniVLA.
2. MPPI is conservative and reliable but slow (4-8x baseline time). Gradient MPC is about 4x faster than basic MPPI (51 s vs 214 s), with smoother motion.
3. Gradient descent can settle on a local solution when obstacles are placed symmetrically, which explains the close calls in V4 hard-path language trials.
4. Moderate curved paths failed for most variants: OmniVLA tends to drive straight at the goal image regardless of path curvature or the language instruction.
5. Image goals beat language goals on curved paths.
