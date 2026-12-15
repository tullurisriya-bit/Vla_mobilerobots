# Safety Layer for VLA-Based Wheelchair Navigation (OmniVLA + WHILL CR2)

Research project at the **Suzuki Lab, Nagoya University** (JUACEP exchange program), supervised by Prof. Hiroyuki Okuda.

**VLA models have no built-in obstacle avoidance and no automatic goal stopping.** This repository deploys **OmniVLA-7.5B** on a **WHILL Model CR2** powered wheelchair and adds a lightweight **safety layer on top of it**, with **no retraining and no change to the VLA model**.

| | |
|---|---|
| **Hard-path obstacle avoidance** | **0% → 100%** (baseline → MPPI) |
| **Real-robot trials** | **72** (4 variants × 2 goal types × 3 path conditions × 3 repetitions) |
| **Gradient MPC vs. basic MPPI** | **~4× faster** completion (51 s vs 214 s) at comparable safety |

Full write-up: [`docs/JUACEP_Research_Report.pdf`](docs/JUACEP_Research_Report.pdf) · Demo video (2× speed): [`demo/nagoya-demo.mp4`](demo/nagoya-demo.mp4)

---

## What the safety layer does

OmniVLA outputs raw velocity commands with no awareness of obstacles. The safety layer sits between OmniVLA and the wheelchair motor driver:

1. Subscribes to OmniVLA velocity commands (`/omnivla/joy`) and the Velodyne LiDAR point cloud.
2. Filters the point cloud (z between -0.1 m and 1.5 m, range up to 10 m) and transforms it into the odometry frame using KISS-ICP odometry and TF2.
3. Computes a **safe velocity** that stays close to OmniVLA's intent while keeping away from obstacles, and publishes it to the WHILL controller (`/whill/controller/joy`).
4. Stops the chair automatically when an **ArUco marker** on the goal (DICT 5X5 50, ID 0, 10 cm) is within the stop radius.

OmniVLA runs at about 1 Hz and the safety layer at 10 Hz. The safety layer caches the latest VLA command between updates and stops the robot if no command arrives for 0.5 s, so it can react to sudden obstacles even between VLA updates.

![Two-computer workflow](docs/images/fig1_two_computer_workflow.png)
![System architecture](docs/images/fig2_system_architecture.png)

### Variants compared

| Variant | Description | Script |
|---|---|---|
| **V1** | OmniVLA only (unsafe baseline) | - |
| **V2** | MPPI safety layer, basic parameters | [`src/MPPI1_NODE.py`](src/MPPI1_NODE.py) |
| **V3** | MPPI safety layer, tuned parameters | [`src/MPPI2.py`](src/MPPI2.py) |
| **V4** | Gradient-based MPC (Adam optimizer, warm-started) | [`src/MPC.py`](src/MPC.py) |

Shared cost: `J = w_obs * max(0, r - d_min)^2 + w_goal * [(v - v_omni)^2 + 0.5 (w - w_omni)^2]`, with unicycle dynamics and limits v in [-0.5, 0.5] m/s, w in [-1.0, 1.0] rad/s.

* **MPPI:** 1000 sampled trajectories per cycle, soft-minimum weighted average.
* **Gradient MPC:** one trajectory optimized with 15 Adam steps per cycle (learning rate 0.05), warm-started from the previous solution.

---

## Results (72 real-robot trials)

| Variant | Easy (img / lang) | Moderate (img / lang) | Hard (img / lang) | Avg time |
|---|---|---|---|---|
| V1 Baseline | 100% / 67% | 100% / 33% | 0%* / 0%* | 26 s |
| V2 MPPI basic | 100% / 100% | 0% / 0% | 100% / 100% | 214 s |
| V3 MPPI tuned | 100% / 100% | 0% / 0% | 100% / 100% | 153 s |
| V4 Gradient MPC | 100% / 100% | 67% / 0% | 100% / 67% | 51 s |

\*Baseline reached the goal on the hard path but hit the obstacle, so it counts as a failure.

![Completion time and hard-path success](docs/images/fig3_time_and_hard_path_success.png)

**Takeaways**
* MPPI is safer but slower. Gradient MPC is faster and smoother but less conservative (occasional close calls on hard-path language-goal trials).
* Tuning MPPI (V3) cut completion time by 28% versus V2.
* Moderate (curved) paths were weak for every variant because OmniVLA mostly homes in a straight line toward the goal image.

More detail: [`docs/RESULTS.md`](docs/RESULTS.md)

![RViz2 results](docs/images/fig4_rviz_results.png)

---

## Limitations

* **Embodiment gap:** OmniVLA was not trained on wheelchair data.
* **Language goals** were unreliable on curved paths.
* **Static obstacles only.** Moving obstacles were not tested.
* **Odometry drift** in KISS-ICP over long sessions caused occasional avoidance failures.
* **Slow recovery** back to the goal path after avoiding an obstacle.

## Future work

* Wheelchair-specific VLA fine-tuning
* Dynamic obstacle handling
* Post-obstacle recovery
* Hybrid MPPI + MPC

---

## Repository structure

```text
├── README.md
├── demo/nagoya-demo.mp4          # safety layer on the real WHILL (2x speed)
├── docs/
│   ├── JUACEP_Research_Report.pdf
│   ├── RESULTS.md
│   └── images/
└── src/
    ├── MPPI1_NODE.py             # V2: MPPI safety layer + ArUco goal stop
    ├── MPPI2.py                  # V3: tuned MPPI
    ├── MPC.py                    # V4: gradient-based MPC
    ├── OmniVLA/                  # OmniVLA source (original authors)
    ├── omnivla_ros/              # ROS2 wrapper around OmniVLA
    ├── ros2_whill/               # WHILL ROS2 driver
    └── ros2_whill_interfaces/
```

## Setup and running

**Requirements:** Ubuntu 22.04, ROS2 Humble, Python 3.10, CUDA GPU (for OmniVLA on the workstation).

**Build the ROS2 workspace**

```bash
cd ~/ros2_ws
colcon build
source install/setup.bash
```

**GPU workstation:** run OmniVLA, which publishes to `/omnivla/joy`

```bash
ros2 run omnivla_ros omnivla_node
```

**Robot laptop:** KISS-ICP odometry, then a safety layer node (as used in the experiments, inside a Pixi ROS2 environment)

```bash
# Terminal 1: LiDAR odometry
pixi run bash -c "source install/setup.bash && ros2 launch kiss_icp odometry.launch.py topic:=/velodyne_points visualize:=false"

# Terminal 2: pick one safety layer
pixi run python src/MPPI1_NODE.py     # V2
pixi run python src/MPPI2.py          # V3
pixi run python src/MPC.py            # V4
```

**Dependencies used by the safety nodes (not part of this repo):**
* `pi_mpc` (MPPI library) from https://github.com/kohonda/mppi_playground
* [KISS-ICP](https://github.com/PRBonn/kiss-icp) for LiDAR odometry

**Model checkpoints are not in this repository** (too large for GitHub). Download them from the official OmniVLA instructions and place them in `src/OmniVLA/` (`omnivla-original/`, `omnivla-original-balance/`, `omnivla-finetuned-cast/`).

## Credits

* **OmniVLA** by the OmniVLA authors: https://github.com/NHirose/OmniVLA
* **MPPI library** `pi_mpc` from [kohonda/mppi_playground](https://github.com/kohonda/mppi_playground)
* **KISS-ICP** (LiDAR odometry), **WHILL ROS2 driver** (`ros2_whill`)
* Safety layer, experiments and write-up by **Sai Sriya Tulluri** (NYU Tandon) at the Suzuki Lab, Nagoya University, with thanks to Prof. Hiroyuki Okuda and TA Kada Aiki.

Please refer to the licenses of the original OmniVLA and WHILL repositories for their code.
