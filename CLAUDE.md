# CLAUDE.md

## What this is

Simulation code for *FACT: Fast and Active Coordinate Initialization for Vision-Based Drone Swarms*
(Li, Zhao, et al., IEEE RA-L 2025, doi:10.1109/LRA.2024.3518101). Each drone of a swarm starts in
its own unknown frame. The drones take turns making active yaw rotations and short moves. They
exchange noisy bearing observations of each other and estimate the relative rotations
(SO(2) synchronization). The paper solves this as a semidefinite program with MOSEK; Levenberg-Marquardt
and Gauss-Newton (Ceres) solvers are the local-optimization baselines. Relative translations
are then recovered with a Hungarian assignment. The simulation and planner come from EGO-Planner-v2.

## Build (native)

Ubuntu 20.04, ROS Noetic, CUDA (for the depth renderer), Ceres, Armadillo, PCL, OpenCV, MOSEK 10.1:

    catkin_make -DMOSEK_DIR=$HOME/mosek/10.1/tools/platform/linux64x86

`src/uav_simulator/local_sensing/CMakeLists.txt` builds CUDA for `sm_75` only. Change the `-gencode`
line to match other GPUs (the Dockerfile does this on its copy).

## Run

    source devel/setup.bash
    roslaunch ego_planner swarmtakeoff.launch [solver_type:=SDP|LM|GaussNewton] [results_path:=...]
    cd results && python3 process_data.py      # MAE of relative rotations + solve time per solver
    roslaunch ego_planner rviz.launch           # optional visualisation

The SDP solver needs a MOSEK licence. LM and GaussNewton need none.

## Architecture

- `src/Utils/coordinate_init/`: the FACT method. `fact_initializer_fsm.cpp` holds the state machine
  (ROTATE / OBSERVE / SOLVE / MOTION / STOP), simulated noisy observations, the solvers (`SolveMySDP`:
  MOSEK Fusion SDP or a Ceres LM/dogleg), and `SolveTbyHungarian`. `fact_generate_goal.cpp` and
  `fact_random_init.cpp` handle active goal generation, and `HungAlgoSolver.cpp` does the assignment. The node
  appends per-drone estimates (`angle_result`, `angle_result_real`, time) to `results_path`.
- `src/planner/`: EGO-Planner swarm planner (`plan_manage`, `traj_opt`, `plan_env`, `path_searching`,
  `swarm_bridge` (UDP broadcast on 127.0.0.255), `drone_detect`).
- `src/uav_simulator/`: `fake_drone` (poscmd_2_odom), `local_sensing` (CUDA depth render),
  `map_generator` (random forest map), mockamap, so3 simulator/controller.
- `results/process_data.py`: evaluation script that reads `./result.txt`.
- The `*.xlsx` files contain the paper's simulated and real-world results (per-experiment MAE tables).

## Docker

- `Dockerfile`: `nvidia/cuda:11.1.1-devel-ubuntu20.04`, then ROS Noetic desktop, Ceres, and the MOSEK 10.1.22 binaries
  (fusion_cxx built). Its copy of the CUDA CMakeLists is set to sm_86, and the workspace is built with catkin_make. It runs as the non-root user `fact`.
- `docker/run_demo.bash [LM|GaussNewton|SDP]`: headless 6-drone run of `swarmtakeoff.launch` that waits
  until every drone has solved or logged its estimate, then runs `process_data.py`. It ends with
  `[demo] RESULT: PASS|FAIL`. Outputs go to `$FACT_RESULTS_DIR` (default: a temporary dir).

      docker build -t fact .
      docker run --rm --gpus all fact                                   # LM (default)
      docker run --rm --gpus all fact /ws/docker/run_demo.bash GaussNewton
      docker run --rm --gpus all -v /path/mosek.lic:/licenses/mosek.lic:ro \
          -e MOSEKLM_LICENSE_FILE=/licenses/mosek.lic fact /ws/docker/run_demo.bash SDP
