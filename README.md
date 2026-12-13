# BCN eMotorsport LTV-MPC

High-level autonomous controller developed for the BCN eMotorsport Formula Student car and used during the **2025 Formula Student competitions**. This ROS 1 C++ package implements a Linear Time-Varying Model Predictive Controller (LTV-MPC) that follows the trajectory produced by the autonomous planner and generates steering and longitudinal commands for the vehicle.

The controller sits above the vehicle dynamics control layer. It receives the planned path and estimated vehicle state, predicts the car's motion over a finite horizon, solves a constrained optimization problem, and sends commands to the shared lower control layer that ultimately drives the four motors and steering system.

## Technical report

The report [*LTV-MPC for Steering Control in Autonomous Racing*](doc/LTV_MPC.pdf) is a central part of this project. It documents the motivation, mathematical formulation, implementation, and validation of the controller, including the linear time-varying dynamic bicycle model, trajectory-reference generation, prediction model, quadratic optimization problem, steering dynamics, and tuning process.

The report provides the theoretical and engineering context behind the implementation in this repository and explains why an LTV-MPC architecture was selected for high-frequency steering control in autonomous Formula Student racing.

## System overview

```text
planned trajectory + vehicle state + velocity profile
                         |
                         v
                  reference selection
                         |
                         v
              linear time-varying model
                         |
                         v
               constrained MPC solver
                         |
                         v
              steering + motor command
                         |
                         v
              lower vehicle control layer
```

The nearest point on the planner trajectory is found with a KD-tree. A sequence of future references is then selected according to the velocity profile, the vehicle model is linearized along the prediction horizon, and the resulting quadratic program is solved with HPIPM. Steering-rate and steering-angle constraints are included in the optimization, while a final safety stage limits the published command.

## Repository contents

### Controller

- `include/mpc.hh` and `src/mpc.cpp` — main MPC implementation: ROS callbacks, reference selection, model construction, prediction matrices, optimization, command publication, and visualization.
- `src/main.cpp` — ROS node entry point, dynamic-reconfigure callback, and shutdown handling.
- `include/utils/solver.hh` and `src/utils/solver.cpp` — HPIPM quadratic-program interface, bounds, and Eigen-to-solver data conversion.
- `include/utils/kdtree.h` — KD-tree used to locate the car on the planned trajectory efficiently.
- `include/utils/params.hh` and `src/utils/params.cpp` — controller and vehicle-parameter loading.
- `include/utils/vis_tools.hh` and `src/utils/vis_tools.cpp` — RViz markers for predicted and reference trajectories.

### Configuration

- `cfg/dynamic.cfg` — runtime tuning parameters exposed through ROS dynamic reconfigure.
- `params/dyn.yaml` — base dynamic-controller tuning.
- `params/dyn_accel.yaml` — acceleration-event configuration.
- `params/dyn_trackdrive.yaml` — trackdrive/autocross configuration.
- `params/params.yaml` — general controller and vehicle parameters.
- `launch/acceleration.launch`, `autoX.launch`, and `trackdrive.launch` — event-specific ROS launch files.
- `CMakeLists.txt` and `package.xml` — catkin build and ROS dependency definitions.

### Development and validation

- `test/analysis/` — Python and notebook analysis of heading continuity and controller behavior.
- `test/benchmarks/` — C++ sources used to benchmark matrix and model calculations.
- `test/data/` — recorded reference, state, and optimized-control vectors.
- `test/mtlb/` — MATLAB reference implementation and parameter scripts used for validation.

## Acknowledgements

Developed as part of the BCN eMotorsport Formula Student autonomous-driving project. This repository is an engineering archive of the high-level controller used with the team's planning, estimation, and lower-level vehicle-control systems.
