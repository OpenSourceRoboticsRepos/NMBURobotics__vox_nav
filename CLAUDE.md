# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

## Overview

vox_nav is a ROS 2 navigation framework for outdoor mobile robots on rough, uneven terrain
(NMBU). It accompanies the IROS 2022 paper *Elevation State-Space: Surfel-Based Navigation in
Uneven Environments for Mobile Robots* (Atas, Cielniak, Grimstad). The paper's contribution is an
OMPL state space (`ompl::base::ElevationStateSpace`, SO2 x R^4 [x, y, z, v]) whose states are
sampled on/near "elevated surfels" (traversable ground patches lifted by `node_elevation_distance`)
so sampling-based planners search only over the drivable terrain surface instead of SE2 (fixed
height) or SE3 (free 3D).

This checkout is branch `humble` at `1d66004` (2024-06-23). The paper-era code lived on the
`foxy` branch (~Feb 2022, commit `715597d`), which needs CUDA/cupoch, Drake, ACADO and casadi; the
Elevation state space was refactored in Jan 2023 ("Elevation SS -> RealVector state space").

## Packages (colcon, ament_cmake)

- `vox_nav_msgs` - messages/services/actions (`GetTraversabilityMap`, `ComputePathToPose`, ...).
- `vox_nav_utilities` - helpers and **`src/elevation_state_space.cpp`** (state space, surfel
  state sampler, `OctoCostOptimizationObjective`); `planner_benchmarking_node` (OMPL benchmark,
  SE2/Dubins/Reeds/SE3 only).
- `vox_nav_map_server` - `map_manager` (GPS-georeferenced, needs robot_localization `/fromLL`),
  `map_manager_no_gps`, `osm_map_manager`. Loads a PCD, builds an octomap, computes surfels and
  traversability costs, serves `get_traversability_map`.
- `vox_nav_planning` - `planner_server` (action `compute_path_to_pose`; start pose comes from TF
  `map -> base_link`) loading one pluginlib planner: `ElevationPlanner`, `OptimalElevationPlanner`,
  `ElevationControlPlanner`, `OSMElevationPlanner`, `SE2Planner`, `SE3Planner`, `PolyTunnelPlanner`.
- `vox_nav_control` (MPC via casadi/ACADO, Lyapunov), `vox_nav_navigators`, `vox_nav_bringup`
  (params, `maps/uneven_world.pcd`), `vox_nav_misc`, `vox_nav_waypoint_nav_clients`,
  `vox_nav_archived_packages`.

## Build

Upstream: vcs import `underlay.repos` (casadi, ACADO), build with colcon on Humble
(see `docker/Dockerfile`, which still targets Foxy + CUDA 11.4 + VNC desktop).
Minimal (planning only, CPU): `colcon build --packages-up-to vox_nav_planning vox_nav_map_server`
with apt `ros-humble-{pcl-ros,octomap,octomap-msgs,ompl,robot-localization,rviz-default-plugins,vision-msgs}`
and `libfcl-dev`.

## Docker (replication)

- `docker/Dockerfile` (upstream, Foxy/CUDA/VNC) kept untouched.
- `docker/Dockerfile.demo` - `ros:humble`, builds msgs/utilities/map_server/planning only, CPU.
- `docker/demo/run_demo.bash` - starts `map_manager_no_gps` on `uneven_world.pcd`, then runs
  `planner_server` with ElevationPlanner, SE2Planner, SE3Planner in turn; `plan_client.py` sends 5
  fixed start/goal queries (start via static TF), scores each path against the terrain
  (clearance = path z - terrain z), prints a table and `[demo] RESULT: PASS|FAIL`.
  Env: `PLUGINS`, `PLANNER` (OMPL planner, default PRMstar), `PLANNER_TIMEOUT`.

```bash
docker build -f docker/Dockerfile.demo -t osrr/nmburobotics__vox_nav:demo .
docker run --rm --name osrr_voxnav -e ROS_DOMAIN_ID=203 osrr/nmburobotics__vox_nav:demo
```

Gotcha: `planner_server` never completes/aborts a goal when planning fails, so clients must time out.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/nmburobotics__vox_nav:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/nmburobotics__vox_nav:demo osrr/nmburobotics__vox_nav:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
