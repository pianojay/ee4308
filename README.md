# NUS EE4308: Autonomous Robot Systems

Coursework from my **Spring 2025 exchange at the National University of Singapore**, while studying at KAIST. EE4308 brought together mobile-robot navigation, motion control, sensor fusion, and autonomous behavior through ROS 2 labs and team projects.

This repository preserves the implementation history for two projects: a TurtleBot navigating a mapped environment and a simulated drone carrying out a waypoint-following mission. It is a personal coursework record containing team work and course-provided infrastructure.

## Explore the two projects

| Branch | Project | Main ideas |
| --- | --- | --- |
| [`main`](https://github.com/pianojay/ee4308/tree/main) | Lab 1 / Project 1, team 05: TurtleBot navigation | Nav2 planner/controller plugins, A* grid search, Savitzky-Golay path smoothing, and regulated pure pursuit |
| [`proj2`](https://github.com/pianojay/ee4308/tree/proj2) | Lab 2 / Project 2, team 12: drone simulation | Mission state machine, lookahead-based path following, and Kalman-filter state estimation from simulated sensors |

### Project 1: from a grid path to robot motion

The planner searches an occupancy grid using eight-direction A* and smooths the resulting path with a Savitzky-Golay filter. The controller follows that path using pure pursuit with heuristics for curvature, obstacle proximity, lookahead distance, and goal alignment.

The course work included simulation and a physical TurtleBot3 demonstration. The accompanying team report discussed Theta* as an alternative; the preserved final planner uses A* with smoothing. This distinction matters when reading the earlier planning notes.

Start with the [`ee4308_turtle` implementation](src/ee4308_turtle), [Project 1 manual](docs/proj1.md), and [Lab 1 manual](docs/lab1.md).

### Project 2: behavior, control, and estimation

The second project coordinates a simulated drone and a moving TurtleBot. A finite-state behavior node selects mission goals, a controller follows the requested path, and an estimator predicts and corrects the drone state using IMU, GPS, sonar, magnetometer, and barometer measurements under the course's simplified dynamics.

The retained project work includes sensor-noise investigation and multiple implementation variants. The report discussed limitations in altitude estimation; this repository should not be read as a claim of a fully validated flight system.

Start with the [`proj2` branch](https://github.com/pianojay/ee4308/tree/proj2), its [drone implementation](https://github.com/pianojay/ee4308/tree/proj2/src/ee4308_drone), [Project 2 manual](https://github.com/pianojay/ee4308/blob/proj2/docs/proj2.md), and [Lab 2 manual](https://github.com/pianojay/ee4308/blob/proj2/docs/lab2.md).

## Repository guide

- [`src/ee4308_bringup`](src/ee4308_bringup): launch files, robot descriptions, maps, and parameters for Project 1. The corresponding Project 2 setup is on `proj2`.
- [`src/ee4308_turtle`](src/ee4308_turtle): Project 1 navigation plugins.
- [`src/ee4308_core`](src/ee4308_core): shared course utilities.
- [`docs/`](docs): course manuals, lab answer sheets, and tips for the selected branch.
- [`mylog_important/`](mylog_important): retained sensor logs and analysis files.
- [Original Project 1 team planning notes](docs/history/project-1-team-notes.md): the former root README, preserved as a dated project record. Its deadlines and TODOs describe the 2025 work.

## Historical environment

The course materials target **Ubuntu 22.04 and ROS 2 Humble**, using Nav2 for the TurtleBot work and Gazebo for simulation. Project 2 also uses the drone simulator referenced in its lab manual. Follow the manual on the branch you are using for dependencies and launch instructions; switch branches before following a different project's setup.

The documentation update preserves the existing implementation. Builds, simulations, hardware behavior, and historical report results have not been rerun or revalidated as part of this update.

## Course source and attribution

The course framework, starter code, and manuals originate from **Lai Yan Kai / NUS**, available in [`LaiYanKai/ee4308`](https://github.com/LaiYanKai/ee4308). The relevant historical upstream branches are [`proj1`](https://github.com/LaiYanKai/ee4308/tree/proj1) and [`proj2`](https://github.com/LaiYanKai/ee4308/tree/proj2); newer course editions use other branches.

The local March and April 2025 team reports and retained course materials informed this project overview. The implementations include contributions from project teammates; this personal repository does not imply sole authorship. Existing upstream copyright notices and third-party attributions remain applicable.
