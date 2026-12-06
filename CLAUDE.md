# CLAUDE.md

## What this is
STL-BOW / STLcBoT-KCBS (ICRA 2026, "Multi-Robot Trajectory Planning via Constrained Bayesian
Optimization and Local Cost Map Learning with STL-Based Conflict Resolution"). C++17 multi-robot
kinodynamic planner built on a vendored, extended OMPL (`ompl/`, incl. the multirobot module).
Two layers:
- Task planners (`--tp`): 0 KCBS (kinodynamic conflict-based search), 1 STLCBS (CBS whose
  conflicts are checked against an STL spec via STLRom), 2 PP (prioritized planning).
- Motion planners (`--mp`): 0 kinodynamic RRT, 1 BOW (constrained Bayesian optimization
  waypoint planner, uses limbo + NLopt).
Robots are unicycles in SE(2) (`include/DemoPropagateFunction.h`), obstacles/scenario in YAML.

## Build
Deps: CMake >= 3.27, Eigen3, yaml-cpp, Boost (system, filesystem, program_options,
serialization), NLopt (C++), FCL, CCD, and **limbo** (resibots, header-only) which is NOT in
the repo (gitignored). limbo's `experimental/bayes_opt/cboptimizer.hpp` must include
`limbo/limbo.hpp` first, and `USE_NLOPT` must be defined globally (see Dockerfile).
```
cmake -S . -B build -DCMAKE_CXX_FLAGS="-I/path/to/limbo/src -DUSE_NLOPT="
cmake --build build -j
```
Produces `build/STL_BOW_Lite` and `build/single_robot/STL_BOW_Lite_single_robot`.

## Run
`build/STL_BOW_Lite test/<scenario>.yaml --tp <0|1|2> --mp <0|1>` writes `spec_file.txt`
(STL spec, read back by STLCBS) and `plan.txt` (per robot rows `x y theta v w dt`) to the CWD,
prints `Total path length: <sum of trajectory durations>` and `Planning took <s>`.
`solver_time` in the YAML is the time limit; the number of robots is the length of `start`
(the `num_robots` field is only used for the STL spec). `run.sh`/`run_all.sh` wrap this
(+ matplotlib viz in `viz/`, analysis in `scripts/`). There are no unit tests; `test/` holds
scenario YAMLs (simple, circle, bugtrap, forest, wall; 2..50 robots) and `single_robot/test/`
two single-robot BOW scenarios.

## Architecture
- `main.cpp` CLI -> `src/MultiRobotPlanner.cpp` builds one OMPL control SpaceInformation per
  robot, then dispatches to `ompl/multirobot/control/planners/{kcbs,stlcbs,pp}`.
- BOW: `ompl/control/planners/bow/` (limbo CBOptimizer with ECI acquisition).
- STLRom: `ompl/multirobot/control/planners/stlcbs/STLRom` (built as libstlrom).
- Collision/validity: `include/DemoStateValidityChecker.h` (quad-tree + FCL).

## Docker (replication)
`Dockerfile` (ubuntu:24.04, apt deps, limbo pinned + patched, build). Default CMD runs
`docker/run_demo.sh`: 6 planner combos x {simple_4n, circle_4n, bugtrap_8n, forest_8n} x 3 runs
with solver_time 10 s (scenario copies, upstream untouched), summary table
(`docker/summarize.py`, `docker/plan_stats.py` for makespan / sum-of-costs), the single-robot BOW
test, a headless PNG of one plan (`docker/render_plan.py`), and `[demo] RESULT: PASS|FAIL`.
```
docker build --progress=plain -t osrr/airlab-uno__stlcbot-kcbs:demo .
docker run --rm --name osrr_stlbow --user $(id -u):$(id -g) -v $PWD/out:/out osrr/airlab-uno__stlcbot-kcbs:demo
```
Env knobs: ENVS, RUNS, SOLVER_TIME, PLANNERS. No GPU, no ROS.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/airlab-uno__stlcbot-kcbs:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/airlab-uno__stlcbot-kcbs:demo osrr/airlab-uno__stlcbot-kcbs:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
