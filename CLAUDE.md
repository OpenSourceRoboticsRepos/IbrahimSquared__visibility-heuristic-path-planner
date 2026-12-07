# CLAUDE.md

## What this is

Implementation of *An Efficient Solution to the 2D Visibility Problem in Cartesian Grid Maps and
its Application in Heuristic Path Planning* (Ibrahim et al., ICRA 2024, arXiv 2403.06494).
Visibility is treated as a quantity transported over the grid by a linear first-order hyperbolic
PDE (upwind scheme); one O(n) single-pass sweep per quadrant around the light source gives a
[0,1] visibility field (binary polygon = field >= threshold). The visibility-heuristic planner
repeatedly picks the next light source (waypoint) inside the cumulative visible set by a
distance+visibility heuristic until the goal is visible above a threshold; the result is a
point-to-point path through the waypoints (`cameFrom` stores each cell's parent waypoint).

HEAD (2026-07, single squashed commit) postdates the paper and adds two optimised kernels
(row-optimised serial, OpenMP quadrant-parallel) and an O(N) candidate scan instead of a heap;
`computeVisibility_original()` is the paper-era kernel.

## Build

```sh
sudo apt install cmake g++ libsfml-dev          # SFML only for sf::Image load/save
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release   # -march=native -flto, OpenMP if found
cmake --build build -j3
ctest --test-dir build --output-on-failure       # tests/solver_regression.cpp
```

The executable is written to the repo root (`CMAKE_RUNTIME_OUTPUT_DIRECTORY`); outputs go to
`./output/` relative to the CWD (create it first).

## Run

```sh
./visibility_heuristic_planner [solve|visibility|benchmark|benchmark-series] [config]
```

- `solve` (default, `config/settings.config`): planner; prints execution time, path length,
  saves `output/ResultingPath.png`, `lightSources.txt`, `cameFrom.txt`, visibility maps.
- `visibility`: standalone visibility from `start`.
- `benchmark`: times the 3 kernels (+ bitwise equality vs. original) and brute-force
  Bresenham raycasting; saves both visibility PNGs.
- `benchmark-series`: parallel kernel vs. raycasting on 60 empty grids 50..5000 (raycasting at
  5000x5000 takes ~1 min per size; appends to `output/benchmark_results.txt`).

Config (`key=value`): `mode=1` random rectangles (`ncols nrows nb_of_obstacles min/maxWidth
min/maxHeight randomSeed seedValue`), `mode=2` image map (`imagePath`; pixel red==255 is free;
`start`/`end` given with origin at the bottom-left), `start={x,y} end={x,y} max_iter
visibilityThreshold`, save flags, `silent`.

## Architecture

- `src/main.cpp` – mode dispatch. `src/parser.cpp` – config parser.
- `src/environment.cpp` – random-rectangle or image occupancy (`Field<double>` complement).
- `src/visibilityBasedSolver.cpp` – kernels (`computeVisibility_original`,
  `_rowOptimizedSerial`, `_parallelSections`, `computeVisibilityUsingQueue`), planner
  (`solve`, `updateVisibilityAndPickBest`, `reconstructPath`), benchmarks, image/text output.
- `MATLAB_code/` – the paper's MATLAB demos (a..f scripts; `f_comparison_to_a_star.m` = planner vs.
  bundled ASTARPATH on 10 random 100x100 maps); `interface.m` plots C++ outputs.
- `Samples/benchmark_results.txt` – the authors' raw Fig. 2 data (20 x 60 sizes).

## Docker (replication)

`Dockerfile` (Ubuntu 24.04, GCC 13, SFML 2.6, OpenMP, Octave 8.4, Python3 numpy/matplotlib/PIL):

```sh
docker build --progress=plain -t osrr/ibrahimsquared__visibility-heuristic-path-planner:demo .
mkdir -p out && docker run --rm --name osrr_vhpp --cpus=3 -e OMP_NUM_THREADS=3 \
  -v "$PWD/out:/out" osrr/ibrahimsquared__visibility-heuristic-path-planner:demo
```

`docker/run_demo.sh` (default CMD) runs: ctest; `benchmark` + `solve` on
`benchmarks/planner_1000.config`; `docker/grid_series.py` (time vs. grid size, all kernels +
raycasting, vs. the authors' Samples data, `grid_series.png`); `docker/maze_eval.py` (planner on
`images/*.png` vs. Python A* 8-connected and Theta*); `docker/octave/run_f_comparison.m` (the
MATLAB A* comparison under Octave, graphics shadowed by no-op stubs in `docker/octave/stubs/`).
Ends with `[demo] RESULT: PASS|FAIL`. Env: `DEMO_MAX_GRID` (default 5000), `DEMO_SKIP_OCTAVE=1`,
`MAZE_THRESHOLD` (0.2), `MAZE_REPS` (5). CPU-only; no display needed.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/ibrahimsquared__visibility-heuristic-path-planner:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/ibrahimsquared__visibility-heuristic-path-planner:demo osrr/ibrahimsquared__visibility-heuristic-path-planner:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
