---
venue: IROS
year: 2023
repo: nubot-nudt__T-Hybrid-planner
url: https://github.com/nubot-nudt/T-Hybrid-planner
commit: 85f8658
paper: Hybrid Map-Based Path Planning for Robot Navigation in Unstructured Environments
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, .dockerignore, docker/cxx14-wrapper.sh, docker/demo/demo.launch, docker/demo/run_demo.bash, docker/demo/plan_eval.py
base_image: ros:noetic-perception-focal
gpu_required: "no"
data: bundled (src/data/terrainData.txt hybrid map, 4054 voxels at 0.3 m; src/path_planner/maps/map.pgm 83x53 cells)
demo: "headless T-Hybrid A* on the bundled hybrid map: 20 random start/goal pairs (8-15 m apart) planned with T-Hybrid A* and with a 2D-obstacle-only Hybrid A* baseline; reach, path length, planning time and failure points (planner's own pitch/roll/roughness/2D-area test) per path"
run_command: "docker build --progress=plain -t osrr/nubot-nudt__t-hybrid-planner:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=17 osrr/nubot-nudt__t-hybrid-planner:demo"
result: partial
result_detail: "builds and plans headless on the bundled hybrid map (CPU, deterministic over 2 runs); seed 0: T-Hybrid A* reached 14/20 goals (6 stopped at the 80000-iteration limit), mean 16.79 m, 0.199 s; 6/14 smoothed paths contain failure points (10 of 13 points pushed into 2D areas by the smoother; raw paths 1/14), vs 2D baseline 17/20 reached, 9/17 unsafe (raw 5/17), 15.60 m, 0.349 s; seed 1: ours 17/20, unsafe 8/17 (raw 2/17) vs 2D 16/20, 8/16 (raw 8/16); pre-set criterion (>=90% reached and 0 failure points, Table II 0.000) FAIL; paper's Mars dataset and robot terrains not bundled, so Fig. 8/9 and Table II numbers not comparable"
fixes: "snapshots.ros.org apt 403 (packages.ros.org + current key); PCL 1.10 needs C++14 but path_planner forces -std=c++11 (g++ wrapper rewrites the flag); find_location*.cpp missing boost mutex/thread includes and libs (force-include + CMAKE_CXX_STANDARD_LIBRARIES); hard-coded /home/nubot/T-Hybrid-planner paths (repo copied there, user nubot); RViz removed (headless launch); planner segfaults when no path exists (demo discards start/goal pairs in different traversable regions)"
image_size: 4.05 GB
build_minutes: 1
work_minutes: 75
date: "2026-12-19"
---

## Summary

T-Hybrid A* (Hybrid A* whose node expansion reads a terrain-assessment "hybrid map") builds
on ROS Noetic in Docker and runs headless on the hybrid map bundled with the repository.
The demo sends random start/goal pairs to the planner node, as RViz would, and scores every
path with a Python port of the planner's own safety test. It is compared with a 2D-only
baseline: the same planner given a terrain file that keeps the 2D obstacles but flattens
everything else. T-Hybrid A* is faster than the baseline, and its raw search paths are
much less often unsafe (1/14 vs 5/17 for seed 0, 2/17 vs 8/16 for seed 1). But it reached
only 14/20 and 17/20 goals, and the published smoothed paths still contain failure points.
Most of these are smoothed waypoints pushed into 2D areas, because the bundled
occupancy map is entirely free and the smoother sees only that map. The pre-set criterion
therefore FAILs. The paper's datasets are not bundled (the Mars-like map of Fig. 7–9 and the
two robot terrains of Table II), so the paper's numbers cannot be compared directly: partial.

## Repository

- `src/path_planner` (catkin name `Thybrid_astar`): planner node (`main.cpp`, `planner.cpp`,
  `algorithm.cpp`, `node3d.cpp`, `smoother.cpp`, `mypcl.h::Car_Angle`), parameters in
  `include/constants.h` (0.3 m cells, 27 m map side = 90 voxels per row, θymin −0.3,
  θymax 0.25, θxmax 0.18 rad, weights 0.4/0.4/0.3, 80000 iterations).
- `src/terrain_analysis`: offline terrain assessment that writes `src/data/terrainData.txt`
  (`ID static roughness nx ny nz`) from `cloud/raw_cloud.pcd`; plus point-picking tools.
- `src/read_pcd`: publishes the coloured clouds; PCD to occupancy grid.
- Bundled: `terrainData.txt` (4054 voxels, 2396 with static traversability < 0.5, i.e. 2D
  area), `maps/map.pgm` (83 × 53 cells at 0.3 m, every pixel 254 = free), clouds.
- All file paths are hard-coded to `/home/nubot/T-Hybrid-planner/...`
  (`algorithm.cpp:56`, `planner.cpp:168`, `terrain_analysis.cpp:252,270`, `read_pcd.cpp:25-27`).
- No evaluation script, no start/goal lists, no result files.

## Steps

1. Read the paper (arXiv 2303.05304). Its quantitative results:
   Fig. 8/9 (50 random pairs, 40 m apart, on the Canadian Planetary Emulation Terrain dataset,
   120 m × 60 m at 0.5 m; reported only as distribution plots) and Table II (two real
   terrains: Ours 2.738 s / 12.290 m / failure rate 0.000 on Terrain 1, 0.675 s / 50.255 m /
   0.000 on Terrain 2; 2D baseline failure rate 0.319 on Terrain 1, no path on Terrain 2).
   The README figure gives one Mars-dataset query: ours 84.461 m, 2.5D 94.069 m, 2D fail.
   Neither the Mars hybrid map nor the start/goal points are bundled. The bundled map is a
   small (≈25 m × 16 m) terrain at 0.3 m (`robooster_mapping.pcd`). Is it one of the
   Table II terrains? Not confirmed.
2. **Pass criterion (fixed before the first run, in `plan_eval.py`):** on 20 random
   start/goal pairs (seed 0, 8–15 m apart, start and goal on a free, safe voxel for their
   heading), T-Hybrid A* must reach ≥ 90% of the goals, and no reached smoothed path
   (`/sPath`, the path the planner hands to a controller) may contain a failure point.
   This mirrors Table II's failure rate 0.000 for "Ours". A failure point is a waypoint
   whose voxel is missing or 2D (static < 0.5), or that exceeds the pitch, roll or roughness
   thresholds, using exactly the test in `algorithm.cpp:175-215` (Python port of
   `Car_Angle`, including Eigen 3.3 `eulerAngles(2,1,0)`), or that lies on an occupied map cell.
   The port is checked on the raw `/path` nodes, which the planner itself has accepted:
   all raw nodes pass except in 1 path out of 14 (seed 0, 1 node). Is that a rounding difference at a voxel boundary? Not confirmed.
3. Dockerfile on `ros:noetic-perception-focal` (PCL 1.10). Errors and fixes:
   - `apt-get update`: `snapshots.ros.org ... 403 Forbidden`. Removed that source and used
     packages.ros.org with the current `ros.key`.
   - `find_location.cpp:8: 'mutex' in namespace 'boost' does not name a type`, then
     `undefined reference to boost::this_thread::interruption_point()`. Fixed with
     `-include boost/thread/{mutex,thread}.hpp` and
     `CMAKE_CXX_STANDARD_LIBRARIES="-lboost_thread -lpthread"`.
   - `pcl_config.h:7: #error PCL requires C++14 or above`: `path_planner/CMakeLists.txt`
     forces `-std=c++11`. Fixed with `docker/cxx14-wrapper.sh` (g++ wrapper that rewrites the
     flag), passed as `CMAKE_CXX_COMPILER`.
   - Hard-coded paths: the repository is copied to `/home/nubot/T-Hybrid-planner` and the image
     runs as the non-root user `nubot`. No upstream file is edited.
   - Build with `catkin_make -j3` (MAKEFLAGS=-j3), about 45 s; every run uses `--cpus=3` and
     `-e NVIDIA_VISIBLE_DEVICES=void` (no GPU).
4. Headless demo: `docker/demo/demo.launch` (planner, tf_broadcaster, map_server; no RViz)
   started by `run_demo.bash`, then `plan_eval.py` publishes `/initialpose` and
   `/move_base_simple/goal` and collects `/path` and `/sPath`. Every `plan()` publishes an
   empty path (clear) and then the result. A new start re-plans with the old goal, and the
   script discards that path.
5. Run 1 (seed 0): the first baseline used a fully flat terrain file with traversability 1.
   It failed everywhere: `node3d.cpp:86-115` multiplies every step cost by
   `(1 − τ) · traverPenality`, so τ = 1 makes all costs zero, and the planner segfaulted
   (`exit code -11`) on one query. Also found: `map.pgm` has no occupied pixel, so the 2D
   obstacles exist only in the terrain file. Baseline redefined (this changes the baseline,
   not the criterion, which concerns only T-Hybrid A*): keep each voxel's static value (2D
   obstacles stay), level normal (0,0,1), constant roughness 1.667 so that τ = 0.75 and
   `(1 − τ)·4 = 1`, which gives plain Hybrid A* costs. Run 1's T-Hybrid A* lines are identical
   to run 2's.
6. Run 2 (seed 0): result below. Run 3 (seed 1): the planner segfaulted
   (`process has died ... exit code -11` in the planner log) on a goal in a traversable region
   not connected to the start, so every later query timed out. This is an upstream robustness
   bug: no path exists, the open list empties, and the node crashes. Like the paper ("discard
   any impassable start or goal points"), the sampler now keeps only pairs whose start and goal
   lie in the same 4-connected region of non-2D voxels. For seed 0 the 20 pairs are unchanged
   (all were already connected). The script also stops querying if the planner stops answering
   (30 s timeout).
7. Run 4 (seed 0, final image): identical to run 2 for both planners (all lengths, point
   counts and failures equal; only the times vary by a few ms). Run 5 (seed 1): result below.

## Result

Run 4, seed 0 (from the run logs; per-query CSV and planner stdout are written to `DEMO_OUT`):

```
[demo] map 83x53 cells @ 0.3 m, 0 occupied; terrain voxels 4054, 2D-area voxels (static<0.5) 2396
[demo] 20 start/goal pairs, seed 0, straight-line distance 8.0-15.0 m; 20 pairs lie in one 4-connected traversable region
[demo] ours pair  0 d=14.55 m conn=True  reached=True  len= 20.01 m t= 0.250 s pts= 89 fail=  1 (2d_area:1) raw_fail=0
[demo] ours pair  4 d=14.71 m conn=True  reached=False len=  5.29 m t= 0.587 s pts= 23 fail=  0 () raw_fail=0
...
[demo] 2D   pair 15 d=13.81 m conn=True  reached=True  len= 19.32 m t= 0.612 s pts= 89 fail=  8 (pitch:2;roll:6) raw_fail=10
...
[demo] SUMMARY ours: reached 14/20, paths with failure points 6/14, mean failure rate 0.011, mean length 16.79 m, mean time 0.199 s; raw (unsmoothed) paths with failure points 1/14; reached among connected pairs 14/20
[demo] SUMMARY 2D: reached 17/20, paths with failure points 9/17, mean failure rate 0.021, mean length 15.60 m, mean time 0.349 s; raw (unsmoothed) paths with failure points 5/17; reached among connected pairs 17/20
[demo] criterion: ours reaches >=90% of goals and no reached (smoothed) path has a failure point (paper Table II: failure rate 0.000)
[demo] RESULT: FAIL ours reached 14/20, unsafe 6, fail rate 0.011; 2D baseline unsafe 9/17, fail rate 0.021
```

Run 5, seed 1 (from the run logs):

```
[demo] SUMMARY ours: reached 17/20, paths with failure points 8/17, mean failure rate 0.010, mean length 16.18 m, mean time 0.205 s; raw (unsmoothed) paths with failure points 2/17; reached among connected pairs 17/20
[demo] SUMMARY 2D: reached 16/20, paths with failure points 8/16, mean failure rate 0.023, mean length 13.54 m, mean time 0.266 s; raw (unsmoothed) paths with failure points 8/16; reached among connected pairs 16/20
[demo] RESULT: FAIL ours reached 17/20, unsafe 8, fail rate 0.010; 2D baseline unsafe 8/16, fail rate 0.023
```

Failure points by cause, summed over reached smoothed paths (from the CSVs):

| run | planner | reached | 2D area | roll | pitch |
| --- | --- | --- | --- | --- | --- |
| seed 0 | ours | 14 | 10 | 3 | 0 |
| seed 0 | 2D | 17 | 11 | 15 | 2 |
| seed 1 | ours | 17 | 12 | 0 | 1 |
| seed 1 | 2D | 16 | 8 | 15 | 1 |

On the pairs that both planners reached (seed 0: 12 pairs; seed 1: 15 pairs):

| | seed 0 ours | seed 0 2D | seed 1 ours | seed 1 2D |
| --- | --- | --- | --- | --- |
| mean length (m) | 16.60 | 15.03 | 15.26 | 13.61 |
| mean time (s) | 0.207 | 0.260 | 0.176 | 0.250 |
| smoothed paths with failure points | 6 | 7 | 7 | 7 |
| raw paths with failure points | 1 | 4 | 2 | 7 |

Paper vs this replication (different maps, so only the direction can be compared):

| quantity | paper | here |
| --- | --- | --- |
| failure rate, ours | 0.000 (Table II, both terrains, tracked path) | 0.011 / 0.010 (smoothed `/sPath`), raw paths mostly 0 |
| failure rate, 2D baseline | 0.319 (Table II, Terrain 1); "half of the 2D paths failed" (Fig. 8) | 0.021 / 0.023; 9/17 and 8/16 paths with failure points |
| length, ours vs 2D | 2D is shortest but unsafe (Fig. 8a) | ours 1.6–1.7 m longer than 2D on common pairs |
| planning time | ours 2.738 s / 0.675 s (Table II, i5 robot) | ours 0.18–0.21 s mean, faster than the 2D baseline; 2.5D baseline not available |
| success | all 50 queries planned (Fig. 8) | 14/20 and 17/20 reached; every miss ends after 0.54–0.65 s, at the 80000-iteration limit |

Unreached queries are not crashes: each one returns the best node after 80000 iterations
(`algorithm.cpp:152`). The goal test requires coming within one cell (0.3 m, `node3d.cpp:51-55`),
and the Dubins shot is declared but never called.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/nubot-nudt__T-Hybrid-planner.git
cd nubot-nudt__T-Hybrid-planner
docker build --progress=plain -t osrr/nubot-nudt__t-hybrid-planner:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e ROS_DOMAIN_ID=17 osrr/nubot-nudt__t-hybrid-planner:demo
# other pairs / keep the CSV and planner log:
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e DEMO_SEED=1 -e DEMO_OUT=/out -v <out>:/out \
    osrr/nubot-nudt__t-hybrid-planner:demo
```

The run takes about 30 s and exits with 0 on PASS and 2 on FAIL.

## Limitations / notes

- The paper's datasets are not in the repository: the Mars-like hybrid map (Fig. 7–9, README
  figure) and the two real terrains of Table II. The 2.5D-map baseline (Wermelinger et al.)
  is not included either. Fig. 8/9 report only distributions, so no number could be compared directly.
- The terrain-assessment stage (`terrain_analysis`) was compiled but not run: its output is
  the bundled `terrainData.txt`, which the demo uses. It would overwrite the bundled files at
  the hard-coded paths.
- The 2D baseline is a stand-in built from the same code (2D obstacles kept, slopes and
  roughness hidden, plain Hybrid A* costs), not the paper's implementation of Dolgov et al.
- The failure points of T-Hybrid A* paths come mostly from the gradient smoother.
  It uses only the occupancy map (`map.pgm`, entirely free), so it can push waypoints into 2D
  areas and onto steeper voxels after the search had avoided them. The raw search paths are
  nearly clean (1/14 and 2/17 paths with a failure point). Did the authors smooth against a
  different occupancy map (e.g. one from `pcd_to_grid` on `cloud_obs.pcd`)? Not confirmed.
- The paper's failure rate is measured on the path tracked by an MPC controller on the robot;
  here it is measured on the planned waypoints, with the planner's own thresholds.
- Upstream bug: the planner node segfaults when no path exists (start and goal in different
  traversable regions, run 3). The demo avoids such pairs, as the paper discards impassable
  start/goal points.
- Results are deterministic: repeated runs give identical paths; only the timings vary by a few ms.
- No upstream file was modified; the `-std=c++11` flag is rewritten only at compile time.

## Reviewer note (2026-12-19)
Checked against the run logs. The result lines read `[demo] RESULT: FAIL ours reached 14/20, unsafe 6, fail rate 0.011; 2D baseline unsafe 9/17, fail rate 0.021` for seed 0 and `... 17/20, unsafe 8, fail rate 0.010; 2D baseline unsafe 8/16, fail rate 0.023` for seed 1. Table II of the paper reports a 0.000 failure rate for Ours and for the 2.5D baseline.

The result is partial:
- the paper's Mars dataset and robot are not available;
- the bundled map is small;
- the 2D baseline is our own stand-in;
- failures are measured on planned waypoints, not on MPC-tracked paths.

The pass criterion was fixed before the first run and kept, so the demo reports FAIL. After a segfault, the pair sampler was restricted to connected pairs; that does not relax the criterion, and the seed-0 pairs did not change. On these runs, the planner's failure rate was about half the 2D stand-in's. The observations are that smoothing pushes waypoints into 2D areas (map.pgm has no occupied cells) and that the planner segfaults when no path exists; both are reported as findings.
