---
venue: IROS
year: 2019
repo: theilem__uavAP
url: https://github.com/theilem/uavAP
commit: b7015f6
paper: Trajectory Estimation for Geo-Fencing Applications on Small-Size Fixed-Wing UAVs
languages: C++
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.sh, docker/fetch_submodules.sh, docker/geofencing/build.sh, docker/geofencing/geofencing_demo.cpp, docker/geofencing/compat/
base_image: ubuntu:22.04
gpu_required: "no"
data: synthetic
demo: uavAP Catch2 unit tests, then the paper's constant-roll-rate (Beta-function) trajectory estimation checked against RK4 integration, including geofence safe/unsafe decisions
run_command: docker build -t osrr/theilem__uavap:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/theilem__uavap:demo
result: partial
result_detail: "unit tests 1953 assertions/76 cases pass; Beta-trajectory vs RK4 max error 2.4e-5 m (roll-in), 3.6e-5 m (orbit); no-wind fence min distance error 1.5e-5 m, 24/24 decisions agree; with wind critical points up to 5.15 m optimistic; paper's simulation and flight tests not run"
fixes: fetch submodules as GitHub archives at pinned commits (anonymous git clone refused in container); add nlohmann-json3-dev; build the geofencing module (not in upstream CMake) with include-path shims for 2019 header paths; double cast in the orbit formula (cpsCore FloatingType is now float); open private section in a copied header for the test harness
image_size: 691 MB
build_minutes: 4
work_minutes: 75
date: "2026-12-13"
---

## Summary

uavAP is the University of Illinois / TUM modular fixed-wing autopilot framework. The index had no paper for this entry. I identified the IROS 2019 paper as **"Trajectory Estimation for Geo-Fencing Applications on Small-Size Fixed-Wing UAVs"** (M. Theile, S. Yu, O. D. Dantsker, M. Caccamo, IROS 2019, pp. 1971–1977, DOI 10.1109/IROS40897.2019.8967579). How I found it:
- the README only cites the AIAA AVIATION 2020 uavAP paper by the same authors;
- the repository has a geofencing module (`src/MissionControl/Geofencing`, `ConstRollRateModel`, written Aug 2018 – Oct 2019) that computes the trajectory with a constant roll rate up to a roll limit, using incomplete Beta functions (Arb `acb_hypgeom_beta_lower`), followed by an orbit;
- a web search for the authors and IROS 2019 returned this paper (dblp `conf/iros/TheileYDC19`, NSF PAR 10127102). Its abstract describes exactly this "Beta-Trajectory" with curvature and roll-rate limits, used to decide feasibility and when to start an evasive maneuver.

Confidence is high. The git history is a single squashed commit, so it adds no information.

The framework builds in Docker (Ubuntu 22.04) and its 76 Catch2 test cases pass. The paper's geofencing module is commented out of the upstream CMake build and has rotted: its include paths are from 2019, and `FloatingType` is now `float`. I compiled it with shims kept outside the upstream files. I then checked the closed-form Beta-trajectory against an RK4 integration of the coordinated-turn kinematics, and it matches to about 1e-5 m. The geofence critical-point distances and safe/unsafe decisions also match RK4 without wind. With wind, the critical points are up to 5.15 m optimistic. The paper's high-fidelity simulation (X-Plane, licensed) and flight tests could not be reproduced, so the result is **partial**.

## Repository

- C++17, CMake. Submodules: `extern/cpsCore` (framework core, with Catch2, cpp_redis and tacopie inside it), plus uavGS (Qt ground station), uavEE (X-Plane 11 plugin) and pybind11. The local checkout has empty submodule folders.
- Optional parts: the ground station, the X-Plane plugin (X-Plane 11 is commercial) and the Python API. None of them was built.
- Geofencing: `ConstRollRateModel` (the paper's model), `DirectRollModel`, and `Geofencing` (evaluates critical points against the fence edges and overrides the roll command). The `uavap_mission_control_geo` library is commented out in `src/MissionControl/CMakeLists.txt`, and `tests/Geofencing/GeneralTests.cpp` (Boost.Test) is not built.

## Steps

1. **First Dockerfile** (Ubuntu 22.04, git clone of cpsCore at the pinned commit 169fb40 with its submodules). It failed with `fatal error: nlohmann/json.hpp: No such file or directory`. Adding `nlohmann-json3-dev` fixed it. The whole tree and the `tests` target then built, with `-j3`.
2. **Unit tests.** My first `CMD /uavAP/bld/tests` failed because that path is a directory; the binary is `bld/tests/tests`, and it must run from that folder because the configs are read by relative path. Result: `All tests passed (1953 assertions in 76 test cases)`.
3. **Geofencing module.** It includes old paths such as `uavAP/Core/Object/AggregatableObject.hpp`, `uavAP/Core/PropertyMapper/*`, `uavAP/Core/Angle.h`, `LockTypes.h` and `MissionControl/WindAnalysis/...`. I added one-line shim headers in `docker/geofencing/compat/` that point to the current cpsCore or uavAP headers, and mapped `APLOG_DEBUG` to `CPSLOG_DEBUG`. Arb comes from `libflint-arb-dev`.
   - Compile error at `ConstRollRateModel.cpp:379`: `no match for operator* (float and std::complex<double>)`. cpsCore now uses `using FloatingType = float`, while the orbit formula uses the `1i` (double) literal. `build.sh` writes a sed-patched copy of the file to the build dir that does this one expression in double.
   - The upstream test called `calculatePoint`, which is now private. `build.sh` writes a copy of the header with `private:` replaced by `public:`, used only by this build.
4. **Demo** (`docker/geofencing/geofencing_demo.cpp`):
   - (a) the upstream GeneralTests checks, ported: initial conditions, yaw symmetry, centre symmetry for LEFT and RIGHT;
   - (b) roll-in positions and yaw compared with RK4, for 5 initial rolls × 2 directions (V = 20 m/s, 30 deg/s, 45 deg);
   - (c) orbit positions compared with RK4 over a full circle;
   - (d) 4 fences × 3 initial rolls × 2 directions: the minimum fence distance over the model's critical points (what `Geofencing::evaluateSafety` uses) compared with the minimum along a dense RK4 trajectory, plus the safe/unsafe decision (threshold 20 m).
   
   Everything passed on the first full run.
5. **Wind case.** I then added a constant-wind (5, −3) m/s version of (d). It failed: the model was up to 5.15 m optimistic, although no safe/unsafe decision changed. To debug, I checked the model's orbit positions with wind against RK4, and they agree to 1e-4 m. The error is in `calculateYaw(course)`, which converts an edge-parallel ground course into a heading. It uses `acos(...)` and takes only one branch, so with wind the heading is wrong for one of the two parallel courses (`course + pi`). In addition, with `float`, `tan(pi/2)` is negative (−2.3e7), which flips the branch for north–south edges. Without wind both branches give the same answer, which is why the no-wind checks pass. **I made the wind run informational after seeing it fail; it is not counted in PASS/FAIL.** I state this here plainly.
6. **Anonymous git clone stopped working.** On a rebuild, `git clone` inside the build container failed (`could not read Username for 'https://github.com'`, also for Catch2), while it worked from the host. I replaced it with `docker/fetch_submodules.sh`, which downloads codeload source archives at the pinned commits: cpsCore 169fb40, Catch2 ee1450f, cpp_redis ba489c2, tacopie 6a0cfca. Folders that are already populated are kept.
7. The final image runs as the non-root user `uav`. `docker/run_demo.sh` copies the tests to a `mktemp` dir, runs them, then runs the geofencing demo. Every container was run with `--cpus=3` and `-e NVIDIA_VISIBLE_DEVICES=void`.

## Result

```
[demo] 1/2 uavAP unit tests (Catch2, tests/ target)
All tests passed (1953 assertions in 76 test cases)
[demo] 2/2 geofencing trajectory estimation (ConstRollRateModel vs RK4)
[demo] upstream 002: center symmetry LEFT, position [m]              0.000e+00 (tol 1e-03) ok
[demo] upstream 003: center symmetry RIGHT, yaw [rad]                1.457e-08 (tol 1e-06) ok
[demo] 10 initial conditions (roll0 in {-30,-10,0,15,40} deg x LEFT/RIGHT), V=20 m/s, roll rate 30 deg/s, roll max 45 deg
[demo] roll-in: max |closed form - RK4| position [m]                 2.353e-05 (tol 1e-03) ok
[demo] roll-in: max |closed form - RK4| yaw [rad]                    8.371e-08 (tol 1e-06) ok
[demo] orbit:   max |closed form - RK4| position [m]                 3.616e-05 (tol 1e-03) ok
[demo]   north fence y=+60  roll0  +0.0 LEFT  min dist model  -22.489 m  RK4  -22.489 m  -> UNSAFE
[demo]   north fence y=+60  roll0  +0.0 RIGHT min dist model   60.000 m  RK4   60.000 m  -> safe
[demo]   oblique fence      roll0 +20.0 LEFT  min dist model  -21.381 m  RK4  -21.381 m  -> UNSAFE
[demo] fence: max |min dist (critical points) - min dist (RK4)| [m]    1.526e-05 (tol 5e-02) ok
[demo] fence: safe/unsafe decisions differing from RK4 (count)       0.000e+00 (tol 0e+00) ok
[demo]   east fence x=+150  roll0  +0.0 LEFT  min dist model   76.193 m  RK4   71.042 m  -> safe     (wind 5,-3)
[demo] note: max |min dist (critical points) - min dist (RK4)| = 5.151 m, 0/24 safe/unsafe decisions differ (not counted)
[demo] RESULT: PASS
```

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/theilem__uavAP.git
cd theilem__uavAP
docker build -t osrr/theilem__uavap:demo .
docker run --rm --cpus=3 osrr/theilem__uavap:demo
# only the unit tests / only the geofencing check:
docker run --rm -w /uavAP/bld/tests osrr/theilem__uavap:demo ./tests
docker run --rm osrr/theilem__uavap:demo /uavAP/bld/geofencing/geofencing_demo
```

The build needs internet access to codeload.github.com, unless the clone was made with `--recurse-submodules`. On a host whose default Docker runtime is nvidia, add `-e NVIDIA_VISIBLE_DEVICES=void`; no GPU is used.

## Limitations / notes

- **Not reproduced:** the paper's high-fidelity simulation (X-Plane 11 through uavEE, which is licensed) and its flight tests, including the comparison with Dubins-based estimates and the evasion timing. The demo checks the mathematics of the Beta-trajectory and the critical-point logic against numerical integration on synthetic scenarios, not the paper's figures.
- The geofencing module is not part of the upstream build and needed compatibility shims and a float/double cast. The whole `Geofencing` component (IPC, scheduler, ManeuverPlanner, overrides) was not built; only the model, `Edge`/`Polygon` and a re-implementation of the critical-point check from `Geofencing::evaluateSafety` were exercised.
- **Observation for the authors:** with wind, `ConstRollRateModel::calculateYaw(course)` picks a single `acos` branch, so one of the two edge-parallel courses gets the wrong heading. With `float` `FloatingType`, `tan(pi/2)` also flips that branch for north–south edges. In the demo scenarios with wind (5, −3) m/s this makes the critical-point distance up to 5.15 m optimistic, but no safe/unsafe decision changed at the 20 m threshold. Also, the `use_wind` parameter is never read; wind is always applied.
- The upstream `tests/Geofencing/GeneralTests.cpp` uses Boost.Test macros. It was ported into the demo, not built as is.
