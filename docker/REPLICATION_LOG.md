---
venue: ICRA
year: 2026
repo: IRMV-Manipulation-Group__UTTG
url: https://github.com/IRMV-Manipulation-Group/UTTG
commit: e18f606
paper: "UTTG: A Universal Teleoperation Framework via Online Trajectory Generation"
languages: C++, Python (pybind11), CMake
ros: none
upstream_docker: "Dockerfile works (one line FROM yxzedwin1/irmv:imc-latest; dev image, too old for the bundled debs: piqp 0.4.2 < 0.5.0, no OMPL)"
replication_files: docker/Dockerfile.demo, docker/config/servo.yml, docker/config/planner_franka_research_3.yml, docker/config/kinematics_franka_research_3.yml, docker/demo/CMakeLists.txt, docker/demo/uttg_teleop_demo.cpp, docker/demo/python_smoke.py, docker/demo/make_fr3_kinematics.py, docker/demo/run_demo.sh
base_image: yxzedwin1/irmv:imc-latest (Ubuntu 20.04)
gpu_required: "no"
data: synthetic
demo: simulated 30 Hz noisy teleop joint stream (sine + 0.4 rad jump) for a Franka Research 3 fed to UTTG servoToPoint; 200 Hz output checked for position/velocity limits and convergence, compared with raw pass-through; plus Python binding smoke test
run_command: docker build -f docker/Dockerfile.demo -t osrr/irmv-manipulation-group__uttg:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --name osrr_uttg osrr/irmv-manipulation-group__uttg:demo
result: partial
result_detail: "UTTG built from source on bundled imc/irmv_core debs; 270 targets at 30 Hz -> 1816 commands at 200 Hz, max vel 0.74x limit (raw input 15.5x), acc p99 1.0x / max 1.8x limit (40 ms window), in position limits, final error 0, delay 0.27 s (0.95 s after jump); Python binding PASS; 3/3 runs PASS; FR3 robot model written by replication, paper experiments not reproducible"
fixes: build piqp v0.5.0 (irmv_core 0.3.4 needs >=0.5.0, base image has 0.4.2); install libompl-dev for imc 1.2.0; clone pybind11 v2.13.6 into interface/pybind11 (no .gitmodules); write kinematics_franka_research_3.yml (repo ships no robot files); wait for watchdog before destroying the interface (pure virtual call abort); Direct mode not used (shutdown hang)
image_size: 1.09 GB
build_minutes: 1
work_minutes: 60
date: "2026-12-13"
---

## Summary

UTTG is a C++ library (plus pybind11 binding) that converts low-rate, noisy teleoperation targets into a
smooth, limit-respecting, high-rate joint command stream by repeatedly fitting an iterative spline through the
current state and the buffered targets. The open part of the repo is the servo layer (~1.9 kLOC); the planner,
kinematics, validator and trajectory generators come from two prebuilt closed-source Debian packages bundled in
the repo (`imc-1.2.0.deb`, `irmv_core-0.3.4.deb`). The upstream `Dockerfile` is one `FROM` line pointing to the
authors' dev image on Docker Hub (still available), which is older than the bundled debs. I layered
`docker/Dockerfile.demo` on that image, added the missing dependencies (piqp 0.5.0, OMPL, pybind11), built and
installed UTTG with its Python binding, and wrote a headless demo. The demo uses a Franka Research 3 kinematics
file that I generated, because the repo ships no robot files. It streams a synthetic teleoperation signal through
the public `ArmServoModeInterface`. UTTG's 200 Hz output stays inside the joint position and velocity limits
while the raw input exceeds the velocity limits 15x, and it converges exactly to the final target. CPU only,
no GPU, no training.

Result **partial**: the method runs and behaves as described (smooth, limited, convergent output from a jumpy
input). The repo has no experiment scripts, robot configurations or datasets, so none of the paper's evaluations
(real-robot teleoperation with different devices and robots, comparisons and latency numbers) can be reproduced.
The robot model used here was written by the replication, not by the authors.

## Repository

- `src/`, `include/imc/bot_servo/`: servo modes (`ArmServoModeBase` with buffer/watchdog/send/servo threads,
  `ArmServoModeTrajectory` = UTTG, `ArmServoModeDirect` = pass-through, plus Interpolation/Linear variants that the
  interface cannot select).
- `interface/`: `ArmServoModeInterface` (public API) and `interface_py.cpp` (`UTTG_interface_py`), which expects
  `interface/pybind11` (absent; no `.gitmodules`).
- `irmv_core-0.3.4.deb`, `imc-1.2.0.deb`: closed-source binaries (Ubuntu 20.04, Python 3.8 ABI).
- `example.py`, `example/test.py`: stale examples for other modules (`tg_interface_py`, `UTTG_interface`,
  hard-coded `/workspaces/...` paths), not runnable.
- Configuration chain: `servo.yml` -> `planner_<Group>.yml` -> `kinematics_<Group>.yml`. The last one is not
  documented in the README. I found it with `strace` and took its format from the authors' public `IKSolver`
  repo (`config/config.yml`).

## Steps

1. Read README, CMake files, sources and the deb contents. The README's C++ example passes 6 joint values to a
   7-DoF FR3 config. The README Python example passes the planner config to `init` (it must be `servo.yml`).
2. Upstream Dockerfile: `docker build .` works (it only re-tags `yxzedwin1/irmv:imc-latest`, 746 MB, Ubuntu
   20.04, CMake 3.26, sshd with a root password as CMD). The image contains imc 1.1.3 / irmv_core 0.2.5, which are
   older than the bundled debs, and nothing in it is runnable on its own.
3. In a dev container from that image: `dpkg -i` of the bundled debs needed `libompl-dev`. CMake configure then
   failed:
   ```
   CMake Warning at cmake/Utilities.cmake:190: Please install irmv_core 0.2 first, try to include source code
   CMake Error ... add_subdirectory given source "irmv_core" which is not an existing directory.
   ```
   The real cause, hidden by `find_package(... QUIET)`, is:
   `Could not find a configuration file for package "piqp" that is compatible with requested version "0.5.0"
   ... piqpConfig.cmake, version: 0.4.2`. Fix: build piqp v0.5.0 (without `-march=native`).
4. `interface/pybind11` is missing and there is no `.gitmodules`: clone pybind11 v2.13.6 there (inside the image
   copy). Then the library, the interface and the Python module build cleanly with `-j3`.
5. First `init` returned `Cannot parse servo.yml for bad file`. `strace` showed that imc opens
   `kinematics_franka_research_3.yml` next to the planner file. I wrote `docker/demo/make_fr3_kinematics.py`,
   which builds PoE screws, the home pose and joint limits from the published FR3 modified-DH parameters and the
   datasheet limits, and checks PoE against DH forward kinematics on 200 random configurations (max error
   5e-16). After that, `init` -> `0 all ok`.
6. Demo (`uttg_teleop_demo.cpp`, built with `find_package(UTTG)` as in the README): a 30 Hz stream (0.5 Hz sine
   of 0.3 rad on all joints around the FR3 ready pose, Gaussian noise, a 0.4 rad step of joint 1 at t=2.5 s, then
   a 4 s hold) goes to `servoToPoint` with `considerLimits=true`, `desired_rate=200`. All commands passed to
   `sendFunc` are recorded.
   - Single-sample finite differences are dominated by jitter: the 200 Hz sender and the trajectory sampler are
     two unsynchronised loops, which gives 8 duplicate samples and 5 ms "accelerations" of 300+ rad/s^2. The
     demo therefore uses 10 ms windows for velocity and 40 ms windows for acceleration.
   - First version used 5 mrad noise and a 1.5 s hold: FAIL, final error 0.13-0.45 rad. With FR3's 10 rad/s^2
     acceleration limit and no input filtering (`FilterRaw`), noisy waypoints make the spline slow down, so the
     delay accumulates (about 2 s at 5 mrad). With 0 / 1 / 2 mrad noise and a 4 s hold all runs pass. The delay
     before the jump is 0.28 / 0.27 / 0.76 s. Default: 1 mrad.
   - Direct mode (`Method: 1`) as a second baseline hung at shutdown with noise-free input (reproducibly). The
     blocking `buffer.pop_front()` in `ArmServoModeDirect::servoImpl` waits on an empty buffer after the
     watchdog stops the stream. I removed the Direct run; the baseline is now the raw input zero-order-held at
     200 Hz, which is what a pass-through servo would send.
7. Python smoke test (`python_smoke.py`, README-style use without a send callback, polling
   `queryCurrentCommand`): it passed, but the process aborted at exit with `pure virtual method called`. The
   interface was destroyed while its servo thread still ran; `~ArmServoModeBase` joins threads that call the
   derived `servoImpl`. Fix in the test: sleep 0.5 s (more than 3 servo periods, so the watchdog stops the
   threads) and then `del servo`. The C++ demo already waits 500 ms. After this, 3/3 runs ended cleanly.
8. Wrote `docker/Dockerfile.demo` (FROM the upstream image, `BUILD_JOBS=3`, non-root `USER uttg`) and
   `run_demo.sh`. Build: 53 s with the base image already pulled. Every
   container ran with `--cpus=3 -e NVIDIA_VISIBLE_DEVICES=void` and at most 3 build jobs.

## Result

`docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --name osrr_uttg osrr/irmv-manipulation-group__uttg:demo`
(about 14 s):

```
[demo] teleop stream: 270 targets at 30 Hz, FR3 7-DoF, noise 1.0 mrad, 0.4 rad jump of joint 1 at t=2.5 s, 4 s hold
[demo] raw input @200Hz (pass-through) commands=1800 max|dq|/dq_max=15.466 |ddq|/ddq_max p99=  2.13 max= 25.78 final_err=0.0e+00 rad in_limits=yes
[demo] init(/opt/UTTG/docker/config/servo.yml) -> 0 all ok
[demo] servoToPoint calls=270 rejected=0
[demo] UTTG output @200Hz           commands=1816 max|dq|/dq_max= 0.737 |ddq|/ddq_max p99=  0.98 max=  1.80 final_err=0.0e+00 rad in_limits=yes
[demo] UTTG tracking delay (joints 2-7): 0.270 s before the jump (t=0.5-2.4 s), 0.945 s after it (t=3.8-5.0 s)
[demo] checks: init=ok commands>1000=ok in_limits=ok vel<=1.05*limit=ok final_err<1e-3=ok (raw input exceeds vel limit by 15.5x)
[demo] RESULT: PASS
[demo] Python binding smoke test
[py] init -> 0 all ok
...
[py] t=2.50 s  q1 cmd=0.2000
[py] final command error vs target: 0.00e+00 rad
[py] RESULT: PASS
[demo] cpp_demo_rc=0 python_smoke_rc=0
[demo] RESULT: PASS
```

Two more runs gave the same result (commands 1814/1816, acc p99 1.00/1.01, delay 0.265/0.270 s).

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/IRMV-Manipulation-Group__UTTG.git
cd IRMV-Manipulation-Group__UTTG
docker build --progress=plain -f docker/Dockerfile.demo -t osrr/irmv-manipulation-group__uttg:demo .
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void --name osrr_uttg osrr/irmv-manipulation-group__uttg:demo
# optional: CSV traces (teleop_input.csv, uttg_commands.csv) and another noise level (rad)
mkdir -p out && chmod 777 out
docker run --rm -e UTTG_DEMO_OUT=/out -e UTTG_DEMO_NOISE=0.002 -v "$PWD/out:/out" \
  osrr/irmv-manipulation-group__uttg:demo
# regenerate the FR3 kinematics file
python3 docker/demo/make_fr3_kinematics.py docker/config/kinematics_franka_research_3.yml
```

## Limitations / notes

- The core algorithms (iterative spline, planner, validator, IK) are in closed-source x86-64 binaries built for
  Ubuntu 20.04 / Python 3.8. Only the servo layer can be inspected or rebuilt.
- No robot configuration, teleop device driver, experiment script or dataset is in the repo. The FR3 kinematics
  file was generated by the replication from public DH parameters and datasheet limits (acc 10 rad/s^2, jerk
  5000 rad/s^3 for every joint). The paper's multi-device, multi-robot experiments and its quantitative
  comparisons are not reproduced.
- Acceleration over 40 ms windows: p99 at the limit (1.0x), peak 1.8x at the end of the motion. Velocity stays
  at 0.74x. Single-sample derivatives are not meaningful because of the two unsynchronised 200 Hz loops.
- The delay grows with input noise (no input filtering): 0.27 s at 1 mrad, ~0.8 s at 2 mrad, ~2 s at 5 mrad (the
  5 mrad run did not converge within a 1.5 s hold).
- Upstream issues found: (1) destroying the interface while servoing aborts with "pure virtual method called";
  (2) Direct mode can block forever at shutdown; (3) `piqp` version requirement (>= 0.5.0) and OMPL are not in
  the README/base image; (4) `interface/pybind11` submodule is not declared; (5) README C++ example uses 6 joint
  values for the 7-DoF FR3, README Python example passes the planner yml instead of `servo.yml` to `init`, and
  the README does not mention `kinematics_<Group>.yml`.
- `servoToPose` (IK path) was not exercised. `pthread_setschedparam(SCHED_RR)` fails without CAP_SYS_NICE in the
  container (it only logs a warning; timing was fine at `--cpus=3`).
- License: CC BY-NC 4.0.

## Reviewer note (main session, 2026-12-13)

Partial is the right result. Note that the acceleration peak is 1.8x the limit, even with 40 ms windows: only the 99th percentile is at the limit. Part of this may be the sampling artefact of the two unsynchronised loops (Steps, item 6), but it was not separated out, so the claim that UTTG respects the acceleration limit is only shown at p99. The FR3 limits come from a model the replication wrote, not from the authors.
