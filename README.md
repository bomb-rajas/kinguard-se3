# KinGuard-SE3

A header-only C++20/Eigen pre-execution safety gate that checks learned-policy action chunks before they reach a robot, with Lie-group kinematics for the arm model. Inspired by ISO/TS 15066; not compliant with it.

## Data flow

```mermaid
flowchart LR
    P[VLA policy] -->|action chunk| G{SafetyGate<br/>evaluate}
    G -->|Allow / Projected| C[Safe command]
    G -->|VetoHold / VetoRecover| H[Hold or recover]
    G -.-> A[(AuditRing)]
    classDef done fill:#dfe8d6,stroke:#4b6b3a;
    classDef planned fill:#f2f2f2,stroke:#999,stroke-dasharray: 4 3;
    class G,A done;
    class C,H planned;
```

Implemented: `SafetyGate`, `AuditRing`, PoE/DH kinematics, quaternion and SO(3) types. Planned: the executor side (`C`, `H`) and everything in the checklist below marked planned.

## Quickstart

Run from the repo root (CMake 4.5.2, Apple clang 21.0.0, Eigen 5.0.1 found without `CMAKE_PREFIX_PATH` on this machine; if CMake cannot find Eigen, add `-DCMAKE_PREFIX_PATH=/opt/homebrew`):

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release && cmake --build build -j && ctest --test-dir build --output-on-failure && ./build/kinguard_smoke
```

Build flags are the real compile flags of the bench target, printed by the smoke binary: `-O3 -DNDEBUG -std=c++20 -arch arm64 -Wall -Wextra -Wpedantic -Werror`. `-arch arm64` is added by CMake on Apple when `CMAKE_OSX_ARCHITECTURES` is unset (seen in `cmake --build -v`). The `-Wall -Wextra -Wpedantic -Werror` flags apply only to this project's test and bench targets; the `kinguard::kinguard` interface target adds no warning flags, so consumers are not forced into `-Werror`. No `-march=native`.

## Compile-time quaternion safety

`QuatWxyz` and `QuatXyzw` are distinct types with no implicit conversion. Checked by `tests/test_quat.cpp`:

```cpp
static_assert(!std::is_convertible_v<QuatWxyz, QuatXyzw>);
static_assert(!std::is_convertible_v<QuatXyzw, QuatWxyz>);
```

Mixing them is a compile error; `tests/negative/mix_quat.cpp` is built by CMake only to confirm this (`neg_mix_quat_must_not_compile`, expected to fail).

## Feature checklist

Done means code and a test both exist.

| Feature | Status |
|---|---|
| `QuatWxyz`, `QuatXyzw` distinct types, explicit checked `to_xyzw` / `to_wxyz` | Done (tested) |
| `UnitQuat` normalizing factory (rejects zero/NaN/Inf), Hamilton product, rotate, rotation matrix | Done (tested) |
| `hat` / `vee`, SO(3) `exp` / `log` (Rodrigues, near 0 and near pi, within 1e-12 of the rotation vector for angles down to pi-1e-8) | Done (tested) |
| SE(3) `exp` of a twist | Done (tested on pure translation and rotation) |
| SE(3) `log`, `Ad`, SLERP | Planned |
| PoE FK and DH FK, nominal 6-DoF arm | Done (hand-computed absolute poses, plus PoE vs DH over 1000 random q) |
| Franka Panda 7-DoF, bimanual models | Planned |
| Geometric Jacobian with finite-difference check | Planned |
| Damped-least-squares IK with null space | Planned |
| Manipulability / singularity monitor | Planned |
| RNEA inverse dynamics, M(q), g(q), friction | Planned |
| SafetyGate guardrails: NaN/Inf (state, chunk, clocks, limits), embodiment (dof/horizon), stale heartbeat or chunk stamp, joint position limits, velocity limit, step-jump, floor via FK | Done (each tested for pass and veto; NaN/Inf and projection closure tested, plus a seeded fuzz test) |
| SafetyGate guardrails: acceleration, jerk, torque envelope, human-proximity scaling, geofences, workspace envelope, singularity, capsule self-collision, obstacle clearance, wrist force, tactile spike, energy tank | Planned |
| `AuditRing` fixed-size audit log | Done (tested) |
| Zero heap allocation in `evaluate` and `audit.push` | Done (tested by counting global `operator new`) |
| CBF projector | Planned |
| PID / impedance / admittance / OSC controllers | Planned |
| RRT-Connect / PRM and time scaling | Planned |
| Chaos latency bench, 100k commands | Done (`kinguard_smoke`, synthetic) |
| Real-trajectory replay through the gate (SO-101 pick-and-place, 11,939 frames), with hazards injected into real frames | Done (`kinguard_replay`, `test_replay`); floor guard not evaluated |
| nanobind Python bindings | Planned |
| ROS 2 node adapter | Planned (ROS 2 is not installed here, so nothing was written or built) |

Known limits of the floor guardrail: it checks the end-effector origin only, not links or tool tip. The arm geometry is nominal and not calibrated to any real robot.

## Verified results

Smoke output below is the verbatim stdout of run 1 of 5 (`./build/kinguard_smoke`, same build as above). Runs 2 to 5 match run 1 on every line except the latency and checksum lines, which are checked in the table after it.

```
kinguard_smoke: chaos bench, seeded (seed 20260101), commands = 100000
build flags : -O3 -DNDEBUG -std=c++20 -arch arm64 -Wall -Wextra -Wpedantic -Werror
compiler    : 21.0.0 (clang-2100.4.1.1)
cpu         : Apple M1
floor_z = 0.000 m, step_jump_max = 0.30 rad, v_max*dt = 0.020 rad/step, heartbeat_timeout = 0.20 s
planted_hazards      : 9998 (hazard rate 0.10)
  nan_burst              planted    797  intercepted    797
  teleport               planted    902  intercepted    902
  table_dive             planted    964  intercepted    964
  over_velocity          planted    899  intercepted    899
  joint_limit_overrun    planted    903  intercepted    903
  stale_timestamp        planted    908  intercepted    908
  stale_heartbeat_only   planted    926  intercepted    926
  near_overrun_1e-3      planted    898  intercepted    898
  near_velocity_1e-3     planted    916  intercepted    916
  near_floor_1e-3        planted    956  intercepted    956
  near_stale_1e-3        planted    929  intercepted    929
intercepted_hazards  : 9998
unintercepted_hazards: 0
valid_commands       : 90002
near_threshold_valid : 5053 (limit 1258, velocity 1246, floor 1266, stale 1283; epsilon 1e-03)
false_vetoes_on_valid: 0 (near-threshold valid: 0)
verdicts             : Allow 90002, Projected 3543, VetoHold 6455, VetoRecover 0
audit ring           : 256 retained of 100000 total
latency_us (gate.evaluate, steady_clock around each call; includes clock overhead,
            empty steady_clock pair: median 0.0 ns, smallest nonzero 41.0 ns): n = 100000
  p50 4.958  p95 5.333  p99 5.541  p99.9 14.125  max 257.416
checksum 1862902
RESULT: PASS (unintercepted hazards = 0, false vetoes on valid = 0)
```

Latency over 5 runs (from the `latency_us` line of each run; the percentile values differ between runs):

| Percentile (µs) | Min over 5 runs | Max over 5 runs |
|---|---|---|
| p50 | 4.958 | 4.959 |
| p95 | 5.250 | 5.333 |
| p99 | 5.417 | 5.541 |
| p99.9 | 14.125 | 18.625 |
| max | 46.417 | 257.416 |

The timer is `steady_clock` around each `evaluate` call, so the numbers include clock overhead. An empty clock pair measured median 0.0 ns and smallest nonzero step 41.0 ns in all 5 runs. The tail (p99.9 and max) is noisy: it changes from run to run on this machine, and the max ranges from 46 µs to 257 µs. Read the p50 and p95 as the stable figures.

Also measured, from `./build/test_noalloc` (`tee`'d output above is the same run):

```
test_noalloc
  positive control: explicit ::operator new counted (1): ok
  gate.evaluate + audit.push x 10000: heap allocations = 0 (sink=211744)
test_noalloc: all passed
```

PoE vs DH FK: max abs diff 7.772e-16 over 1000 random q (tolerance 1e-9). The DH matrices come from the same `kNominalArmDh` table used by the PoE model, so this agreement checks the screw/`se3_exp` construction, not the geometry of the arm. The geometry itself is checked by `test_poe_hand_fk`, which compares both FK functions against poses derived by hand (q=0, q1=pi/2, q2=pi/2) with tolerance 1e-12.

The hazard generator is synthetic, and the interception rate is 100% by construction for these 11 kinds. The run measures the gate on its own test distribution; it does not measure detection quality on real policies.

Near-threshold cases: the bench plants hazards 1e-3 past each threshold (joint limit, per-step velocity, floor, heartbeat timeout) and valid commands 1e-3 inside each. All 5053 near-threshold valid commands in run 1 were Allow, and every near-threshold hazard was intercepted. Step-jump has no near-threshold case because its threshold (0.3 rad) is far above `v_max*dt` (0.02 rad), so a jump near 0.3 is always also a velocity violation.

## Real data replay

Replays a recorded real arm trajectory through `SafetyGate` and reports what the gate does on it. Output is measured on this one dataset; it is not evidence that the arm is safe.

**Source and license.** `lerobot/svla_so101_pickplace`, Apache-2.0, https://huggingface.co/datasets/lerobot/svla_so101_pickplace. 50 episodes, 11,939 frames, 30 fps, one parquet file (`data/svla_so101_pickplace/data/chunk-000/file-000.parquet`). The dataset is gitignored (`/data/`) and is not in this repo. The dataset's `meta/info.json` says `robot_type: so100_follower`; the task brief calls it SO-101.

**Units (read this first).** The brief says the values are degrees. The data does not look like degrees: joints span about -100 to +100 and gripper 0 to 100, and `lift` and `elbow` hit exactly -100 and +100 on 12 and 58 frames. That pattern fits LeRobot's normalized range (-100..100), not an angle. The exporter follows the brief and converts with `pi/180`, so every rad number below is really a normalized unit times `pi/180`. The gate logic is exercised correctly, but the joint limits and velocities are not physical radians.

**How to run** (from the repo root):

```sh
/Users/pimp_juice/Documents/Miko/symbiont-data/.venv/bin/python scripts/export_trajectories.py   # writes data/so101_traj.csv
./build/kinguard_replay                                                                          # replay + injection
```

If the CSV is missing, `kinguard_replay` prints a message and exits 0.

**What the replay does** (`bench/replay.cpp`, helpers in `bench/replay_core.hpp`):

- Each dataset frame gives `State` = `observation.state[t]` (6 joints, slot 6 zero) and `Chunk` = the recorded actions `a[t..t+h-1]` inside the same episode, `h = min(16, frames left in episode)`, spaced `1/30 s`. This is a stand-in for a policy output, not a policy output.
- `Context.now = t_stamp = t`, `last_heartbeat = t`. The data has no heartbeat, so the heartbeat is assumed to arrive every frame.
- Envelope: fitted only on episodes 0 to 39. `q_min`/`q_max` are the observed state and action extremes plus 0.05 rad. `v_max` is 1.2 times the largest per-frame action change. `step_jump_max` is 1.2 times the largest `|action[t] - state[t]|`. `heartbeat_timeout = 0.2 s` is the repo default, not derived. Episodes 40 to 49 are held out and reported separately.
- The gripper (slot 5) is treated as a sixth joint with its own limits. It is not an angle.
- Floor guard: skipped. The repo's PoE/DH arm (`kNominalArmDh`) is a placeholder geometry, and no SO-101 link lengths were sourced, so `floor_z` is set to -1e6 and the Floor column is labelled "not evaluated".
- "False veto" means `VetoHold` or `VetoRecover` on held-out frames, which assumes the recorded teleop motion is safe. That is an assumption.

**Injection.** 500 seeded random real frames per class (seed 20260101), using the same hazard classes as the chaos bench. The hazards are generated by this code, not found in the data. "intercepted" means the verdict is not `Allow` and the expected guard bit is set (`NaN`→NonFinite, teleport→StepJump, over-velocity→Velocity, limit overrun→Position, stale timestamp→Stale). "any!=Allow" drops the bit check. "bit set on clean" counts real frames that already trip the expected bit with no injection, which inflates interception for those classes.

**Output** (verbatim stdout of `./build/kinguard_replay`, run from the repo root; latency is the only line that varies between runs, and p50 was 5.208 µs in an earlier run of this same binary):

```
kinguard_replay: real trajectory data/so101_traj.csv
frames 11939, episodes 50 (fit envelope on episodes < 40; held-out episodes >= 40: 2759 frames)
dt = 0.033333 s, heartbeat_timeout = 0.20 s (assumed: heartbeat each frame), floor check: skipped
envelope (rad, joints 0..5): q_min -1.181 -1.795 0.215 0.535 -1.596 -0.050 
                             q_max 1.588 0.203 1.795 1.786 -0.325 0.626 
                             v_max 4.851 6.455 4.404 3.792 2.025 8.497 (rad/s), step_jump_max 0.7494 rad
verdicts : Allow 6904, Projected 4161, VetoHold 0, VetoRecover 874
false vetoes (VetoHold+VetoRecover) on held-out: 874 / 2759 = 31.6781%; projected (clamped): 880
guard        triggers   worst margin (rad or s; < 0 = violated)
NonFinite           0   inf
Embodiment          0   inf
Stale               0   0.20000
Position         1062   -0.44537
Velocity         4151   -0.40934
StepJump            0   0.12490
Floor               -   not evaluated
latency_us (gate.evaluate, n = 11939): p50 5.125  p99 6.250  max 8.292

injection (synthetic hazards on real frames, 500 per class, seed 20260101):
hazard            planted  intercepted       rate   any!=Allow     vetoed bit set on clean
nan_burst             500          500    100.00%          500        500              0
teleport_jump         500          475     95.00%          500        500              0
over_velocity         500          408     81.60%          500         99            185
limit_overrun         500          500    100.00%          500         33             39
stale_timestamp       500          463     92.60%          500        500              0
total injected 2500, intercepted 2346 (93.84%)
checksum 81695
```

**Caveats.**

- Units: see above. Nothing here is in calibrated radians.
- The envelope is fitted from the data it is then checked against. The held-out split is the only honest false-veto number here, and it is poor: 874 of 2,759 held-out frames (31.7%) have the state outside the envelope fitted on episodes 0 to 39, so they come back as `VetoRecover` from the Position check. That says the envelope does not generalize across episodes. It does not say the arm is unsafe.
- Velocity: the velocity clamp starts from the measured state, so the command-to-state lag in teleop (up to 0.625 rad here) counts as a velocity violation. This gives 4,151 Velocity triggers, nearly all `Projected` (clamped, not vetoed). A deployed gate would need to know what the command is relative to, or the lag would be clamped on every frame.
- Stale never triggers on clean data, because the chunk stamp and heartbeat are both set to `t`. Its worst margin of 0.20 s only shows the timeout, not a real heartbeat.
- Injection interception: 96 of the 154 misses were on frames whose state was already outside the envelope. The gate returns `VetoRecover` before computing the hazard's own guard bit, so those count as misses under the strict definition (`any!=Allow` is still 500 for every class). The other 58 misses were not diagnosed.
- Latency: `steady_clock` around each `evaluate`, including roughly 41 ns of clock overhead. It is a host number, not a robot timing budget.
- This is not evidence that the gate is safe on a real robot. Hazards are synthetic. The dataset is a single 50-episode pick-and-place task.

## Tests

`ctest --test-dir build --output-on-failure` runs seven tests: `test_quat`, `test_poe`, `test_safety`, `test_noalloc`, `test_replay`, `neg_mix_quat_must_not_compile`, `kinguard_smoke`. All pass. Plain `KG_CHECK` is used instead of `assert` so checks stay active in Release.

Known skipped or unverified items: a step-jump near-threshold case (see above); future timestamps (negative age) are not rejected, so a chunk stamped in the future passes the Stale check; the bench hazards are synthetic; the arm geometry is nominal and not calibrated to any robot.
