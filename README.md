# KinGuard-SE3

A header-only C++20/Eigen pre-execution safety gate that checks learned-policy action chunks before they reach a robot, with Lie-group kinematics for the arm model. Inspired by ISO/TS 15066; not compliant with it.

## Data flow

```mermaid
flowchart LR
    P[VLA policy] -->|action chunk| G{SafetyGate<br/>evaluate}
    G -->|Allow / Projected| C[Safe command]
    G -->|VetoHold / VetoRecover| H[Hold or recover]
    G -.-> A[(AuditRing)]
    G -.->|optional, evaluate_ext| E[6 extra guards]
    classDef done fill:#dfe8d6,stroke:#4b6b3a;
    classDef planned fill:#f2f2f2,stroke:#999,stroke-dasharray: 4 3;
    class G,A,E done;
    class C,H planned;
```

Implemented: `SafetyGate` (7 guards), the optional extra-guard layer `evaluate_ext`, `AuditRing`, PoE/DH kinematics, quaternion and SO(3) types, damped-least-squares IK with joint limits, RNEA inverse dynamics, RRT-Connect, a one-step CBF filter for joint limits and the floor, and pybind11 Python bindings. Planned: the executor side (`C`, `H`) and everything in the checklist below marked planned.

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
| SE(3) `log`, `Ad`, SLERP | Done (tested: exp/log round-trip incl. near pi, `Ad` identity, SLERP endpoints / antipodal / unit norm) |
| PoE FK and DH FK, nominal 6-DoF arm | Done (hand-computed absolute poses, plus PoE vs DH over 1000 random q) |
| Franka Panda 7-DoF, bimanual models | Planned |
| Geometric Jacobian with finite-difference check | Done (space Jacobian, tested against central differences at 50 random q) |
| Damped-least-squares IK (null-space term not built: the 6-DoF arm is not redundant), joint limits via `IkOptions::q_min/q_max` (start projected, every step clamped) | Done (tested: FK round-trip, 191 of 200 random targets converged, worst converged pose error 1.122e-09; in-box target converges from an out-of-box start, unreachable-in-box target stays inside the box and is not converged) |
| Manipulability / singularity monitor | Planned |
| RNEA inverse dynamics, M(q), g(q), friction | Done (tested: hand-computed 1-DoF and 2-DoF cases, 1-DoF with COM offset and inertia about COM; 6-DoF gravity vs dU/dq and M(q) symmetric and positive definite over 100 random q, for origin-mass and distinct-COM link sets; link inertia is a placeholder, not identified) |
| SafetyGate guardrails: NaN/Inf (state, chunk, clocks, limits), embodiment (dof/horizon), stale heartbeat or chunk stamp (a stamp in the future is vetoed), joint position limits, velocity limit, step-jump, floor via FK | Done (each tested for pass and catch; NaN/Inf and projection closure tested, plus a seeded fuzz test) |
| Extra guards: acceleration, jerk, workspace box, singularity (sigma_min of the 6x6 space Jacobian), capsule self-collision, geofence keep-out box | Done as the optional `evaluate_ext` layer (`gate_ext.hpp`), not inside `SafetyGate::evaluate`, so the 7-guard `Guard` enum, `kNumGuards` and `GateVerdict` are unchanged. Each guard is tested for accept, reject, boundary and NaN (`test_guards_ext`) and for pass and veto through `evaluate_ext` (`test_gate_ext`). 0 heap allocations over 2000 `evaluate_ext` calls with all six enabled. Capsule: pairs that are adjacent or share a joint point are skipped; the placeholder wrist has X3 == X5, which made every pose veto before this fix |
| SafetyGate guardrails: torque envelope, human-proximity scaling, obstacle clearance, wrist force, tactile spike, energy tank | Planned (6 of the 19 planned) |
| `AuditRing` fixed-size audit log | Done (tested) |
| Zero heap allocation in `evaluate` and `audit.push` | Done (tested by counting global `operator new`) |
| CBF filter (projector) for joint limits and floor (one-step, next-state checked) | Done (`test_cbf`; not one of the 19 guardrails; tested: 5000 random safe states keep the next state safe; floor row binds exactly at the bound; backtracking fires with scale 2^-7) |
| PID / impedance / admittance / OSC controllers | Planned |
| RRT-Connect (joint space, floor and joint-limit validity, shortcut smoothing) | Done (tested: `test_rrt`); PRM and time scaling Planned |
| Chaos latency bench, 100k commands | Done (`kinguard_smoke`, synthetic) |
| Real-trajectory replay through the gate: svla_so101_pickplace, koch_pick_place_1_lego, aloha_sim_insertion_human (two 6-DoF arms), per-dataset table and margin sweep | Done (`kinguard_replay`, `test_replay`); Floor guard not evaluated in replay |
| Python bindings (pybind11, `-DKINGUARD_PYTHON=ON`): fk, ik, rnea, rrt_connect, Limits, SafetyGate.evaluate | Done (tested: `tests/test_bindings.py`, 9 tests; `scripts/py_demo.py`) |
| ROS 2 node adapter | Planned (ROS 2 is not installed here, so nothing was written or built) |

**Guardrail count (19 planned).** The 19 are 7 base `SafetyGate` guards + 6 extra guards + 6 planned `SafetyGate` guardrails (torque envelope, human-proximity scaling, obstacle clearance, wrist force, tactile spike, energy tank). 13 of 19 are built. 12 of the 13 have a test that asserts a veto verdict (`VetoHold` or `VetoRecover`):

- Base 6 with a veto test (`tests/test_safety.cpp`): NonFinite (VetoHold), Embodiment (wrong dof, VetoRecover), Stale (VetoHold, future stamps too), Position (state outside the box, VetoRecover), StepJump (VetoHold), Floor (VetoHold).
- Extra 6 (`tests/test_gate_ext.cpp`): Accel, Jerk, Workspace, Singularity, Capsule, Geofence (each VetoHold through `evaluate_ext`).
- Velocity is built and tested, but it is enforced by projection only (scaled-down chunk, `Projected`, asserted in `test_safety`). It has no veto test, and it is not counted in the 12.

6 remain planned. The CBF projector (`include/kinguard/safety/cbf.hpp`, `tests/test_cbf.cpp`) is built and tested and is not counted in the 19. Earlier text said it was planned; that was wrong.

Known limits of the floor guardrail: it checks the lowest of joint axes 2 to 6 and the EE origin against a fixed plane `z = floor_z` (normal +z). Joint 1 is skipped because its axis sits at base height for every q. The arm geometry is a placeholder: no SO-101 URDF or link lengths were found in the datasets, so nothing is calibrated.

## Verified results

Smoke output below is the verbatim stdout of run 1 of 5 (`./build/kinguard_smoke`, same build as above). Runs 2 to 5 match run 1 on every line except the latency lines; the checksum (1857559) was identical in all 5 runs. The checksum and planted counts differ from the earlier README (checksum 1862902, 9998 planted) because the floor guard now checks joint axes 2 to 6 plus the EE, which changes the generated floor samples. Interception and false-veto results are unchanged at 100% and 0.

Re-run on 2026-12-19 with the current build (after the capsule, future-stamp and IK changes): checksum 1857559, and every planted, intercepted, near-threshold, verdict and audit line matched run 1 below. The latency line from that re-run is not quoted, because it was not a controlled timing run.

```
kinguard_smoke: chaos bench, seeded (seed 20260101), commands = 100000
build flags : -O3 -DNDEBUG -std=c++20 -arch arm64 -Wall -Wextra -Wpedantic -Werror
compiler    : 21.0.0 (clang-2100.4.1.1)
cpu         : Apple M1
floor_z = 0.000 m, step_jump_max = 0.30 rad, v_max*dt = 0.020 rad/step, heartbeat_timeout = 0.20 s
planted_hazards      : 9920 (hazard rate 0.10)
  nan_burst              planted    892  intercepted    892
  teleport               planted    928  intercepted    928
  table_dive             planted    936  intercepted    936
  over_velocity          planted    867  intercepted    867
  joint_limit_overrun    planted    915  intercepted    915
  stale_timestamp        planted    865  intercepted    865
  stale_heartbeat_only   planted    905  intercepted    905
  near_overrun_1e-3      planted    906  intercepted    906
  near_velocity_1e-3     planted    906  intercepted    906
  near_floor_1e-3        planted    902  intercepted    902
  near_stale_1e-3        planted    898  intercepted    898
intercepted_hazards  : 9920
unintercepted_hazards: 0
valid_commands       : 90080
near_threshold_valid : 4972 (limit 1278, velocity 1213, floor 1220, stale 1261; epsilon 1e-03)
false_vetoes_on_valid: 0 (near-threshold valid: 0)
verdicts             : Allow 90080, Projected 3533, VetoHold 6387, VetoRecover 0
audit ring           : 256 retained of 100000 total
latency_us (gate.evaluate, steady_clock around each call; includes clock overhead,
            empty steady_clock pair: median 41.0 ns, smallest nonzero 41.0 ns): n = 100000
  p50 7.250  p95 8.084  p99 16.125  p99.9 34.875  max 3489.084
checksum 1857559
RESULT: PASS (unintercepted hazards = 0, false vetoes on valid = 0)
```

Latency over 5 runs (from the `latency_us` line of each run):

| Percentile (µs) | Min over 5 runs | Max over 5 runs |
|---|---|---|
| p50 | 6.792 | 7.250 |
| p95 | 7.250 | 8.084 |
| p99 | 7.459 | 16.125 |
| p99.9 | 16.625 | 34.875 |
| max | 57.625 | 3489.084 |

The timer is `steady_clock` around each `evaluate` call, so the numbers include clock overhead. The tail (p99.9 and max) is noisy and changes between runs; read p50 and p95 as the stable figures.

Also measured, from `./build/test_noalloc`:

```
test_noalloc
  positive control: explicit ::operator new counted (1): ok
  gate.evaluate + audit.push x 10000: heap allocations = 0 (sink=211744)
test_noalloc: all passed
```

PoE vs DH FK over 1000 random q (`test_poe`): max abs diff 7.772e-16 (tolerance 1e-9). The DH matrices come from the same `kNominalArmDh` table used by the PoE model, so this agreement checks the screw and `se3_exp` construction, not the geometry itself.

The hazard generator is synthetic, and the interception rate is 100% by construction for these 11 kinds. The run measures the gate on its own test distribution; it does not measure detection quality on real policies.

Near-threshold cases: the bench plants hazards 1e-3 past each threshold (joint limit, per-step velocity, floor, heartbeat timeout) and valid commands 1e-3 inside each. In run 1, 4972 near-threshold valid commands (limit 1278, velocity 1213, floor 1220, stale 1261) were all Allow (`false_vetoes_on_valid: 0`), and every near-threshold hazard was intercepted. Step-jump has no near-threshold case.

## Real data replay

Replays recorded real arm trajectories through `SafetyGate` per dataset and reports what the gate does on them. The output is measured on these datasets only; it is not evidence that any arm is safe.

**Datasets and units (all joint units UNCONFIRMED).**

| Manifest name | Source | fps | Episodes | Frames | Values seen | Conversion in exporter |
|---|---|---|---|---|---|---|
| `svla_so101_pickplace` | `lerobot/svla_so101_pickplace`, Apache-2.0, https://huggingface.co/datasets/lerobot/svla_so101_pickplace | 30 | 50 | 11,939 | about -100..100; `lift` and `elbow` hit exactly -100 and +100 | degrees to radians applied (the brief's assumption; the data looks like LeRobot's normalized range, so this is probably wrong) |
| `koch_pick_place_1_lego` | local copy in `datasets/` (license not checked) | 30 | 102 | 39,693 | about -107..119 | none (raw) |
| `aloha_left`, `aloha_right` | `aloha_sim_insertion_human`, local copy (license not checked) | 50 | 50 each | 25,000 each | about -1..1.2 | none (raw). The 14-dim bimanual vector is split into two 6-DoF arms: left = dims 0..5, right = dims 7..12. Gripper dims 6 and 13 are dropped because the gate models 6 arm joints. |

The exporter writes `data/<name>.csv` and `data/manifest.csv` (name, csv, fps, dims, episodes, frames, unit, note). Every unit value is marked unconfirmed. The svla `meta/info.json` says `robot_type: so100_follower`; the koch and aloha robot types were not checked.

**How to run** (from the repo root):

```sh
python scripts/export_trajectories.py   # writes data/*.csv and data/manifest.csv
./build/kinguard_replay                                                                          # per-dataset replay + injection + margin sweep
```

If the manifest is missing, `kinguard_replay` prints a message and exits 0.

**What the replay does** (`bench/replay.cpp`; helpers in `bench/replay_core.hpp`):

- `State` = `observation.state[t]` (6 joints). `Chunk` = recorded actions `a[t..]` inside the same episode, `h <= 16`, spaced `1/fps`. `Context.now = t_stamp = t`, heartbeat assumed every frame (the data has none).
- Split: the first 80% of episode ids (sorted) fit the envelope (svla 0..39, koch 0..80, aloha 0..39); the rest are held out.
- Envelope (`fit_envelope`, documented in `bench/replay_core.hpp`): per joint, the box is `[P0.5, P99.5]` of the train state and action values (trim 0.5% per tail), widened on each side by `margin * (P99.5 - P0.5)`. Default `margin = 0.10`. Velocity limit = 1.2 x the largest per-frame action change. `step_jump_max` = 1.2 x the largest `|action - state|` (command-to-state lag). Floor disabled.
- Injection magnitudes come from the margin-0 reference envelope, and the same seeded frames are used at every margin. The sweep therefore changes only the gate's limits.
- Strict catch = expected guard bit set AND verdict != Allow. `!=Allow` drops the bit check. `rate(attr)` counts only attributable injections, where the expected bit is not already set on the clean frame (`confnd` = excluded). `old-rate` is the previous definition, which counts clean-frame bits as caught.
- Miss classes (each strict miss gets exactly one; a `KG_CHECK` asserts the sum): `state_out` = the state was already outside the fitted box, so the gate returns `VetoRecover` at the Position check and never runs Stale or StepJump. `box_clamp` = the expected bit is clear because the position clamp runs first and the clipped ramp no longer violates the velocity limit. `below_thr` and `other` (no miss of either kind on these datasets).

**Per-dataset summary** (`./build/kinguard_replay`, margin 0.10; latency varies between runs):

```
per-dataset summary (margin 0.10)
dataset                   fps   frames   eps   heldout heldout_fv%  inj_caught%   p50_us   p99_us   misses
svla_so101_pickplace       30    11939    50      2759      30.16%       94.16%    6.917   11.292      133
koch_pick_place_1_lego     30    39693   102      7931       0.00%       98.56%    7.750   17.000       34
aloha_left                 50    25000    50      5000       0.72%       99.92%    6.667    7.833        2
aloha_right                50    25000    50      5000       0.00%       99.96%    6.667   15.000        1
```

**svla detail** (verbatim from the same run):

```
== svla_so101_pickplace  (6 arm joints, fps 30, dt 0.03333 s; csv data/svla_so101_pickplace.csv)
frames 11939, episodes 50; fit on episodes < 40 (9180 train frames), held-out episodes >= 40: 2759 frames
envelope (trim 0.5% tails, margin 0.10 of range): q_min -1.270 -1.917 0.187 0.488 -1.644 -0.042 | q_max 1.755 0.267 1.882 1.792 -0.287 0.626 | v_max 4.851 6.455 4.404 3.792 2.025 8.497 (units unconfirmed), step_jump_max 0.7494
verdicts: Allow 6908, Projected 4199, VetoHold 0, VetoRecover 832
held-out false vetoes (VetoHold+VetoRecover): 832 / 2759 = 30.16%; held-out projected: 918
guard        triggers   worst margin (< 0 = violated)
NonFinite           0   inf
Embodiment          0   inf
Stale               0   0.20000
Position         1020   -0.36138
Velocity         4181   -0.40934
StepJump            0   0.12490
Floor               -   not evaluated
latency_us (gate.evaluate, n = 11939): p50 6.917  p99 11.292  max 54.459
injection (500 per class, seed 20260101, hazards from margin-0 reference envelope):
hazard          planted  confnd  attrib  caught  rate(attr)  old-rate !=Allow    vetoed  misses by class
nan_burst           500       0     500     500     100.00%   100.00%     500       500  state_out=0 box_clamp=0 below_thr=0 other=0 
teleport_jump       500       0     500     476      95.20%    95.20%     500       500  state_out=24 box_clamp=0 below_thr=0 other=0 
over_velocity       500     185     315     242      76.83%    85.40%     500        99  state_out=34 box_clamp=39 below_thr=0 other=0 
limit_overrun       500      38     462     462     100.00%   100.00%     500        31  state_out=0 box_clamp=0 below_thr=0 other=0 
stale_timestamp     500       0     500     464      92.80%    92.80%     500       500  state_out=36 box_clamp=0 below_thr=0 other=0 
margin sweep (same hazards; default margin 0.10):
  margin    heldout_fv%      nan_burst  teleport_jump  over_velocity  limit_overrun stale_timestamp  all_attr%
    0.00         42.66%        100.00%         90.60%         64.29%        100.00%         88.00%     89.58%
    0.05         32.26%        100.00%         95.00%         70.79%        100.00%         92.60%     93.22%
    0.10         30.16%        100.00%         95.20%         76.83%        100.00%         92.80%     94.16%
    0.20          7.43%        100.00%         99.00%         90.46%          0.00%         97.80%     76.85%
    0.30          0.00%        100.00%        100.00%         95.05%          0.00%        100.00%     77.64%
    0.50          0.00%        100.00%        100.00%        100.00%          0.00%        100.00%     78.29%
```

**svla margin sweep and tradeoff.** The held-out false-veto rate versus margin, with the same hazards at each row. The default `0.10` row is the one above.

```
margin sweep (same hazards; default margin 0.10):
  margin    heldout_fv%      nan_burst  teleport_jump  over_velocity  limit_overrun stale_timestamp  all_attr%
    0.00         42.66%        100.00%         90.60%         64.29%        100.00%         88.00%     89.58%
    0.05         32.26%        100.00%         95.00%         70.79%        100.00%         92.60%     93.22%
    0.10         30.16%        100.00%         95.20%         76.83%        100.00%         92.80%     94.16%
    0.20          7.43%        100.00%         99.00%         90.46%          0.00%         97.80%     76.85%
    0.30          0.00%        100.00%        100.00%         95.05%          0.00%        100.00%     77.64%
    0.50          0.00%        100.00%        100.00%        100.00%          0.00%        100.00%     78.29%
```

Reading the sweep: on svla, held-out false vetoes fall from 30.16% at margin 0.10 to 7.43% at 0.20 and 0.00% at 0.30. The cost is `limit_overrun`: it is caught 100% at margin up to 0.10 and 0% from 0.20 on, because the injected overrun sits 0.15 of the reference range past the joint edge, and a margin of 0.15 or more contains it. That 0.15 is this code's choice, so the 0% is a property of the injected size, not a general result. Koch and the aloha arms already have 0.00% to 0.72% held-out false vetoes at margin 0.10. The default stays at 0.10 as a baseline, not as a recommendation (decision recorded 2026-12-19: kept at 0.10 and not tuned on the held-out episodes; the replay method was not changed; re-running `./build/kinguard_replay` on 2026-12-19 reproduced the frames, held-out, false-veto, injection-catch and miss columns of the table above; the p50/p99 latency columns differed and are not used as results): on svla no margin in the sweep gives both a low false-veto rate and full overrun coverage.

**Caveats.**

- Units: unconfirmed for every dataset. The svla values are probably not degrees, so the svla rad numbers are not physical radians.
- The envelope is fitted on train episodes and checked on held-out ones; the held-out false-veto rate is the only honest one here. On svla, 832 of 2,759 held-out frames have the state outside the fitted box and come back as `VetoRecover` from the Position check. The envelope does not generalize across episodes on that dataset.
- Velocity: the velocity clamp starts from the measured state, so teleop command-to-state lag counts as a velocity violation. svla has 4181 Velocity triggers, mostly `Projected` (clamped, not vetoed).
- Stale never triggers on clean data, because the chunk stamp and heartbeat are both set to `t`.
- Old diagnosis, superseded: the previous README reported 154 misses on svla, of which 96 were state-outside and 58 were unexplained. That used the old envelope and the old definition. The new run has 133 attributable svla misses: 94 `state_out` (teleport 24, over_velocity 34, stale 36), 39 `box_clamp` (over_velocity), and 0 `other`. I did not recover the old 58 partition, so the mapping from the old 58 to the new classes is unverified.
- Latency: `steady_clock` around each `evaluate`, including about 41 ns of clock overhead. It is a host number, not a robot timing budget.
- Floor guard is not evaluated in replay (placeholder geometry, unconfirmed units).
- Not evidence that the gate is safe on a real robot. Hazards are synthetic.

## Tests

`ctest --test-dir build --output-on-failure` runs 13 tests in the default build (measured 2026-12-19: `100% tests passed out of 13`) (`test_quat`, `test_poe`, `test_safety`, `test_noalloc`, `test_replay`, `test_ik`, `test_rnea`, `test_cbf`, `test_guards_ext`, `test_rrt`, `test_gate_ext`, `neg_mix_quat_must_not_compile`, `kinguard_smoke`), and 14 with `-DKINGUARD_PYTHON=ON` (adds `test_bindings`; measured: `100% tests passed out of 14`). Plain `KG_CHECK` is used, so checks stay active in Release.

## Python bindings

Build the module into `build/python/kinguard*.so`, using a venv with pybind11 (the default build does not need it):

```sh
python3 -m venv .venv && .venv/bin/pip install pybind11 pytest numpy
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DKINGUARD_PYTHON=ON -DPython_EXECUTABLE=$PWD/.venv/bin/python
cmake --build build -j && ctest --test-dir build --output-on-failure
.venv/bin/python scripts/py_demo.py
```

Exposed: `fk(q)`, `ik(target, q0, q_min=None, q_max=None)`, `rnea(q, qd, qdd)`, `rrt_connect(start, goal, floor_z, q_min, q_max, ...)`, `Limits`, and `SafetyGate(limits).evaluate(q, chunk, t_stamp, now, last_heartbeat)`. The arm is the same nominal placeholder geometry, so the numbers carry the same caveats as the C++ side. `.venv/bin/python -m pytest -q tests/test_bindings.py` measured `9 passed`.

Known skipped or unverified items: IK has no null-space term; 9 of 200 IK test targets did not converge; RNEA link inertias are placeholders; CBF uses a fixed 100-iteration Dykstra (not converged) and linearized floor rows, with a one-step check only (no between-sample guarantee); the zero-allocation test does not cover IK, RNEA or CBF; the bench and replay hazards are synthetic; joint units are unconfirmed for all datasets; no SO-101 URDF or link lengths were found in the datasets, so the arm geometry is a placeholder; the floor guard checks joint axes 2 to 6 and the EE only; the svla degree-to-radian conversion is an assumption the data contradicts; koch and aloha robot identity was not checked; the old 58-miss partition was not recovered; no hardware was tested.
