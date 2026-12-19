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

Build flags recorded by CMake for the bench target: `-O3 -DNDEBUG -std=c++20 -arch arm64 -Wall -Wextra -Wpedantic -Werror`. No `-march=native`.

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
| `hat` / `vee`, SO(3) `exp` / `log` (Rodrigues, near 0 and near pi) | Done (tested) |
| SE(3) `exp` of a twist | Done (tested on pure translation and rotation) |
| SE(3) `log`, `Ad`, SLERP | Planned |
| PoE FK and DH FK, nominal 6-DoF arm, cross-checked | Done (tested, 1000 random q) |
| Franka Panda 7-DoF, bimanual models | Planned |
| Geometric Jacobian with finite-difference check | Planned |
| Damped-least-squares IK with null space | Planned |
| Manipulability / singularity monitor | Planned |
| RNEA inverse dynamics, M(q), g(q), friction | Planned |
| SafetyGate guardrails: NaN/Inf, embodiment (dof/horizon), stale heartbeat or chunk stamp, joint position limits, velocity limit, step-jump, floor via FK | Done (each tested for pass and veto) |
| SafetyGate guardrails: acceleration, jerk, torque envelope, human-proximity scaling, geofences, workspace envelope, singularity, capsule self-collision, obstacle clearance, wrist force, tactile spike, energy tank | Planned |
| `AuditRing` fixed-size audit log | Done (tested) |
| Zero heap allocation in `evaluate` and `audit.push` | Done (tested by counting global `operator new`) |
| CBF projector | Planned |
| PID / impedance / admittance / OSC controllers | Planned |
| RRT-Connect / PRM and time scaling | Planned |
| Chaos latency bench, 100k commands | Done (`kinguard_smoke`, synthetic) |
| nanobind Python bindings | Planned |
| ROS 2 node adapter | Planned (ROS 2 is not installed here, so nothing was written or built) |

Known limits of the floor guardrail: it checks the end-effector origin only, not links or tool tip. The arm geometry is nominal and not calibrated to any real robot.

## Verified results

Copied from one run of `./build/kinguard_smoke` and `./build/test_noalloc` on the quickstart build above.

| Item | Value |
|---|---|
| CPU | Apple M1 (`sysctl machdep.cpu.brand_string`) |
| Compiler | Apple clang 21.0.0 (clang-2100.4.1.1), `-std=c++20` |
| Flags | `-O3 -DNDEBUG -std=c++20 -arch arm64 -Wall -Wextra -Wpedantic -Werror` |
| Commands | 100,000 (seed 20260101) |
| Planted hazards | 9,967 (nan_burst 1657, teleport 1692, table_dive 1678, over_velocity 1615, joint_limit_overrun 1642, stale_timestamp 1683) |
| Intercepted hazards | 9,967 |
| Uninterpreted hazards | 0 |
| Valid commands | 90,033 |
| False vetoes on valid | 0 |
| Latency p50 / p95 / p99 / p99.9 / max | 4.916 / 5.250 / 5.417 / 8.417 / 109.292 µs |
| Timer | steady_clock around each `evaluate`, includes clock overhead; smallest nonzero timer step 41.0 ns |
| No-alloc test | 10,000 `evaluate` + `audit.push`: 0 heap allocations (positive control: 1) |
| PoE vs DH FK | 1000 random q, max abs diff 7.772e-16 (tolerance 1e-9) |

Latency varies between runs. Three runs of the smoke binary gave p50 of 4.833, 4.750 and 4.916 µs. The hazard generator is synthetic and the interception rate is 100% by construction for these six types; it does not measure detection quality on real policies.

## Tests

`ctest --test-dir build --output-on-failure` runs six tests: `test_quat`, `test_poe`, `test_safety`, `test_noalloc`, `neg_mix_quat_must_not_compile`, `kinguard_smoke`. All pass. Plain `KG_CHECK` is used instead of `assert` so checks stay active in Release.
