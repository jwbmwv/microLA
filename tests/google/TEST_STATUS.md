# Test Status Report

**Primary Host Preset:** `host-tests`  
**Test Count:** Determined by the configured CTest preset

## Summary

The C++20 host preset covers the shipped library headers, integration scenarios, view types, numerical helpers, embedded-contract checks, and the `sensor_fusion.hpp` API surface.

The release preset adds an executable smoke test.

- `ci-release-cxx20`: runs the host suite plus `sensor_fusion_example_smoke`

## Key Covered Areas

- Linear algebra primitives: vectors, matrices, quaternions, and views
- Numerical algorithms: QR, eigenvalue paths, fast math, numerical-stability helpers
- Geometry: primitives, containment, intersection, and frustum workflows
- Embedded profile contracts: no-allocation and compile-time gating behavior
- Public sensor fusion API: orientation estimation, relative-angle extraction, observability, drift flags, and reference-pose handling

## Sensor Fusion Coverage

The dedicated sensor-fusion tests now cover:

- accelerometer-only startup rejection and tilt-only observability
- arbitrary-unit magnetometer acceptance after calibration
- directional magnetic disturbance rejection once heading is locked
- shared Mahony or EKF measurement-only fallback on gyro dropout
- calibration reset and magnetic-reference relearning
- 6-axis drift-aware heading results
- 9-axis full-3D heading recovery
- hinge-twist and swing extraction
- stale-pair and time-skew flagging, including recent-skew compensation
- policies that reject drift-enabled heading outputs
- reference-pose capture and neutralization

The maintained `examples/sensor_fusion.cpp` program is also executed in release presets through `sensor_fusion_example_smoke`.

## Validation Notes

Run `ctest --preset host-tests -N` after building to list the configured tests. Use the latest CI results for platform-specific pass and failure counts.

For the full lane matrix, see [../TEST_COVERAGE.md](../TEST_COVERAGE.md).

