# Test Coverage

**Baseline:** C++20 minimum, Linux validation guidance

## Current Validation Summary

| Lane | Result | Notes |
|------|--------|-------|
| `format-check` | Pass | `clang-format-18 --dry-run -Werror` over `include/`, `tests/`, `examples/`, and `benchmarks/` |
| `host-tests` | Run `ctest --preset host-tests` | Host Google Tests plus embedded-contract tests |
| `embedded-tests` | Run `ctest --preset embedded-tests` | GCC and Clang run shared tests with exceptions and RTTI disabled; hosted-only APIs are excluded |
| `newer-standards` | [Host suite by dialect](../docs/Cpp_Standard_Optimizations.md#verification) | Required GCC/Clang C++23 and experimental C++26 |
| `package-consumers` | [External CMake project](consumer/) | Source, installed, Conan 2 and local vcpkg overlay consumers |
| Documentation snippets | `python3 scripts/verify_snippets.py --require-compiled-in README.md QUICKSTART.md QUICK_REFERENCE.md docs/SENSOR_FUSION.md` | Each named document must have a standalone C++20 example that passes syntax checking |
| `ci-release-cxx20` | Run `ctest --preset ci-release-cxx20` | Includes `sensor_fusion_example_smoke` |
| `coverage-ci` | Run `ctest --preset coverage-ci` | Coverage-instrumented tests |
| `sanitizers-ci` | Run `ctest --preset sanitizers-ci` | ASan + UBSan + alignment validation |
| `constexpr-cxx20` | Run `ctest --preset constexpr-cxx20` | Dedicated C++20 constexpr validation |
| `static-analysis` | Pass | Exact CI-style `clang-tidy` header gate, `examples/*.cpp` gate, and `cppcheck --force` all completed cleanly after the C++20 modernization follow-up |
| `diagram-regeneration` | Pass | `scripts/generate_diagrams.sh` regenerated PNG, SVG, and PDF assets successfully |

## Dated Validation Evidence

**Recorded:** 2026-07-25 on Linux. This is a release-engineering snapshot, not a
claim that every target has executed on physical hardware.

| Surface | Evidence | Result | Boundary |
|---|---|---|---|
| Host release | `ctest --preset host-tests` | 553/553 passed | Native Linux execution only |
| Embedded preset | `ctest --preset embedded-tests` | 553/553 passed | The main test target did not inherit the embedded compiler policy at that time; this result does not establish embedded coverage |
| Sanitizers | `ctest --preset sanitizers-ci` with ASan, UBSan, and alignment checks | 553/553 passed | Clang/Linux only |
| Coverage instrumentation | `ctest --preset coverage-ci` | 553/553 passed | Measures host code paths; it is not a target coverage result |
| Sensor-fusion replay | `ctest --test-dir build/host-tests -R SensorFusionTraceReplay` | 3/3 passed | Deterministic fixtures cover fault and timing transitions, not deployment sensor traces |
| Documentation snippets | `python3 scripts/verify_snippets.py --require-compiled` | 2 standalone snippets compiled; 71 fragments explicitly skipped | Fragments and placeholders are reported rather than treated as compiled programs |
| Arm compile-only resource profiles | Cortex-M0+, M3, M4F, and M7F presets | Passed locally; object-size and `.su` reports emitted | No board linker script, peripheral integration, or hardware execution |
| AArch64 and RV64GC compile-only resource profiles | CI `arm-target-compile` matrix | CI-provisioned; not rerun locally | No local toolchain or runtime execution claim |
| Zephyr QEMU | CI `zephyr-qemu` job | CI-provisioned for Cortex-M0, Cortex-M3, and native simulation | External Zephyr workspace and SDK required |
| Zephyr Renode nRF52840 | CI `zephyr-renode-nrf52840` job | CI-provisioned Cortex-M4F SoC runtime lane | No local Renode installation or physical-device claim |

## Known Validation Gaps

- Windows and macOS execution remain CI-only and were not rerun in this Linux workspace.
- QEMU and Renode validate software and selected SoC models, not a board's wiring, clocks, sensors, interrupt load, flash/RAM layout, or worst-case execution time.
- AArch64 and RV64GC builds are compile-only CI checks; they do not provide runtime or hardware validation.
- The sensor-fusion replay suite is intentionally deterministic. Release qualification still requires recorded traces from the deployed sensor, mounting geometry, and timing source.
- Markdown fragments without a complete standalone program are visible as skipped in the snippet report. Promote high-risk fragments to maintained standalone examples when they become a support contract.

## Coverage Highlights

- `sensor_fusion.hpp` now has direct automated host coverage through `tests/google/test_sensor_fusion.cpp`.
- The sensor-fusion coverage now also includes arbitrary-unit magnetometer acceptance, directional magnetic disturbance rejection, shared Mahony or EKF gyro-dropout fallback, calibration-reset behavior, and recent-skew compensation.
- The maintained `examples/sensor_fusion.cpp` program is now exercised by `sensor_fusion_example_smoke` in the release preset, so the documented fusion flow is not compile-only.
- Embedded allocation-contract coverage remains explicit through the dedicated embedded-contract suite.

## Local Limits

- The Windows and macOS matrix jobs were not run locally in this Linux workspace.
- The Zephyr QEMU workflow was not run locally because it requires the external Zephyr workspace and SDK setup performed by CI.
- Windows, macOS, and Zephyr-QEMU remain the only CI surfaces not rerun in this Linux workspace.
- The exact CI-style `static-analysis` lane was rerun locally after the modernization cleanup and now passes in this Linux workspace.

## Recommended Canonical References

- Use this file for the current lane-by-lane status.
- Use `tests/google/TEST_STATUS.md` for the host-test surface summary.
- Use `tests/TEST_COMPLETENESS_REPORT.md` for a higher-level assessment of what is and is not covered.

## Numerical accuracy regression gate

Linux CI runs the following commands with both 0 and 1 for
`MICROLA_USE_LONG_DOUBLE_INTERMEDIATES`. Set `MICROUTIL_INCLUDE` to the
installed microUtil include directory.

```bash
g++ -std=c++20 -O2 -Iinclude -isystem "$MICROUTIL_INCLUDE" \
    -DMICROLA_USE_LONG_DOUBLE_INTERMEDIATES=0 tests/numerical_accuracy.cpp -o /tmp/accuracy
python3 scripts/check_numerical_accuracy.py /tmp/accuracy
```

Seed 314159 generates 10,000 symmetric 3×3 systems with reciprocal infinity
condition at least 0.01. Every fourth case has a zero diagonal. Each system
also gains two rows for a 5×3 least-squares test. Inputs cycle through common
scales of 2⁻⁶⁰, 1 and 2⁶⁰. Python computes adjugates and determinants with
exact integers, using normal equations only for the independent least-squares
reference. It rounds the final ratios and separately evaluates residuals
from the returned vectors using double products and `math.fsum`.

Limits are multiples of the output type's machine epsilon. Forward errors
use relative infinity norms. The last two rows allow for residual rounding.

| Metric | float | double |
|---|---:|---:|
| LU forward error | 2 | 64 |
| LDLT forward error | 2 | 96 |
| Refined LU forward error | 2 | 32 |
| Pivoted QR forward error | 2 | 384 |
| Relative reciprocal condition error | 2 | 64 |
| Worst square solve backward error | 2 | 6 |
| Absolute discrepancy in reported refined backward error | 1 | 1 |
| Increase in backward error after refinement | 1 | 1 |

These limits apply to this corpus. Near-singular and deficient systems require
separate tests for tolerance and failure behavior.
