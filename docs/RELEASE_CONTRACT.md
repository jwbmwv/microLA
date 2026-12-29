# MicroLA Release Contract

This document defines the support boundary for MicroLA `1.0.0-rc.1`. The canonical version is the repository `VERSION` file; Conan, vcpkg, Doxygen, the runtime API, and installed CMake metadata must match it.

## Language and Configuration

- The public API requires C++20. C++23 and C++26 facilities are optional enhancements, not a different support baseline.
- Manual library configuration requires CMake 3.13.1 or newer. The checked-in presets use schema 6 and require CMake 3.25 or newer.
- Fixed-size `Vec`, `Mat`, `Quaternion`, and sensor-fusion estimators store their normal working state inline. Core update and compute paths do not require dynamic allocation.
- Some optional APIs intentionally provide allocating overloads. Embedded builds define `MICROLA_NO_DYNAMIC_ALLOC`; applications with a process-wide allocation ban must enforce that policy in their own runtime as well.
- The CMake embedded profile propagates `-fno-exceptions` and `-fno-rtti` for GCC/Clang consumers and defines the matching MicroLA policy macros. Direct-header consumers must configure their compiler flags themselves when they require those restrictions.

## 1.x API and Compatibility

The supported source API is the documented public surface in `include/microla/`,
including the `microla::microla` CMake target and its documented configuration
options. C++20 is the minimum language level. Within 1.x, existing documented
source APIs and their observable contracts are preserved; removals require a
deprecation period and a major-version change. Correctness fixes may change
results that violated documented mathematical or state-transition contracts.

MicroLA is header-only and does not promise binary ABI compatibility across
compilers, standard libraries, architectures, SIMD settings, or alignment
configuration. Public object sizes and alignment are configuration-dependent.

## 1.0.0-rc.1 Qualification Gates

Host, package, emulation, and compile-only CI checks have passed. That is
necessary but not sufficient for the stable 1.0.0 release. Before shipping the
stable release, record evidence for the actual deployment configuration:

- [ ] Name the board, MCU/SoC, sensor parts, clocking, compiler/version, flags,
      RTOS/runtime, and linker script.
- [ ] Link the application and measure flash, static RAM, stack/call-path and
      interrupt-nesting budgets against declared product limits.
- [ ] Measure worst-case execution time and interrupt behavior under
      representative system load.
- [ ] Run board-level startup, fault-injection, and sensor-fusion tests; retain
      raw sensor traces and replay them through the regression suite.
- [ ] Review the 1.x public API and compatibility policy against the candidate
      headers and package metadata.

No physical target or deployed sensor configuration has been supplied or
qualified in this workspace. The RC is a candidate for evaluation, not evidence
that any particular board, sensor, timing budget, or whole-image memory budget is
supported.

## Package Consumers

Link `microla::microla` from `add_subdirectory` or `find_package(microla CONFIG REQUIRED)`.
The target links `micro::core`. Install [microUtil 0.1.x](../README.md#microutil-dependency) or provide the target from a parent project.
The target forwards `MICROLA_USE_LONG_DOUBLE_INTERMEDIATES` (default ON; OFF in
the embedded presets). Direct includes without this definition use `double`.
The CMake install includes `LICENSE` and `NOTICE` under `share/doc/microla` by default.

Build packages from this checkout; these commands do not assume a registry release:

```bash
# Conan 2 with a configured profile; use CMakeDeps in the consuming project.
conan create packaging/conan/microutil --no-remote -s compiler.cppstd=20
conan create . --no-remote -s compiler.cppstd=20

# Local vcpkg overlay in classic mode, run from the repository root.
vcpkg install microla --classic --overlay-ports="$PWD" --overlay-ports="$PWD/packaging/vcpkg"
```

The checkout itself is a single vcpkg port. For a directory of overlay ports,
place the checkout at `<overlay-root>/microla` and pass `--overlay-ports=<overlay-root>`,
keeping the second overlay for microUtil as CI does. Both layouts build the same local sources.

For `1.0.0-rc.1`, use unversioned `find_package(microla CONFIG REQUIRED)` and
check the exported `microla_VERSION` or `<microla/version.hpp>` string. CMake's
`find_package` version argument accepts numeric versions, not SemVer prerelease
strings; the RC package intentionally rejects version-qualified discovery so it
cannot satisfy a request for stable `1.0.0`.

The [consumer test](../tests/consumer) checks package discovery, version,
precision settings, arithmetic, an in-place linear solve and a checked inverse. CI covers default Conan and vcpkg
packages on Linux, not every optional backend or triplet.

## Ownership, Timing, and ISR Use

- Value types are safe for concurrent read-only access. Mutable algorithms, including `OrientationEstimator` and `RelativeAngleEstimator`, are not internally synchronized. Serialize updates and computations or use one estimator instance per execution context.
- Do not update an estimator concurrently from an ISR and a task without application-level ownership or synchronization. Keep ISR work bounded and defer policy changes, calibration changes, and result handling when application timing requires it.
- Sensor-fusion timestamps are seconds. A negative timestamp delta is rejected without mutating orientation state. Use `rebase_timestamp()` to choose a new local origin while preserving estimator state; rebase both sides of a relative estimator to a common origin.
- Changing calibration resets the affected estimator and clears any captured relative reference pose.

## Validation Scope

| Configuration | Evidence | Limit |
|---|---|---|
| Host C++20 | Release, sanitizer, coverage, constexpr, static-analysis, and snippet gates | Host execution does not prove target ABI, timing, or code size |
| Host C++23 / C++26 | GCC and Clang host suites; C++23 required, C++26 experimental | Constexpr math depends on the standard library's feature macro |
| Embedded host profile | Shared tests and header checks with `MICROLA_EMBEDDED`, exceptions and RTTI disabled | Hosted-only APIs are excluded; GoogleTest itself runs on the host |
| Zephyr | CI Twister runs on `qemu_cortex_m0`, `qemu_cortex_m3`, and `native_sim` | QEMU is not physical-device validation |
| Cortex-M0+, M3, M4F, M7F | Arm GNU compile-only resource smoke matrix | No board linker, startup code, peripheral integration, or hardware execution |
| AArch64 and RV64GC | CI-provisioned GNU compile-only resource smoke matrix | No local hardware execution claim |

The deterministic trace-replay suite exercises stationary and yaw motion, magnetometer innovation rejection, gyro saturation, freefall, high-g acceleration, reordering, timestamp rebasing, paired sample skew, and calibration/reference invalidation. It is a regression guard, not a substitute for recorded data from the deployed sensor and mounting geometry.

## Resource and Backend Selection

Mahony is the default lower-compute orientation backend. MEKF is opt-in and adds covariance calculations and temporary matrix/stack costs that must be reviewed on the selected compiler and MCU. Both currently retain a 6x6 covariance member, so choosing Mahony alone does not imply a smaller persistent object.

Run a target preset to generate the static report:

```bash
cmake --preset arm-cortex-m4f-compile
cmake --build --preset arm-cortex-m4f-compile
cat build/arm-cortex-m4f-compile/microla-target-resource-report.txt
```

The report contains object section sizes plus per-function GCC stack usage. It is not a whole-image flash/RAM budget or a WCET measurement. Establish application budgets after linking with the board linker script and measuring on clocked hardware under representative interrupt load.

For persistent estimator-state planning, build and run the ABI-specific size probe, then pass the expected instance counts to the calculator:

```bash
cmake --preset resource-plan
cmake --build --preset resource-plan
./build/resource-plan/microla_resource_plan > build/resource-plan/type-sizes.json
python3 scripts/estimate_sensor_fusion_footprint.py \
	build/resource-plan/type-sizes.json \
	--mahony-orientations 2 \
	--mekf-relative-pairs 1 \
	--stack-report build/arm-cortex-m4f-compile/CMakeFiles/microla_target_smoke.dir/tools/target_smoke.cpp.su
```

The calculator totals persistent estimator objects only. It reports the largest individual compiler frame from supplied `.su` files but cannot derive full call-path, ISR-nesting, linked-image, or peripheral memory bounds.

## SIMD Scope

- Scalar implementations are the portable baseline.
- NEON is for NEON-capable Arm application processors; 32-bit Arm enables the relevant compiler flag, while AArch64 relies on its target architecture support.
- CMSIS-DSP is optional and requires a compatible external CMSIS-DSP integration supplied by the application.
- MVE configuration support targets Helium-capable Cortex-M devices; verify generated kernels and timing on the chosen device.
- RISC-V compile coverage verifies the scalar-compatible build. RISC-V Vector acceleration is not a release performance promise.

## Release Evidence

Benchmark CI builds the pinned Google Benchmark 1.8.3 revision in Release mode and retains JSON plus environment metadata. Use `benchmark-ci` for comparable CI measurements and `benchmark` only for developer-native measurements. Historical values in [PERFORMANCE.md](../PERFORMANCE.md) are not release claims until reproduced.

Before shipping, run the appropriate CMake preset and test preset for the release target, review target resource artifacts, and perform board-level functional, timing, memory, and fault-injection validation for the intended sensor, compiler, and runtime configuration.
