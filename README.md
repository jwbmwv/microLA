# MicroLA

A lightweight, header-only C++20 linear algebra library optimized for embedded systems and real-time applications.

## Features

- **Header-only**: No compilation required, just include the headers
- **Fixed-size core types**: `Vec`, `Mat`, and `Quaternion` store data inline with no heap allocation for core arithmetic
- **C-friendly layouts**: Core math types are standard-layout and trivially copyable for DMA and C interop
- **Default template parameters**: Use `Vec<>`, `Mat<>`, `Quaternion<>` for common float types
- **SIMD-aware**: Scalar paths are always available; optional NEON, CMSIS-DSP, and MVE configuration depends on the target, toolchain, and supplied external libraries
  - **NEON**: Intended for NEON-capable Arm application processors
  - **CMSIS-DSP**: Requires an application-provided CMSIS-DSP dependency on supported Cortex-M devices
  - **MVE**: Configuration support is available for Helium-capable Cortex-M profiles; application workloads must measure the resulting code on target
- **C++20 baseline with forward-looking feature gates**: Uses C++20 directly and enables C++23/C++26 improvements when available
- **Embedded-aware APIs**: Caller-provided buffer overloads are available for allocation-sensitive paths such as QR eigenvalue extraction
- **Namespaced**: All classes in `microla` namespace to avoid pollution
- **Versioned**: Runtime version API for compatibility checking
- **Type-safe**: Compile-time dimension checking prevents errors
- **Const-correct**: Full const correctness throughout the API
- **Sanitizer-tested**: CI runs ASan and UBSan configurations on the host test suite
- **Embedded-friendly**: Designed for microcontrollers with limited resources
- **Rich utilities**: Mathematical constants, angle utilities, interpolation, swizzling
- **Sensor fusion ready**: Coordinate transforms, safe normalization, Euler/quaternion conversions, and documented SI-unit conventions
- **Kalman filtering**: Standard and Extended Kalman Filters for state estimation
- **Safe math**: Protected operations with overflow/underflow detection and clamping
- **Fast math**: Optional approximations for applications that choose their accuracy/performance trade-off
- **Numerical stability**: Kahan summation, stable hypot, condition number checks

## Quick Start

Use C++20 and [microUtil core](#microutil-dependency). For standalone builds, set up the dependency before running any preset.

### As a Git Submodule

```bash
# Add both dependencies to your project
git submodule add https://github.com/jwbmwv/microUtil.git external/microUtil
git submodule add https://github.com/jwbmwv/microLA.git external/microla
git submodule update --init --recursive
```

```cmake
set(MICROUTIL_WITH_ETL OFF CACHE BOOL "")
set(MICROUTIL_WITH_MDSPAN OFF CACHE BOOL "")
add_subdirectory(external/microUtil) # provides micro::core
add_subdirectory(external/microla)
target_link_libraries(your_target PUBLIC microla::microla)
```

### Installed CMake package

```bash
cmake -S . -B build/package -DCMAKE_PREFIX_PATH=/path/to/microUtil/install -DCMAKE_INSTALL_PREFIX="$PWD/build/install"
cmake --install build/package
```

Configure the consumer with both installation prefixes, for example
`-DCMAKE_PREFIX_PATH="/absolute/path/to/build/install;/path/to/microUtil/install"`.
The Conan recipe and local vcpkg overlay declare microUtil as a transitive
dependency. From this checkout, create the Conan dependency and microLA packages:

```bash
conan create packaging/conan/microutil -s compiler.cppstd=20
conan create . -s compiler.cppstd=20
```

For vcpkg classic mode, provide both overlay directories:

```bash
vcpkg install microla --classic --overlay-ports="$PWD" --overlay-ports="$PWD/packaging/vcpkg"
```

```cmake
find_package(microla CONFIG REQUIRED)
target_link_libraries(your_target PRIVATE microla::microla)
```

### As a Zephyr Module

1. Add to your `west.yml`:

```yaml
manifest:
  projects:
    - name: microutil
      url: https://github.com/jwbmwv/microUtil.git
      revision: 87f18c85c121bd422fe64885ce106b8d82ab6b14
      path: modules/lib/microutil
    - name: microla
      url: https://github.com/jwbmwv/microLA.git
      revision: main
      path: modules/lib/microla
```

2. Enable both modules in [prj.conf](#integration-with-zephyr) and link the target in your application's `CMakeLists.txt`.

```cmake
# MicroLA is automatically available as a Zephyr module
target_link_libraries(app PUBLIC microla)
```

### Direct Include

Add both microLA `include/` and microUtil `include/` to your include path:

```cpp
// Option 1: Core API plus explicit version and geometry headers
#include <microla/microla.hpp>   // Includes all vector/matrix components
#include <microla/geometry.hpp>
#include <microla/version.hpp>

// Option 2: Modular includes (faster compile times)
#include <microla/constants.hpp>     // Mathematical constants (can be used independently)
#include <microla/vector.hpp>        // Base Vec<T,N> template
#include <microla/matrix.hpp>        // Base Mat<T,R,C> and SquareMat<T,N> templates
#include <microla/quaternion.hpp>    // Quaternion rotations
#include <microla/safe_math.hpp>     // Safety-critical operations
#include <microla/fast_math.hpp>     // Fast approximations
#include <microla/numerical_stability.hpp>  // Kahan summation, stable hypot
#include <microla/geometry.hpp>      // Ray, Plane, AABB, Sphere, Triangle, Frustum
#include <microla/kalman.hpp>        // Standard Kalman filter
#include <microla/extended_kalman.hpp> // Extended Kalman filter
#include <microla/version.hpp>       // Runtime version API

using namespace microla;

int main() {
    Vec<float, 3> v(1.0f, 2.0f, 3.0f);
    Quaternion<float> q(Vec<float, 3>(0, 0, 1), 1.57f);
    return version_at_least(0, 0, 1) && q.rotate(v).z() == 3.0f ? 0 : 1;
}
```

## Usage Examples

### Vector Operations

```cpp
#include <microla/microla.hpp>

using namespace microla;

Vec<float, 3> a(1.0f, 0.0f, 0.0f);
Vec<float, 3> b(0.0f, 1.0f, 0.0f);

// Basic operations
Vec<float, 3> sum = a + b;              // (1, 1, 0)
float dot = a.dot(b);                   // 0.0
Vec<float, 3> cross = a.cross(b);       // (0, 0, 1)

// Advanced operations
Vec<float, 3> normalized = a.normalized();
float angle = a.angle(b);               // π/2 radians
Vec<float, 3> proj = a.project(b);

// Static factory methods
Vec<float, 3> zero = Vec<float, 3>::zero();
Vec<float, 3> unit_x = Vec<float, 3>::unit_x();

// Swizzling
Vec<float, 2> xy = a.xy();              // (1, 0)
Vec<float, 3> xyz = sum.xyz();          // (1, 1, 0)

// Interpolation
Vec<float, 3> mid = a.lerp(b, 0.5f);
Vec<float, 3> smooth = a.cubic_hermite(b, Vec<float,3>::zero(), Vec<float,3>::zero(), 0.5f);

// Clamping
Vec<float, 3> clamped = sum.clamped(-1.0f, 1.0f);
Vec<float, 3> saturated = sum.saturated();  // [0, 1]
```

### Matrix Operations

```cpp
#include <microla/microla.hpp>

using namespace microla;

// 3x3 rotation matrix
SquareMat<float, 3> R = SquareMat<float, 3>::rotation_z(1.57f);

// Matrix operations
SquareMat<float, 3> RT = R.transpose();
float det = R.determinant();
SquareMat<float, 3> inv = R.inverse();

// LU decomposition
auto [L, U, P] = R.lu();

// Embedded-friendly eigenvalues API (caller-owned buffer)
float eigenvalues[3] = {};
if (R.eigenvalues_qr(eigenvalues, 3)) {
  // eigenvalues now contains the QR result
}

// Transform vector
Vec<float, 3> v(1.0f, 0.0f, 0.0f);
Vec<float, 3> rotated = R * v;
```

### Quaternion Rotations

```cpp
#include <microla/quaternion.hpp>

using namespace microla;

// Create rotation quaternion
Vec<float, 3> axis(0.0f, 0.0f, 1.0f);
Quaternion<float> q(axis, 1.57f);       // 90° around Z

// Rotate vector
Vec<float, 3> point(1.0f, 0.0f, 0.0f);
Vec<float, 3> rotated = q.rotate(point); // (0, 1, 0)

// Quaternion interpolation
Quaternion<float> q1 = Quaternion<float>::identity();
Quaternion<float> q2(axis, 3.14f);
Quaternion<float> mid = q1.slerp(q2, 0.5f);

// Euler angle conversion
Vec<float, 3> euler = q.to_euler();     // (roll, pitch, yaw)
Quaternion<float> q3 = Quaternion<float>::from_euler(0.1f, 0.2f, 0.3f);
float roll = q.roll();
float pitch = q.pitch();
float yaw = q.yaw();
```

### Mathematical Utilities

```cpp
#include <microla/microla.hpp>

using namespace microla;

// Constants
float pi = constants::pi<float>;
float deg90 = deg_to_rad(90.0f);        // Convert to radians
float rad90 = rad_to_deg(1.57f);        // Convert to degrees

// Angle utilities
float wrapped = wrap_pi(3.5f);          // Wrap to [-π, π]
float wrapped2 = wrap_two_pi(3.5f);     // Wrap to [0, 2π]
float shortest = angle_distance(0.1f, 6.2f);  // Shortest angular distance

// Clamping
float val = clamp(1.5f, 0.0f, 1.0f);    // 1.0
float sat = saturate(1.5f);             // 1.0 (clamp to [0,1])

// Homogeneous coordinates
Vec<float, 3> v3(1.0f, 2.0f, 3.0f);
Vec<float, 4> v4 = v3.to_homogeneous();  // (1, 2, 3, 1)
Vec<float, 3> back = v4.from_homogeneous();  // Perspective division
```

### Compile-Time Rotations

```cpp
#include <microla/microla.hpp>

using namespace microla;

// C++20: precompute fixed-orientation matrices once and reuse them
static const auto sensor_to_body = SquareMat<float, 3>::rotation_z(deg_to_rad(90.0f));
Vec<float, 3> sensor(1.0f, 0.0f, 0.0f);
Vec<float, 3> body = sensor_to_body * sensor;

// C++26: only when the standard library supplies constexpr sin/cos
#if MICROLA_HAS_CONSTEXPR_CMATH
constexpr auto R = SquareMat<float, 3>::rotation_z(1.234f);  // Any angle!
#endif

// See docs/Cpp_Standard_Optimizations.md for details and workarounds
```

### Kalman Filtering

```cpp
#include <microla/kalman.hpp>
#include <microla/extended_kalman.hpp>

using namespace microla;

int main() {
    // Standard Kalman Filter - 1D position tracking
    KalmanFilter<float, 2, 1> kf;  // 2 states (pos, vel), 1 measurement

    // Configure state transition: x_k = F * x_{k-1}
    const float dt = 0.01f, sensor_reading = 1.0f;
    auto F = Mat<float, 2, 2>::identity();
    F(0, 1) = dt;  // Position += velocity * dt
    kf.set_state_transition(F);

    // Configure measurement matrix: z = H * x
    auto H = Mat<float, 1, 2>();
    H(0, 0) = 1.0f;  // Measure position only
    kf.set_measurement_matrix(H);

    // Configure noise covariances
    kf.set_process_noise(Mat<float, 2, 2>::identity() * 0.01f);
    auto R = Mat<float, 1, 1>();
    R(0, 0) = 1.0f;
    kf.set_measurement_noise(R);

    kf.predict();
    Vec<float, 1> measurement(sensor_reading);
    const bool accepted = kf.update(measurement);
    float estimated_position = kf.get_state(0);

    // Extended Kalman Filter - nonlinear systems with Jacobians
    // Define function pointers for state transition and measurement
    auto state_func = [](const Vec<float, 2>& x, float dt) -> Vec<float, 2> {
        return x;  // Replace with nonlinear f(x, dt)
    };
    auto meas_func = [](const Vec<float, 2>& x) -> Vec<float, 1> {
        return Vec<float, 1>(x[0]);  // Replace with nonlinear h(x)
    };
    auto state_jac = [](const Vec<float, 2>& x, float dt) -> Mat<float, 2, 2> {
        return Mat<float, 2, 2>::identity();  // Replace with df/dx
    };
    auto meas_jac = [](const Vec<float, 2>& x) -> Mat<float, 1, 2> {
        auto H = Mat<float, 1, 2>(); H(0,0) = 1.0f; return H;  // Replace with dh/dx
    };

    ExtendedKalmanFilter<float, 2, 1> ekf(
        state_func, meas_func, state_jac, meas_jac,
        Mat<float, 2, 2>::identity() * 0.01f,  // Q
        Mat<float, 1, 1>::identity() * 0.1f    // R
    );

    ekf.predict(dt);
    const bool ekf_accepted = ekf.update(measurement);
    return accepted && ekf_accepted && estimated_position > 0.0f ? 0 : 1;
}
```

### Safe Math (Safety-Critical Systems)

```cpp
#include <microla/safe_math.hpp>
#include <climits>
#include <cmath>

using namespace microla;

int main() {
    float result = safe::safe_divide(1.0f, 0.0f);         // Default fallback: 0
    float fallback = safe::safe_divide(1.0f, 0.0f, -1.0f);
    int sum = safe::saturating_add(INT_MAX, 100);
    int diff = safe::saturating_sub(INT_MIN, 100);
    int product = safe::saturating_mul(INT_MAX, 2);
    float angle = safe::safe_acos(1.5f);   // Clamps to 1 before taking acos
    float root = safe::safe_sqrt(-1.0f);   // Negative inputs return NaN
    return result == 0 && fallback == -1 && sum == INT_MAX && diff == INT_MIN &&
           product == INT_MAX && angle == 0 && std::isnan(root) ? 0 : 1;
}
```

### Fast Math (High-Performance Approximations)

```cpp
#include <microla/fast_math.hpp>

namespace fast = microla::fast;
const float angle = 0.5f, x = 0.75f;
// Bhaskara I approximation on [-pi, pi], absolute error below 0.002
float s = fast::sin(angle);
float c = fast::cos(angle);
float inv_len = fast::rsqrt(x * x + 1.0f);
float e = fast::exp(x);
float l = fast::ln(x);
float p = fast::pow(x, 2.0f);
float lerp_val = fast::lerp(1.0f, 2.0f, x);
float smooth_val = fast::smoothstep(0.0f, 1.0f, x);
```

### Numerical Stability

```cpp
#include <microla/numerical_stability.hpp>
#include <array>

using namespace microla;

int main() {
    std::array<float, 3> values{3.0f, 4.0f, 12.0f};
    float sum = numerical::kahan_sum<float>(values.begin(), values.end());
    float length = numerical::hypot(values[0], values[1]);
    float length3d = numerical::hypot3(values[0], values[1], values[2]);
    float cond = numerical::condition_number_2x2(2.0f, 0.0f, 0.0f, 1.0f);
    return sum == 19 && length == 5 && numerical::approx_equal(length3d, 13.0f)
           && numerical::approx_equal(cond, 2.0f) ? 0 : 1;
}
```

## Building and testing

With CMake 3.25+ and Ninja, use the same contributor commands as micrOSAL and
microHAL:

```bash
cmake --preset host-debug
cmake --build --preset host-debug --parallel 2
ctest --preset host-debug
```

Use `host-release` for an optimized build. These presets enable hosted tests
and examples in `build/<preset>` without benchmarks or target-specific flags.
Existing specialized presets and manual flows remain available. See
[CONTRIBUTING.md](CONTRIBUTING.md) for formatting, static analysis, and the
[documentation index](docs/README.md) for all guides.

## Examples

The `examples/` directory contains practical demonstrations:

### Basic Usage (`basic_usage.cpp`)

Fundamental operations: vectors, matrices, quaternions, transformations.

### Sensor Fusion (`sensor_fusion.cpp`)

This fragment uses the configuration types from [sensor_fusion.cpp](examples/sensor_fusion.cpp) and assumes an IMU9 anchor sample and an IMU6 follower sample.

```cpp
using JointEstimator = microla::fusion::RelativeAngleEstimator<
  float,
  AnchorImu9Config,
  FollowerImu6Config,
  JointAngleConfig>;

JointEstimator estimator;
estimator.update_left(anchor_sample);
estimator.update_right(follower_sample);
auto hinge = estimator.compute();
auto tilt = estimator.compute_scalar(microla::fusion::PrimaryScalarOutput::tilt_angle);
```

The maintained example shows compile-time policy selection, neutral-pose capture, drift-aware heading output, and runtime scalar-output override. See [docs/SENSOR_FUSION.md](docs/SENSOR_FUSION.md) for the full configuration model.

### Kalman Filtering (`kalman_demo.cpp`)

State estimation with Standard and Extended Kalman Filters:
- 1D position/velocity tracking
- 2D range/bearing measurements
- Sensor fusion with multiple measurement sources

### Robotics Kinematics (`robotics_kinematics.cpp`)

2-link planar robot arm with forward/inverse kinematics, Jacobian, and trajectory planning.

### Graphics Pipeline (`graphics_pipeline.cpp`)

3D graphics transformations: model-view-projection matrices, viewport transforms, frustum culling.

### Compile-Time Rotations (`constexpr_rotations.cpp`)

Demonstrates constexpr factory methods and compile-time matrix operations.

### Advanced Features (`advanced_features_demo.cpp`)

SIMD optimizations, compile-time checks, and performance patterns.

**Build examples:**

```bash
cmake --preset debug
cmake --build --preset debug
./build/debug/examples/sensor_fusion
./build/debug/examples/kalman_demo
```

## Performance Benchmarks

The `benchmarks/` directory provides Google Benchmark-based performance tests:

- **Matrix Operations**: Multiplication, transpose, determinant, inverse
- **SIMD Comparisons**: Vec3/Vec4/Quaternion operations with/without SIMD
- **Constexpr vs Runtime**: Compile-time initialization performance
- **Vector Operations**: Dot, cross, normalize, interpolation, batch processing
- **Sensor Fusion**: Mahony, MEKF, calibration, and relative-angle pipeline costs

**Run benchmarks:**

```bash
cmake --preset benchmark
cmake --build --preset benchmark
./build/benchmark-native/benchmarks/bench_matrix_multiply
./build/benchmark-native/benchmarks/bench_simd --benchmark_filter='bm_vec3_.*'
./build/benchmark-native/benchmarks/bench_sensor_fusion --benchmark_filter='bm_sensor_fusion_.*'
```

See [benchmarks/README.md](benchmarks/README.md) for detailed results and optimization tips.

For detailed performance comparisons with other libraries, see [PERFORMANCE.md](PERFORMANCE.md).

## Documentation

- **[Reconstruction Design](docs/Design.md)** - Implementation-ready specification for recreating the library
- **[Quick Reference](QUICK_REFERENCE.md)** - Compact API cheat sheet
- **[API Documentation](docs/API_Documentation.md)** - Complete API reference
- **[Performance Comparison](PERFORMANCE.md)** - Benchmarks vs. alternatives
- **[C++ Optimizations](docs/Cpp_Standard_Optimizations.md)** - C++20-26 feature usage
- **[Doxygen](docs/doxygen/html/index.html)** - Generated API docs (run `bash scripts/generate_docs.sh`)
- **[Cookbook](docs/COOKBOOK.md)** - Practical recipes and extended Kalman filter examples
- **[Sensor Fusion Guide](docs/SENSOR_FUSION.md)** - IMU orientation estimation
- **[Troubleshooting](docs/TROUBLESHOOTING.md)** - Common issues and solutions

## SIMD Optimizations

### ARM NEON (Cortex-A, ARM64, Apple Silicon)

Enable NEON optimizations for high-performance ARM processors:

```cmake
# From the repository root with a NEON-capable toolchain
cmake -S . -B build/arm-neon -DMICROLA_ENABLE_NEON=ON
```

Optimized operations for `Vec<float, 2/3/4>` and `Quaternion<float>`:
- Addition/subtraction: `vaddq_f32`, `vsubq_f32`
- Scalar multiplication: `vmulq_f32`
- Dot product: `vmulq_f32` + horizontal reduction
- Negation: `vnegq_f32`

### CMSIS-DSP (Cortex-M)

Enable hardware acceleration on ARM Cortex-M4F/M7/M33/M85 processors:

```cmake
# In CMakeLists.txt
target_compile_definitions(your_target PRIVATE CONFIG_MICROLA_CMSIS)
target_link_libraries(your_target PRIVATE CMSIS::DSP)

# Or manually
target_link_libraries(your_target PRIVATE arm_cortexM_math)
```

Comprehensive CMSIS-DSP optimizations for `float` types:

**Vector operations:**
- Addition/subtraction: `arm_add_f32`, `arm_sub_f32`
- Scalar operations: `arm_scale_f32`, `arm_negate_f32`
- Dot product: `arm_dot_prod_f32`
- Normalization scales by the largest component before computing the norm.

**Matrix operations:**
- Matrix arithmetic: `arm_mat_add_f32`, `arm_mat_sub_f32`, `arm_mat_scale_f32`
- Matrix multiplication: `arm_mat_mult_f32`
- Transpose: `arm_mat_trans_f32`
- Matrix-vector: Uses `arm_mat_mult_f32` with column vector

**Quaternion operations:**
- Normalization scales by the largest component before computing the norm.
- Conjugate: `arm_negate_f32` (imaginary parts)
- Norm calculation: `arm_dot_prod_f32`

Benchmark on the target before selecting a backend. For kernel coverage and
configuration see the [SIMD guide](docs/SIMD_Optimizations.md).

## Additional Documentation

- [API Documentation](docs/API_Documentation.md) - Complete API reference with examples
- [C++ Standard Optimizations](docs/Cpp_Standard_Optimizations.md) - C++20/23/26 feature usage and performance
- [Troubleshooting](docs/TROUBLESHOOTING.md) - build issues, sanitizer setup, and integration notes
- [Examples](examples/) - Code examples and usage patterns

## Library Components

All classes are in the `microla` namespace:

### Header Organization

The library uses a modular header structure for flexibility:

- **microla.hpp** - Main convenience header that includes all components
- **compiler_features.hpp** - C++ standard feature detection (C++20-C++26 feature macros)
- **constants.hpp** - Mathematical constants (pi, e, sqrt2, etc.) - independent, can be used standalone
- **vector.hpp** - Generic `Vec<T,N>` template with all vector operations
- **matrix.hpp** - Generic `Mat<T,R,C>` and `SquareMat<T,N>` templates
- **quaternion.hpp** - Quaternion rotations with [x,y,z,w] memory layout
- **geometry.hpp** - Geometric primitives (Ray, Plane, AABB, Sphere, Triangle, Frustum)
- **kalman.hpp** - Standard Kalman filter
- **extended_kalman.hpp** - Extended Kalman filter with Jacobian linearization
- **safe_math.hpp** - Safety-critical operations (safe_divide, safe_sqrt, saturating arithmetic)
- **fast_math.hpp** - Fast approximations (sin, cos, rsqrt, exp, ln)
- **numerical_stability.hpp** - Kahan summation, stable hypot, condition numbers
- **resource_checks.hpp** - Compile-time size/layout verification
- **matrix_view.hpp** - Non-owning matrix slices
- **vector_view.hpp** - Non-owning vector slices with stride support
- **simd_helpers.hpp** - Platform-agnostic SIMD helper utilities
- **high_precision.hpp** - High-precision arithmetic (compensated sum, error-free transforms)
- **version.hpp** - Runtime version API

### Vec<T, N>

- N-dimensional vectors with type T
- Common indices: `X=0, Y=1, Z=2, W=3`
- Optimized for 2D, 3D, and 4D operations
- NEON-accelerated for `Vec<float, 2/3/4>`

### Mat<T, R, C>

- R×C matrices with row-major storage
- Generic matrix operations
- CMSIS-DSP optimized for `float` types

### SquareMat<T, N>

- Square matrices with additional operations
- Rotation, operator* for scale, translation matrices
- Determinant, inverse, eigenvalues

### Quaternion<T>

- Efficient 3D rotation representation
- Memory layout optimized for Vec<T,3> operations
- SLERP interpolation for smooth animations
- NEON-accelerated for `Quaternion<float>`

### Version API

- Runtime version checking: `get_version_string()`, `get_version_number()`
- Compatibility checking: `version_at_least(major, minor, patch)`

## Solving linear systems

For a square floating-point matrix, use `a.solve(b, x)` to solve A x = b.
For repeated solves with the same coefficients, factor once and reuse the solver.

```cpp
#include <microla/microla.hpp>

bool solve_pair(microla::Vec<double, 2>& x, microla::Vec<double, 2>& y)
{
    const microla::Mat<double, 2, 2> a({{4.0, 2.0}, {2.0, 5.0}});
    microla::LUSolver<double, 2> solver;
    return solver.factor(a) && solver.solve({8.0, 12.0}, x) && solver.solve({4.0, 2.0}, y);
}
```

Each solve accepts a vector or a matrix with one right-hand side per column.
The output can alias the input and remains unchanged on failure. A failed
factorization invalidates the previous factors. LU requires
`N * N * sizeof(T) < 16384`. For symmetric positive-definite matrices,
both embedded and hosted builds provide `CholeskySolver<T, N>` with the same interface.

For full-column-rank least squares, use `QRSolver<T, Rows, Cols>`. For
symmetric indefinite systems, use `LDLTSolver<T, N>`. Both support reusable
factors and optional caller-supplied workspace in embedded and hosted builds.
Use `PivotedQRSolver` for column pivoting and numerical rank detection.
For square systems, `reciprocal_condition` and `solve_refined` reuse existing
factors. Measure solution quality with `backward_error`.
See the [solver examples and numerical contracts](docs/API_Documentation.md#least-squares-and-symmetric-systems)
and [checked integer operations](docs/API_Documentation.md#checked-integer-operations).

## Requirements

- **C++ Standard**: C++20 or later
- **Dependencies**: microUtil 1.x (version 1.0.0 or newer) (NEON/CMSIS-DSP optional for ARM targets)
- **Compiler Support**: GCC, Clang, MSVC, ARM Compiler 6, IAR Embedded Workbench for ARM
- **Tested Platforms**:
  - ARM Cortex-A (with NEON)
  - ARM64/AArch64 (with NEON)
  - Apple Silicon M1/M2/M3 (with NEON)
  - ARM Cortex-M0/M0+/M3/M4/M7/M33 (with CMSIS-DSP)
  - x86/x64 desktop platforms
  - Zephyr RTOS (root west manifest pins v4.5.1)

## Performance

Owning vectors, matrices and quaternions use fixed-size inline storage.
- Inline-friendly for compiler optimization
- Cache-friendly contiguous memory layout
- Configurable alignment: 16 bytes by default on hosts, 4 for scalar embedded floats
- No virtual functions or dynamic dispatch

## Building Examples and Tests

The checked-in presets require CMake 3.25 or newer.

```bash
cmake --preset debug
cmake --build --preset debug
ctest --preset debug
```

## Integration with Zephyr

MicroLA integrates seamlessly with Zephyr RTOS:

```conf
# prj.conf
CONFIG_MICROUTIL=y
CONFIG_MICROUTIL_ETL=n
CONFIG_MICROUTIL_MDSPAN=n
CONFIG_MICROLA=y
# CONFIG_MICROLA_NEON=y   # Optional: Enable NEON (Cortex-A/ARM64)
# CONFIG_MICROLA_CMSIS=y  # Optional: Enable CMSIS-DSP (Cortex-M)
# CONFIG_MICROLA_MVE=y    # Optional: Enable MVE/Helium (Cortex-M55/M85)

```

```cmake
target_link_libraries(app PUBLIC microla)
```

## Testing

### Unit Tests

MicroLA includes comprehensive test suites:

**Google Test Suite** (for desktop/CI):

```bash
cmake --preset host-tests
cmake --build --preset host-tests
ctest --preset host-tests
```

Tests include:
- Compile-time constexpr validation (C++20+)
- Vector/matrix/quaternion operations
- Edge cases and numerical stability
- Type conversions and utilities
- SIMD correctness

**Zephyr Test Suite** (for embedded targets):

```bash
west build -b nrf52840dk/nrf52840 tests/zephyr
west flash
```

### Sanitizers

MicroLA is exercised under host sanitizers in CI:

```bash
cmake --preset sanitizers-ci
cmake --build --preset sanitizers-ci
ctest --preset sanitizers-ci
```

The sanitizer workflow enables AddressSanitizer (ASan) and UndefinedBehaviorSanitizer (UBSan)

MemorySanitizer is not currently part of the checked-in CI workflow.

### Development Checks

The repository ships helper scripts for the local formatting and clang-tidy flows used in CI:

```bash
./scripts/format.sh --check
cmake --preset static-analysis -DMICROLA_BUILD_TESTS=ON -DMICROLA_USE_SYSTEM_GTEST=ON
BUILD_DIR=build/static-analysis \
TIDY_INCLUDE_REGEX='.*/examples/.*[.](cpp|c)$' \
./scripts/tidy.sh --config-file="$PWD/.clang-tidy" --header-filter='^$' --warnings-as-errors='*'
BUILD_DIR=build/static-analysis CLANG_TIDY=clang-tidy-18 TIDY_INCLUDE_REGEX='/tests/google/' bash scripts/tidy.sh --warnings-as-errors='*'
```

## Using with IAR Embedded Workbench

For IAR Embedded Workbench, verify C++20 library support on the selected target.

**Quick Setup:**
1. Add `microla/include` and `microUtil/include` to your project's include paths
2. Enable C++20: Project Options → C/C++ Compiler → Language → C++ → C++20
3. Select NEON only on an Arm target with Advanced SIMD support.
4. Define `CONFIG_MICROLA_NEON` only for that NEON build.

**Example:**

```cpp
#include <microla/microla.hpp>
#include <microla/quaternion.hpp>

using namespace microla;

void compute_rotation() {
    Vec<float, 3> axis(0, 0, 1);
    Quaternion<float> q(axis, 1.57f);
    Vec<float, 3> point(1, 0, 0);
    Vec<float, 3> result = q.rotate(point);
}
```

See [QUICKSTART.md](QUICKSTART.md) for detailed IAR integration instructions.

## License

First-party code is licensed exclusively under the [Apache License 2.0](LICENSE).
See [NOTICE](NOTICE) for attribution and [AI_DISCLOSURE.md](AI_DISCLOSURE.md)
for information about AI-assisted development.

## Contributing

Contributions are welcome! Please feel free to submit pull requests or open issues for bugs and feature requests.

## Authors

- Created for embedded systems and robotics applications
- Optimized for ARM Cortex-M microcontrollers
- Designed with real-time constraints in mind

## Version

Current Version: 1.0.0

## microUtil dependency

microLA requires microUtil core 1.x. A parent project may provide
`micro::core` before adding microLA. For standalone presets, run these
commands from the microLA checkout with microUtil in a sibling directory.
Building microUtil from source requires CMake 3.20 or newer.

```bash
cmake -S ../microUtil -B build/microutil -DMICROUTIL_WITH_ETL=OFF \
  -DMICROUTIL_WITH_MDSPAN=OFF -DMICROUTIL_BUILD_TESTS=OFF \
  -DCMAKE_INSTALL_PREFIX="$PWD/build/microutil-install"
cmake --install build/microutil
export CMAKE_PREFIX_PATH="$PWD/build/microutil-install${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export CPLUS_INCLUDE_PATH="$PWD/build/microutil-install/include${CPLUS_INCLUDE_PATH:+:$CPLUS_INCLUDE_PATH}"
```

The second environment variable lets GCC and Clang find microUtil when
checking documentation examples outside CMake.

Installed microLA CMake consumers also need the microUtil package. For Zephyr,
include and enable the microUtil module (`CONFIG_MICROUTIL=y`); its optional
ETL and mdspan integrations are not needed by microLA.

## Optional fixed-point adapter

Include `<microla/fixed_point.hpp>` and link both `microfplib::microfplib` and
`microla::microla`. Linking microLA alone requires only its usual microUtil core dependency.

```cpp
#include <microla/fixed_point.hpp>

using Sample = microfplib::fixed<std::int16_t, 3>;

bool calibrate(microla::Vec<std::int16_t, 2>& output)
{
    const microla::Mat<std::int16_t, 2, 2> calibration{1000, 0, 0, 1000};
    const microla::Vec<std::int16_t, 2> input{125, -250};
    return microla::fixed_point::try_multiply_raw<Sample>(calibration, input, output);
}
```

The matrix, input, and output contain raw values at the same decimal scale.
The adapter supports signed 8-, 16-, and 32-bit storage. It accumulates each
row in a checked 64-bit integer, truncates toward zero once, and saturates
the output to the storage range. On accumulator overflow it returns false
and preserves the whole output vector. This adapter uses microLA's integer
containers. Floating-point estimators do not accept this scalar type.

The same function accepts signed binary formats up to 32 bits, including
`microfplib::q16_16` with raw `std::int32_t` elements, plus `microfplib::q7`, `microfplib::q15`, and
`microfplib::q31` as template arguments. Use raw `std::int8_t`, `std::int16_t`,
and `std::int32_t` matrix and vector elements, respectively. For example, a Q15 coefficient of 0.5 is stored as 16384.
Each row uses microFPlib's checked accumulator. The optional fourth argument
selects rounding, which defaults to truncation toward zero. The result
saturates to the Q format. On accumulator overflow the entire output stays
unchanged. For Q31, every partial sum in each row must fit in a signed
64-bit integer. Two products of −1 times −1 in a row overflow that accumulator.

The adapter also provides these operations in `microla::fixed_point`.
Each takes raw integer containers. Checked operations preserve their
destination on failure and support exact input/output aliasing.

| Function | Operation |
|---|---|
| `try_multiply_as<A,B,D>` | Matrix A times vector B with output format D |
| `try_multiply_raw<A,B,D>` | Matrix product, with B and D defaulting to A |
| `try_magnitude_raw<F>` | Euclidean length, saturated to a raw scalar |
| `try_normalize_raw<F>` | Unit vector, with zero length rejected |
| `try_cross_raw<F>` | Right-handed three-dimensional cross product |
| `try_transform_raw<F>` | Affine transform with translation in the last column |
| `try_quaternion_multiply_raw<F>` | Hamilton product of two (w,x,y,z) vectors |

Mixed-format and matrix products use a checked 128-bit accumulator and
round once per output. The vector geometry functions accept signed
storage through 32 bits. Magnitude and normalization reject overflow
of the unsigned 64-bit sum of squares. Normalization uses the full sum
even when the magnitude would saturate. Quaternion multiplication
does not automatically normalize the result.

To test this adapter, configure with `-DMICROLA_BUILD_FIXED_POINT_TESTS=ON` and
provide microFPlib 1.0.0 or a compatible 1.x release in `CMAKE_PREFIX_PATH`.
A parent project can also provide the microFPlib target.
