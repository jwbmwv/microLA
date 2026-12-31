# MicroLA Quick Reference

Requires C++20 and [microUtil core](README.md#microutil-dependency). A compact reference for common operations. See [API_Documentation.md](docs/API_Documentation.md) for complete details.

## Quick Links

- [Vectors](#vectors) | [Matrices](#matrices) | [Quaternions](#quaternions) | [Constants](#constants) | [Utilities](#utilities)
- [Examples](examples/) | [Benchmarks](benchmarks/) | [Tests](tests/)

---

## Vectors

```cpp
#include <microla/microla.hpp>
using namespace microla;

// Construction
Vec<float, 3> v1(1.0f, 2.0f, 3.0f);
Vec3f v2{1.0f, 2.0f, 3.0f};          // Type alias
auto v3 = Vec3f::zero();              // Factory (constexpr)
auto v4 = Vec3f::one();

// Access
float x = v1[0];                      // Operator[]
float y = v1.x();                     // Named accessor for any positive dimension

// Arithmetic
Vec3f sum = v1 + v2;
Vec3f diff = v1 - v2;
Vec3f scaled = v1 * 2.0f;
Vec3f neg = -v1;

// Vector Operations
float dot = v1.dot(v2);
Vec3f cross = v1.cross(v2);           // 3D only
float len = v1.length();
float len2 = v1.length_squared();     // Faster (no sqrt)
Vec3f unit = v1.normalized();

// Interpolation
Vec3f lerp = v1.lerp(v2, 0.5f);      // Linear

// Utilities
float dist = v1.distance(v2);
Vec3f normal = Vec3f::unit_y();
Vec3f reflected = v1 - normal * (2.0f * v1.dot(normal));
Vec3f projected = v1.project(normal);
Vec3f clamped = v1.clamp(0.0f, 1.0f);
bool at_origin = v3.is_zero();
bool unit_scale = v4.is_one();

Vec3f swz = v1.zyx();                // z, y, x

int main() {
    return at_origin && unit_scale && swz[0] == 3.0f ? 0 : 1;
}
```

---

## Matrices

```cpp
#include <microla/microla.hpp>
using namespace microla;

// Construction
Mat<float, 3, 3> m1;                  // Zero-initialized
SquareMat<float, 3> m2 = SquareMat<float, 3>::identity();  // constexpr
auto m3 = Mat3f::zero();
Mat4f m4{1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1};

// Access
float val = m1(1, 2);                 // Operator()

// Arithmetic
Mat3f sum = m1 + m2;
Mat3f product = m1 * m2;              // Matrix multiply
Vec3f transformed = m1 * Vec3f{1, 2, 3};
Mat3f scaled = m1 * 2.0f;

// Matrix Operations
Mat3f transposed = m1.transpose();
float det = m2.determinant();         // Square matrices
Mat3f inv = m2.inverse();             // Square matrices
float trace = m2.trace();             // Square matrices
#ifndef MICROLA_EMBEDDED
std::size_t rank = m2.rank();         // Hosted only
#endif
bool is_id = m2.is_identity();

// 2D Transformations
float angle = deg_to_rad(90.0f);
Mat2f rot = Mat2f::rotation(angle);
constexpr Mat2f rot90{0, -1, 1, 0};
Mat2f scale = Mat2f::diagonal(Vec2f{2.0f, 3.0f});

// 3D Transformations
Mat3f rotX = SquareMat<float,3>::rotation_x(angle);
Mat3f rotY = SquareMat<float,3>::rotation_y(angle);
Mat3f rotZ = SquareMat<float,3>::rotation_z(angle);
Mat3f rot_axis = Mat3f::rotation_axis_angle(Vec3f::unit_z(), angle);

// 3D Scaling
Mat3f scale3 = Mat3f::diagonal(Vec3f{2,2,2});

int main() {
    m1(1, 2) = 5.0f;
    // look_at takes a direction and up vector; +Z is forward.
    const Vec3f eye{0, 0, 2}, target{0, 0, 3};
    const Mat3f view = Mat3f::look_at(target - eye, Vec3f::unit_y());
    const Vec3f camera_point = view * (target - eye);

    // Homogeneous translation uses the last column.
    Mat4f translation = Mat4f::identity();
    translation(0, 3) = 5.0f;
    const Vec4f point = translation * camera_point.to_homogeneous();
    return point[0] == 5.0f && point[2] == 1.0f ? 0 : 1;
}
```

Supply your own 4x4 projection matrix for the graphics API's clip-space convention.

---

## Quaternions

```cpp
#include <microla/quaternion.hpp>
using namespace microla;

// Construction
Quaternion<float> q1 = Quaternion<float>::identity();  // constexpr
const Vec3f axis = Vec3f::unit_z(), point = Vec3f::unit_x();
const float angle_rad = 0.5f, t = 0.25f;
Quaternion<float> q2(axis, angle_rad);  // Axis-angle
Quaternion<float> q3 = Quaternion<float>::from_euler(0.1f, 0.2f, 0.3f);

// Access
float w = q1.w();                     // Accessor methods: w(), x(), y(), z()
Vec3f vec = q1.vec();                 // Returns Vec3(x, y, z)
auto edited = q1;
edited.set_vec(Vec3f{1, 0, 0});  // Normalize before use as a rotation

// Arithmetic
Quaternion<float> prod = q1 * q2;     // Composition
Quaternion<float> conj = q1.conjugate();
Quaternion<float> inv = q1.inverse();
Quaternion<float> unit = q1.normalized();
Quaternion<float> inv_unit = unit.inverse_unit();

// Rotation
Vec3f rotated = q1.rotate(point);
Vec3f restored = unit.rotate_inverse(rotated);

// Interpolation
Quaternion<float> lerp = q1.lerp(q2, t);
Quaternion<float> slerp = q1.slerp(q2, t);  // Spherical (better)

// Conversion
Vec3f euler = q1.to_euler();          // (roll, pitch, yaw)
Mat3f mat = q1.to_matrix();
float roll = q1.roll();
float pitch = q1.pitch();
float yaw = q1.yaw();

// Utilities
float dot = q1.dot(q2);
bool is_identity = q1.is_identity();
```

---

## Constants

```cpp
#include <microla/constants.hpp>
using namespace microla;

// Mathematical constants (template variables)
float pi = constants::pi<float>;
double pi_d = constants::pi<double>;

// Available constants:
constants::pi<T>             // π (3.14159...)
constants::two_pi<T>         // 2π
constants::half_pi<T>        // π/2
constants::quarter_pi<T>     // π/4
1 / constants::pi<T>()       // 1/π
constants::e<T>              // e (2.71828...)
constants::sqrt2<T>          // √2
constants::sqrt3<T>          // √3
1 / constants::sqrt2<T>()    // 1/√2
1 / constants::sqrt3<T>()    // 1/√3
constants::golden_ratio<T>   // φ (1.61803...)
constants::deg_to_rad<T>     // π/180
constants::rad_to_deg<T>     // 180/π
```

---

## Utilities

```cpp
#include <microla/microla.hpp>
using namespace microla;

// Angle conversion
float rad = deg_to_rad(90.0f);        // Degrees → radians
float deg = rad_to_deg(1.57f);        // Radians → degrees

// Angle wrapping
const float angle = rad, a1 = 0.0f, a2 = rad;
float w1 = wrap_pi(angle);            // Wrap to [-π, π]
float w2 = wrap_two_pi(angle);        // Wrap to [0, 2π]
float dist = angle_distance(a1, a2);  // Shortest angular distance

// Clamping
const float value = 1.5f;
float c = clamp(value, 0.0f, 1.0f);
float s = saturate(value);            // Clamp to [0, 1]

// Homogeneous coordinates
const Vec3f v(1.0f, 0.0f, 0.0f);
Vec4f h = v.to_homogeneous();        // Append w=1
Vec3f back = h.from_homogeneous();    // Perspective divide

// Safe operations
bool is_norm = numerical::approx_equal(v.length(), 1.0f);
Vec3f safe_norm = v.safe_normalized();  // Zero vector if too small
```

---

## Compile-Time Operations

```cpp
#include <microla/microla.hpp>
using namespace microla;

// C++20+ constexpr factory methods
constexpr Vec3f zero = Vec3f::zero();
constexpr Mat4f identity = Mat4f::identity();
constexpr Quaternion<float> quat_id = Quaternion<float>::identity();

// Fixed coefficients work in C++20 without constexpr trigonometry.
constexpr Mat2f rot90{0, -1, 1, 0};
constexpr Mat3f rotX180{1, 0, 0, 0, -1, 0, 0, 0, -1};
static_assert(rot90(1, 0) == 1 && rotX180(2, 2) == -1);

int main() {
    return identity.is_identity() && quat_id.is_identity() && zero.is_zero() ? 0 : 1;
}
```

---

## Type Aliases

```cpp
// 2D Vectors
Vec<T, 2>, Vec2f, Vec2d, Vec2i, Vec2u

// 3D Vectors
Vec<T, 3>, Vec3f, Vec3d, Vec3i, Vec3u

// Matrices
SquareMat<T, 2>, Mat2f, Mat2d   // 2×2
SquareMat<T, 3>, Mat3f, Mat3d   // 3×3
SquareMat<T, 4>, Mat4f, Mat4d   // 4×4

// Quaternions
Quaternion<float>, Quaternion<double>
```

---

## Build Options

```bash
# Local development (examples + tests)
cmake --preset debug
cmake --build --preset debug

# Host test suite
cmake --preset host-tests
cmake --build --preset host-tests
ctest --preset host-tests

# Benchmarks
cmake --preset benchmark
cmake --build --preset benchmark

# Sanitizers
cmake --preset sanitizers-ci
cmake --build --preset sanitizers-ci
ctest --preset sanitizers-ci
```

### Enable SIMD (all platforms)
```cpp
#define MICROLA_AUTODETECT_SIMD  // Auto-detect platform
```

### Platform-specific SIMD

Choose only the applicable definitions before including headers. CMSIS-DSP needs external linkage and the RISC-V vector path is experimental.
```cpp
// ARM NEON (Cortex-A, ARM64)
#define CONFIG_MICROLA_NEON

// CMSIS-DSP (Cortex-M4F/M7)
#define CONFIG_MICROLA_CMSIS

// RISC-V V Extensions
#define CONFIG_MICROLA_RISCV
```

```bash
cmake --preset neon   # ARM NEON
cmake --preset cmsis  # ARM Cortex-M with CMSIS-DSP
```

C++20 is the baseline in all shipped presets.

---

## Performance Tips

1. **Use `length_squared()` instead of `length()` when possible** - Avoids expensive sqrt
2. **Prefer quaternions over Euler angles** - Faster, no gimbal lock
3. **Use constexpr for fixed transformations** - Zero runtime cost
4. **Benchmark SIMD on the target** - Results depend on the operation and toolchain
5. **Pass by const reference for large types** - Mat4f, SquareMat<T,4>
6. **Use `normalized()` judiciously** - Contains expensive sqrt + divisions

---

## Common Patterns

### Transform Point by Matrix

```cpp
Vec3f world_point = model_matrix * local_point;
```

### Transform Vector by Quaternion

```cpp
Vec3f rotated = orientation.rotate(vector);
```

### Build MVP Matrix (Graphics)

```cpp
Mat4f mvp = projection * view * model;
```

### Sensor Fusion (IMU)

```cpp
Quaternion<float> predicted = orientation * gyro_delta;
Quaternion<float> fused = predicted.slerp(accel_orientation, 0.02f);
```

### Forward Kinematics

```cpp
Mat3f shoulder = Mat3f::rotation_z(theta1);
Mat3f elbow = Mat3f::rotation_z(theta2);
Vec3f end_effector = shoulder * (link1 + elbow * link2);
```

---

## Quick Reference for SquareMat (hosted)

```cpp
#include <microla/microla.hpp>
using namespace microla;

int main() {
    auto matrix = SquareMat<float, 3>::identity();
    auto [L, U, P] = matrix.lu();
    auto result = matrix.eigenvalues_qr();
    if (!std::holds_alternative<std::vector<float>>(result)) {
        return 1;
    }
    const auto& values = std::get<std::vector<float>>(result);
    return values.size() == 3 && P * matrix == L * U &&
           matrix.inverse().is_identity() && matrix.trace() == 3.0f ? 0 : 1;
}
```

---

**See [docs/API_Documentation.md](docs/API_Documentation.md) for complete API reference.**
