# MicroLA Performance Benchmarks

This directory contains performance benchmarks for MicroLA using [Google Benchmark](https://github.com/google/benchmark).

## Building Benchmarks

### Prerequisites

Use CMake 3.25+, Ninja, Git, a C++20 compiler and [microUtil core](../README.md#microutil-dependency).
CMake fetches pinned Google Benchmark 1.8.3 sources during configuration.

### Build Commands

```bash
cd microla
cmake --preset benchmark
cmake --build --preset benchmark
```

## Running Benchmarks

```bash
# Run all benchmarks
./build/benchmark-native/benchmarks/bench_matrix_multiply
./build/benchmark-native/benchmarks/bench_simd
./build/benchmark-native/benchmarks/bench_constexpr
./build/benchmark-native/benchmarks/bench_vector_ops
./build/benchmark-native/benchmarks/bench_quaternion
./build/benchmark-native/benchmarks/bench_algorithms
./build/benchmark-native/benchmarks/bench_geometry
./build/benchmark-native/benchmarks/bench_large_matrices
./build/benchmark-native/benchmarks/bench_safe_math
./build/benchmark-native/benchmarks/bench_matrix_param
./build/benchmark-native/benchmarks/bench_kalman
./build/benchmark-native/benchmarks/bench_sensor_fusion
./build/benchmark-native/benchmarks/bench_memory_threaded

# Run with specific filters
./build/benchmark-native/benchmarks/bench_matrix_multiply --benchmark_filter='bm_matrix4x4_.*'

# Run with custom time unit
./build/benchmark-native/benchmarks/bench_vector_ops --benchmark_time_unit=us

# Run with JSON output
./build/benchmark-native/benchmarks/bench_simd --benchmark_format=json --benchmark_out=results.json
```

## Benchmark Categories

### 1. Matrix Multiplication (`bench_matrix_multiply.cpp`)

- 3x3 and 4x4 matrix multiplication
- Chain multiplications
- Matrix-vector products
- Transpose operations
- Determinant and inverse calculations

### 2. SIMD Operations (`bench_simd.cpp`)

- Vec3 operations (dot, cross, normalize)
- Vec4 operations (SIMD-optimized)
- Quaternion operations
- Array operations (memory bandwidth)

### 3. Constexpr vs Runtime (`bench_constexpr.cpp`)

- Compile-time vs runtime initialization
- Identity matrix creation
- Zero vector creation
- Special angle rotations
- Lookup table performance

### 4. Vector Operations (`bench_vector_ops.cpp`)

- Length calculations
- Distance computations
- Interpolation (lerp)
- Reflection and projection
- Swizzle operations
- Batch normalization

### 5. Sensor Fusion (`bench_sensor_fusion.cpp`)

- IMU9 Mahony update cost with default runtime calibration
- IMU9 Mahony update cost with non-trivial runtime calibration
- IMU9 MEKF update cost
- Relative pose update and scalar extraction cost

## Interpreting Results

Benchmark output shows:
- **Time**: Average time per operation (ns, μs, ms)
- **CPU**: CPU time (may differ from wall time)
- **Iterations**: Number of times the benchmark ran

Lower times are better. Compare SIMD vs non-SIMD builds to see optimization benefits.

## Optimization Tips

1. **Enable compiler optimizations:**
   ```bash
   cmake --preset benchmark
   cmake --build --preset benchmark
   ```

2. **Enable SIMD:**
   ```bash
   cmake --preset neon   # For ARM NEON builds
   cmake --build build/neon

   cmake --preset cmsis  # For Cortex-M CMSIS-DSP builds
   cmake --build build/cmsis
   ```

3. **Reproduce the CI benchmark lane:**
   ```bash
   cmake --preset benchmark-ci
   cmake --build --preset benchmark-ci
   ```

4. **Profile with perf (Linux):**
   ```bash
   perf record --call-graph dwarf ./build/benchmark-native/benchmarks/bench_matrix_multiply
   perf report
   ```

## Checking for regressions

Compare Google Benchmark JSON from matching hardware and compiler settings.
The validator searches both directories recursively, converts timing units to
nanoseconds and uses the median for repeated measurements.

```bash
python3 scripts/compare_benchmarks.py --baseline baseline --current results --threshold 1.05
```

Exit 1 means invalid or missing measurements. Exit 2 means at least one
measurement exceeded the threshold. With `--bootstrap` and no baseline
directory, only the current results are validated.

Measure SIMD gains on the target. Use the `bm_solve_3x3` filter on `bench_algorithms` to compare fresh and reused LU factorizations.
