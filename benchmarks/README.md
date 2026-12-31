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
./build/benchmark-native/benchmarks/bench_structured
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

Constant-input cases measure the cost of materializing a value the compiler
can precompute. The runtime identity and zero cases use opaque scalar inputs.
The rotation benchmarks distinguish a constant angle, a runtime angle and a
lookup. Sub-nanosecond results reflect loop throughput and compiler barriers.
They do not measure single-operation latency.

- Constant materialization versus runtime initialization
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

Linux CI builds the current benchmark sources twice on one runner with the
same compiler, flags and dependencies. Pull requests use the base commit's
headers. Branch builds use `origin/main`, pushes to main use its previous tip,
and manual runs on main use the first parent. The two LU benchmarks run only
on the candidate when the reference lacks `LUSolver`.

To reproduce a branch comparison on Linux, start at the repository root
with microUtil installed. Use a fresh output directory for each run.

```bash
work=$(mktemp -d)
git archive origin/main include | tar -x -C "$work"
cmake --preset benchmark-ci -B "$work/build" -DMICROLA_BASELINE_INCLUDE="$work/include"
cmake --build "$work/build" --parallel 2
python3 scripts/run_paired_benchmarks.py "$work/build/benchmarks" "$work/results"
python3 scripts/compare_benchmarks.py --paired --baseline "$work/results/baseline" --current "$work/results/current" --threshold 1.05
```

Five rounds alternate which revision runs first. Each suite runs on one
logical CPU except the memory and threading suite. The minimum time is
0.1 seconds per case unless the benchmark specifies an iteration count.
The comparator groups samples by suite filename, benchmark name and metric.
It compares CPU time in nanoseconds and uses elapsed time for the manually
threaded matrix benchmark.

The report uses the median of the five candidate/reference ratios. CI exits
with code 2 when a case exceeds the 5% slowdown threshold in **all five**
rounds. A median above the threshold with fewer than five exceedances is
reported as variable for investigation. This rule can miss intermittent
slowdowns. New cases are listed separately. Missing reference measurements
in the candidate, inconsistent rounds and invalid samples cause exit 1.
Raw data and the comparison are in the `benchmark-results` artifact.

For a single comparison, omit `--paired` and pass two directories with
matching suite filenames. This compares medians directly. Only this mode
supports `--bootstrap` to validate candidate data without a baseline.

Measure SIMD gains on the target. Use the `bm_solve_3x3` filter on `bench_algorithms` to compare fresh and reused LU factorizations.

In `bench_structured`, filter on `bm_least_squares_4x3` to compare QR
refactorization (false) with repeated solves (true). The
`bm_weighted_gram_6x3` pair compares the dense diagonal product (false)
with direct triangular accumulation (true). Both pairs require a revision
with the reusable QR and structured product APIs.
