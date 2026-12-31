# MicroLA Documentation

Comprehensive documentation for MicroLA - a header-only C++20 linear algebra library.

## Overview

- [Main README](../README.md) - Overview and quick start
- [Quick Reference](../QUICK_REFERENCE.md) - API reference card
- [Quickstart Guide](../QUICKSTART.md) - Getting started tutorial

## Development

- [Contributing](../CONTRIBUTING.md): shared hosted presets, formatting,
  static analysis, documentation, and pull-request checks.
- [Release contract](RELEASE_CONTRACT.md): versioning, packaging, and compatibility.
- [Compliance](../COMPLIANCE.md): analysis policy and deviations.

## API documentation

Generate the API reference with Doxygen and Graphviz:

```bash
bash scripts/generate_docs.sh
```

Open `docs/doxygen/html/index.html`. Warnings are retained in
`docs/doxygen/doxygen-warnings.log`; generated output is not committed.

## Detailed Documentation

### Core Documentation

- **[Design.md](Design.md)** - Source-grounded reconstruction specification, algorithms, contracts, and acceptance criteria
- **[API_Documentation.md](API_Documentation.md)** - Complete API reference
- **[COOKBOOK.md](COOKBOOK.md)** - Common use cases and examples
- **[TROUBLESHOOTING.md](TROUBLESHOOTING.md)** - Common issues and solutions

### Advanced Topics

- **[SIMD_Optimizations.md](SIMD_Optimizations.md)** - NEON and CMSIS-DSP optimization details
- **[Cpp_Standard_Optimizations.md](Cpp_Standard_Optimizations.md)** - C++20-C++26 feature usage

### Integration Guides

- **[Performance](../PERFORMANCE.md)** - Benchmarks and optimization tips
- **[Contributing](../CONTRIBUTING.md)** - Development guidelines
- **[Architecture](../ARCHITECTURE.md)** - Design decisions and rationale

## Examples

See the [examples/](../examples/) directory for:
- `basic_usage.cpp` - Comprehensive API demonstrations
- `constexpr_rotations.cpp` - Compile-time rotation matrices
- `sensor_fusion.cpp` - Relative sensor-fusion example using `sensor_fusion.hpp`
- `robotics_kinematics.cpp` - Robot arm kinematics
- `graphics_pipeline.cpp` - 3D graphics transformations
- `advanced_features_demo.cpp` - Block operations and decompositions

## Design Diagrams

PlantUML diagrams in [design/](../design/) directory visualize:
- Class hierarchy and relationships
- SIMD optimization strategy
- C++ standard feature progression
- Memory layout and alignment
- Module structure and dependencies
