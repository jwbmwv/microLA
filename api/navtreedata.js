/*
 @licstart  The following is the entire license notice for the JavaScript code in this file.

 The MIT License (MIT)

 Copyright (C) 1997-2020 by Dimitri van Heesch

 Permission is hereby granted, free of charge, to any person obtaining a copy of this software
 and associated documentation files (the "Software"), to deal in the Software without restriction,
 including without limitation the rights to use, copy, modify, merge, publish, distribute,
 sublicense, and/or sell copies of the Software, and to permit persons to whom the Software is
 furnished to do so, subject to the following conditions:

 The above copyright notice and this permission notice shall be included in all copies or
 substantial portions of the Software.

 THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR IMPLIED, INCLUDING
 BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY, FITNESS FOR A PARTICULAR PURPOSE AND
 NONINFRINGEMENT. IN NO EVENT SHALL THE AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM,
 DAMAGES OR OTHER LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE SOFTWARE.

 @licend  The above is the entire license notice for the JavaScript code in this file
*/
var NAVTREE =
[
  [ "MicroLA", "index.html", [
    [ "Features", "index.html#features", null ],
    [ "Quick Start", "index.html#quick-start", [
      [ "As a Git Submodule", "index.html#as-a-git-submodule", null ],
      [ "Installed CMake package", "index.html#installed-cmake-package", null ],
      [ "As a Zephyr Module", "index.html#as-a-zephyr-module", null ],
      [ "Direct Include", "index.html#direct-include", null ]
    ] ],
    [ "Usage Examples", "index.html#usage-examples", [
      [ "Vector Operations", "index.html#vector-operations", null ],
      [ "Matrix Operations", "index.html#matrix-operations", null ],
      [ "Quaternion Rotations", "index.html#quaternion-rotations", null ],
      [ "Mathematical Utilities", "index.html#mathematical-utilities", null ],
      [ "Compile-Time Rotations", "index.html#compile-time-rotations", null ],
      [ "Kalman Filtering", "index.html#kalman-filtering", null ],
      [ "Safe Math (Safety-Critical Systems)", "index.html#safe-math-safety-critical-systems", null ],
      [ "Fast Math (High-Performance Approximations)", "index.html#fast-math-high-performance-approximations", null ],
      [ "Numerical Stability", "index.html#numerical-stability", null ]
    ] ],
    [ "Building and testing", "index.html#building-and-testing", null ],
    [ "Examples", "index.html#examples", [
      [ "Basic Usage (<tt>basic_usage.cpp</tt>)", "index.html#basic-usage-basic_usagecpp", null ],
      [ "Sensor Fusion (<tt>sensor_fusion.cpp</tt>)", "index.html#sensor-fusion-sensor_fusioncpp", null ],
      [ "Kalman Filtering (<tt>kalman_demo.cpp</tt>)", "index.html#kalman-filtering-kalman_democpp", null ],
      [ "Robotics Kinematics (<tt>robotics_kinematics.cpp</tt>)", "index.html#robotics-kinematics-robotics_kinematicscpp", null ],
      [ "Graphics Pipeline (<tt>graphics_pipeline.cpp</tt>)", "index.html#graphics-pipeline-graphics_pipelinecpp", null ],
      [ "Compile-Time Rotations (<tt>constexpr_rotations.cpp</tt>)", "index.html#compile-time-rotations-constexpr_rotationscpp", null ],
      [ "Advanced Features (<tt>advanced_features_demo.cpp</tt>)", "index.html#advanced-features-advanced_features_democpp", null ]
    ] ],
    [ "Performance Benchmarks", "index.html#performance-benchmarks", null ],
    [ "Documentation", "index.html#documentation", null ],
    [ "SIMD Optimizations", "index.html#simd-optimizations", [
      [ "ARM NEON (Cortex-A, ARM64, Apple Silicon)", "index.html#arm-neon-cortex-a-arm64-apple-silicon", null ],
      [ "CMSIS-DSP (Cortex-M)", "index.html#cmsis-dsp-cortex-m", null ]
    ] ],
    [ "Additional Documentation", "index.html#additional-documentation", null ],
    [ "Library Components", "index.html#library-components", [
      [ "Header Organization", "index.html#header-organization", null ],
      [ "Vec<T, N>", "index.html#vect-n", null ],
      [ "Mat<T, R, C>", "index.html#matt-r-c", null ],
      [ "SquareMat<T, N>", "index.html#squarematt-n", null ],
      [ "Quaternion<T>", "index.html#quaterniont", null ],
      [ "Version API", "index.html#version-api", null ]
    ] ],
    [ "Solving linear systems", "index.html#solving-linear-systems", null ],
    [ "Requirements", "index.html#requirements", null ],
    [ "Building Examples and Tests", "index.html#building-examples-and-tests", null ],
    [ "Integration with Zephyr", "index.html#integration-with-zephyr", null ],
    [ "Testing", "index.html#testing", [
      [ "Unit Tests", "index.html#unit-tests", null ],
      [ "Sanitizers", "index.html#sanitizers", null ],
      [ "Development Checks", "index.html#development-checks", null ]
    ] ],
    [ "Using with IAR Embedded Workbench", "index.html#using-with-iar-embedded-workbench", null ],
    [ "License", "index.html#license", null ],
    [ "Contributing", "index.html#contributing", null ],
    [ "Authors", "index.html#authors", null ],
    [ "Version", "index.html#version", null ],
    [ "microUtil dependency", "index.html#microutil-dependency", null ],
    [ "Optional fixed-point adapter", "index.html#optional-fixed-point-adapter", null ],
    [ "Contributing to MicroLA", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html", [
      [ "Table of Contents", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#table-of-contents", null ],
      [ "Code of Conduct", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#code-of-conduct", null ],
      [ "Getting Started", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#getting-started", [
        [ "Prerequisites", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#prerequisites", null ],
        [ "Setting Up Development Environment", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#setting-up-development-environment", null ],
        [ "Using CMake Presets (Recommended)", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#using-cmake-presets-recommended", null ],
        [ "Shared contributor commands", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#shared-contributor-commands", null ]
      ] ],
      [ "Pull Request Process", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#pull-request-process", null ],
      [ "Development Workflow", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#development-workflow", [
        [ "Branch Naming Convention", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#branch-naming-convention", null ],
        [ "Creating a Feature Branch", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#creating-a-feature-branch", null ]
      ] ],
      [ "Code Style Guidelines", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#code-style-guidelines", [
        [ "General Principles", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#general-principles", null ],
        [ "Formatting Standards", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#formatting-standards", null ],
        [ "Language Feature Usage", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#language-feature-usage", null ],
        [ "Template Code Guidelines", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#template-code-guidelines", null ],
        [ "SIMD Code Guidelines", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#simd-code-guidelines", null ],
        [ "Debug Assertions", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#debug-assertions", null ]
      ] ],
      [ "Testing Requirements", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#testing-requirements", [
        [ "Test Coverage Requirements", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#test-coverage-requirements", null ],
        [ "Writing Tests", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#writing-tests", null ],
        [ "Test Organization", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#test-organization", null ],
        [ "SIMD Equivalence Testing", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#simd-equivalence-testing", null ],
        [ "Running Tests Locally", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#running-tests-locally", null ]
      ] ],
      [ "Documentation Standards", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#documentation-standards", [
        [ "Code Documentation (Doxygen)", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#code-documentation-doxygen", null ],
        [ "Documentation Files", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#documentation-files", null ],
        [ "Example Code", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#example-code", null ]
      ] ],
      [ "Pull Request Process", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#pull-request-process-1", [
        [ "Before Submitting", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#before-submitting", null ],
        [ "PR Template", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#pr-template", null ],
        [ "PR Title Format", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#pr-title-format", null ]
      ] ],
      [ "Commit Message Guidelines", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#commit-message-guidelines", [
        [ "Format", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#format", null ],
        [ "Types", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#types", null ],
        [ "Examples", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#examples-1", null ]
      ] ],
      [ "Review Process", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#review-process", [
        [ "For Contributors", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#for-contributors", null ],
        [ "What Reviewers Look For", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#what-reviewers-look-for", null ],
        [ "Review Response Times", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#review-response-times", null ]
      ] ],
      [ "Additional Resources", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#additional-resources", [
        [ "Documentation", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#documentation-1", null ],
        [ "Communication", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#communication", null ],
        [ "Build Configurations", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#build-configurations", null ]
      ] ],
      [ "Intellectual Property and Developer Certificate of Origin", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#intellectual-property-and-developer-certificate-of-origin", [
        [ "Project AI Generation Context", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#project-ai-generation-context", null ],
        [ "Developer Certificate of Origin (DCO)", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#developer-certificate-of-origin-dco", null ],
        [ "AI Contribution Policy", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#ai-contribution-policy", null ],
        [ "No Warranty from Maintainers", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#no-warranty-from-maintainers", null ]
      ] ],
      [ "Recognition", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#recognition", null ],
      [ "Contribution licensing", "md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#contribution-licensing", null ]
    ] ],
    [ "MicroLA Quick Reference", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html", [
      [ "Quick Links", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#quick-links", null ],
      [ "Vectors", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#vectors", null ],
      [ "Matrices", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#matrices", null ],
      [ "Quaternions", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#quaternions", null ],
      [ "Constants", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#constants", null ],
      [ "Utilities", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#utilities", null ],
      [ "Compile-Time Operations", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#compile-time-operations", null ],
      [ "Type Aliases", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#type-aliases", null ],
      [ "Build Options", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#build-options", [
        [ "Enable SIMD (all platforms)", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#enable-simd-all-platforms", null ],
        [ "Platform-specific SIMD", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#platform-specific-simd", null ]
      ] ],
      [ "Performance Tips", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#performance-tips", null ],
      [ "Common Patterns", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#common-patterns", [
        [ "Transform Point by Matrix", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#transform-point-by-matrix", null ],
        [ "Transform Vector by Quaternion", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#transform-vector-by-quaternion", null ],
        [ "Build MVP Matrix (Graphics)", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#build-mvp-matrix-graphics", null ],
        [ "Sensor Fusion (IMU)", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#sensor-fusion-imu", null ],
        [ "Forward Kinematics", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#forward-kinematics", null ]
      ] ],
      [ "Quick Reference for SquareMat (hosted)", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#quick-reference-for-squaremat-hosted", null ]
    ] ],
    [ "Quick Start Guide", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html", [
      [ "Repository Structure", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#repository-structure", null ],
      [ "Compile-Checked Smoke Test", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#compile-checked-smoke-test", null ],
      [ "Usage Methods", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#usage-methods", [
        [ "Method 1: Git Submodule (Generic Projects)", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#method-1-git-submodule-generic-projects", null ],
        [ "Method 2: Zephyr Module", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#method-2-zephyr-module", null ],
        [ "Method 3: CMake FetchContent", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#method-3-cmake-fetchcontent", null ],
        [ "Method 4: Direct Copy", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#method-4-direct-copy", null ],
        [ "Method 5: IAR Embedded Workbench for ARM", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#method-5-iar-embedded-workbench-for-arm", [
          [ "Option A: Add to IAR Project Directly", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#option-a-add-to-iar-project-directly", null ],
          [ "Option B: Use CMake with IAR", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#option-b-use-cmake-with-iar", null ],
          [ "IAR-Specific Configuration", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#iar-specific-configuration", null ]
        ] ]
      ] ],
      [ "Building Examples", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#building-examples", null ],
      [ "Enabling SIMD Optimizations", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#enabling-simd-optimizations", [
        [ "ARM NEON (Cortex-A, ARM64)", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#arm-neon-cortex-a-arm64", null ],
        [ "CMSIS-DSP (Cortex-M)", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#cmsis-dsp-cortex-m-1", null ],
        [ "RISC-V V Extensions", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#risc-v-v-extensions", null ],
        [ "Auto-detect (All Platforms)", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#auto-detect-all-platforms", null ],
        [ "ARM NEON (Cortex-A, ARM64, Apple Silicon)", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#arm-neon-cortex-a-arm64-apple-silicon-1", null ],
        [ "CMSIS-DSP (Cortex-M, CMake Options)", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#cmsis-dsp-cortex-m-cmake-options", null ],
        [ "Zephyr Configuration", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#zephyr-configuration", null ]
      ] ],
      [ "Testing", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#testing-1", [
        [ "Embedded-style build (no exceptions, no dynamic allocation)", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#embedded-style-build-no-exceptions-no-dynamic-allocation", null ]
      ] ],
      [ "First Program", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#first-program", null ],
      [ "Documentation", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#documentation-2", null ],
      [ "Requirements", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#requirements-1", null ],
      [ "Version", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#version-1", null ],
      [ "License", "md__2home_2runner_2work_2microLA_2microLA_2QUICKSTART.html#license-1", null ]
    ] ],
    [ "MicroLA Architecture", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html", [
      [ "Table of Contents", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#table-of-contents-1", null ],
      [ "Design Philosophy", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#design-philosophy", [
        [ "1. <strong>Zero-Overhead Abstractions</strong>", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#autotoc_md1-zero-overhead-abstractions", null ],
        [ "2. <strong>Embedded-First</strong>", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#autotoc_md2-embedded-first", null ],
        [ "3. <strong>Type Safety Without Runtime Cost</strong>", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#autotoc_md3-type-safety-without-runtime-cost", null ],
        [ "4. <strong>Units and Dependency Discipline</strong>", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#autotoc_md4-units-and-dependency-discipline", null ],
        [ "5. <strong>Explicit Over Implicit</strong>", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#autotoc_md5-explicit-over-implicit", null ]
      ] ],
      [ "Architecture Overview", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#architecture-overview", [
        [ "Component Hierarchy", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#component-hierarchy", null ],
        [ "Dependency Graph", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#dependency-graph", null ]
      ] ],
      [ "Zero-Overhead Abstraction Strategy", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#zero-overhead-abstraction-strategy", [
        [ "Stack Allocation", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#stack-allocation", null ],
        [ "Inlining Strategy", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#inlining-strategy", null ],
        [ "Return Value Optimization (RVO)", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#return-value-optimization-rvo", null ]
      ] ],
      [ "Header-Only Design", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#header-only-design", [
        [ "Rationale", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#rationale", null ],
        [ "Mitigation Strategies", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#mitigation-strategies", null ]
      ] ],
      [ "Template Metaprogramming", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#template-metaprogramming", [
        [ "Compile-Time Dimension Checking", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#compile-time-dimension-checking", null ],
        [ "SFINAE-Based Specialization", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#sfinae-based-specialization", null ],
        [ "Template Aliases for Convenience", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#template-aliases-for-convenience", null ]
      ] ],
      [ "SIMD Optimization Architecture", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#simd-optimization-architecture", [
        [ "Multi-Level Optimization Strategy", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#multi-level-optimization-strategy", null ],
        [ "CMSIS-DSP Integration", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#cmsis-dsp-integration", null ],
        [ "SIMD Intrinsics Wrapper Pattern", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#simd-intrinsics-wrapper-pattern", null ],
        [ "Platform Detection Macros", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#platform-detection-macros", null ]
      ] ],
      [ "Platform Abstraction", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#platform-abstraction", [
        [ "Three-Tier Platform Support", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#three-tier-platform-support", [
          [ "Tier 1: Desktop/Server (x86_64, ARM64)", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#tier-1-desktopserver-x86_64-arm64", null ],
          [ "Tier 2: Embedded Linux/RTOS (ARM Cortex-A)", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#tier-2-embedded-linuxrtos-arm-cortex-a", null ],
          [ "Tier 3: Microcontrollers (ARM Cortex-M)", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#tier-3-microcontrollers-arm-cortex-m", null ]
        ] ],
        [ "Compiler compatibility", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#compiler-compatibility", null ]
      ] ],
      [ "Type System", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#type-system", [
        [ "Scalar Type Requirements", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#scalar-type-requirements", null ],
        [ "Type Aliases", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#type-aliases-1", null ]
      ] ],
      [ "Memory Layout", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#memory-layout", [
        [ "Row-Major Matrix Storage", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#row-major-matrix-storage", null ],
        [ "SIMD-Friendly Alignment", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#simd-friendly-alignment", null ],
        [ "Structure Layout", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#structure-layout", null ]
      ] ],
      [ "Compile-Time Computation", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#compile-time-computation", [
        [ "constexpr Functions", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#constexpr-functions", null ],
        [ "Template Metaprogramming", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#template-metaprogramming-1", null ]
      ] ],
      [ "Safety Architecture", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#safety-architecture", [
        [ "Multi-Level Safety Strategy", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#multi-level-safety-strategy", null ],
        [ "Compile-Time Safety", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#compile-time-safety", null ],
        [ "Debug-Time Safety", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#debug-time-safety", null ],
        [ "Sanitizer Integration", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#sanitizer-integration", null ]
      ] ],
      [ "Performance Considerations", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#performance-considerations", [
        [ "Optimization Flags", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#optimization-flags", null ],
        [ "Profiling Recommendations", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#profiling-recommendations", null ],
        [ "Common Bottlenecks", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#common-bottlenecks", null ]
      ] ],
      [ "Future Architecture Direction", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#future-architecture-direction", [
        [ "Expression Templates (Planned)", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#expression-templates-planned", null ],
        [ "Matrix Views (Planned)", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#matrix-views-planned", null ],
        [ "Selected constexpr math (C++26, library-dependent)", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#selected-constexpr-math-c26-library-dependent", null ],
        [ "SIMD Abstraction Layer", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#simd-abstraction-layer", null ]
      ] ],
      [ "Design Trade-offs", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#design-trade-offs", null ],
      [ "References", "md__2home_2runner_2work_2microLA_2microLA_2ARCHITECTURE.html#references", null ]
    ] ],
    [ "MicroLA Benchmarking", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html", [
      [ "Reproducible Host Benchmarks", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#reproducible-host-benchmarks", null ],
      [ "Compile-Only Target Resources", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#compile-only-target-resources", null ],
      [ "Historical Snapshots", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#historical-snapshots", null ],
      [ "Matrix Multiplication Performance", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#matrix-multiplication-performance", [
        [ "4×4 Matrix Multiply (ns/op)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#autotoc_md44-matrix-multiply-nsop", null ],
        [ "3×3 Matrix Multiply (ns/op)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#autotoc_md33-matrix-multiply-nsop", null ],
        [ "Matrix Chain Multiplication (5× 4×4, ns/op)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#matrix-chain-multiplication-5-44-nsop", null ]
      ] ],
      [ "Vector Operations", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#vector-operations-1", [
        [ "Vec3 Normalize (ns/op)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#vec3-normalize-nsop", null ],
        [ "Vec3 Cross Product (ns/op)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#vec3-cross-product-nsop", null ],
        [ "Vec3 Dot Product (ns/op)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#vec3-dot-product-nsop", null ],
        [ "Vec4 Operations (SIMD-optimized, ns/op)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#vec4-operations-simd-optimized-nsop", null ]
      ] ],
      [ "Quaternion Operations", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#quaternion-operations", [
        [ "Quaternion Multiply (ns/op)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#quaternion-multiply-nsop", null ],
        [ "Quaternion Normalize (ns/op)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#quaternion-normalize-nsop", null ],
        [ "Quaternion SLERP (ns/op)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#quaternion-slerp-nsop", null ]
      ] ],
      [ "Compile-Time Performance", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#compile-time-performance", [
        [ "Identity Matrix Creation (C++17+)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#identity-matrix-creation-c17", null ]
      ] ],
      [ "Code Size Comparison (ARM Cortex-M4)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#code-size-comparison-arm-cortex-m4", null ],
      [ "Memory Footprint", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#memory-footprint", null ],
      [ "Compilation Time", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#compilation-time", null ],
      [ "Real-World Application Benchmarks", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#real-world-application-benchmarks", [
        [ "IMU Sensor Fusion (100 Hz update)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#imu-sensor-fusion-100-hz-update", null ],
        [ "Robot Kinematics (6-DOF manipulator)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#robot-kinematics-6-dof-manipulator", null ],
        [ "3D Graphics Pipeline (1000 vertices)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#autotoc_md3d-graphics-pipeline-1000-vertices", null ],
        [ "Kalman Filter (10-state)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#kalman-filter-10-state", null ]
      ] ],
      [ "Platform-Specific Results", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#platform-specific-results", [
        [ "ARM Cortex-M4F (STM32F4, 168 MHz, single-precision FPU)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#arm-cortex-m4f-stm32f4-168-mhz-single-precision-fpu", [
          [ "Core Operations", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#core-operations", null ]
        ] ],
        [ "ARM Cortex-M7 (STM32H7, 480 MHz, FPU + CMSIS-DSP)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#arm-cortex-m7-stm32h7-480-mhz-fpu--cmsis-dsp", [
          [ "Vector Operations (cycles)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#vector-operations-cycles", null ],
          [ "Matrix Operations (cycles)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#matrix-operations-cycles", null ],
          [ "Quaternion Operations (cycles)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#quaternion-operations-cycles", null ]
        ] ],
        [ "Raspberry Pi 4 (ARM Cortex-A72, NEON)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#raspberry-pi-4-arm-cortex-a72-neon", null ],
        [ "Apple M1 (ARM64, NEON)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#apple-m1-arm64-neon", null ],
        [ "x86-64 (AMD Ryzen 7, AVX2)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#x86-64-amd-ryzen-7-avx2", null ]
      ] ],
      [ "CMSIS-DSP Performance Analysis", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#cmsis-dsp-performance-analysis", [
        [ "Power Consumption (Cortex-M7 @ 480 MHz)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#power-consumption-cortex-m7--480-mhz", null ],
        [ "Memory Bandwidth (Cortex-M7 with Cache)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#memory-bandwidth-cortex-m7-with-cache", null ],
        [ "Code Size Impact (ARM GCC 12.3, -O2)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#code-size-impact-arm-gcc-123--o2", null ],
        [ "Typical Application Profiles", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#typical-application-profiles", [
          [ "Motor Control (FOC, 20 kHz)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#motor-control-foc-20-khz", null ],
          [ "IMU Sensor Fusion (Mahony filter, 1 kHz)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#imu-sensor-fusion-mahony-filter-1-khz", null ],
          [ "6-DOF Robot Arm Kinematics (200 Hz)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#autotoc_md6-dof-robot-arm-kinematics-200-hz", null ]
        ] ]
      ] ],
      [ "Safety & Debug Performance", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#safety--debug-performance", [
        [ "Bounds Checking (<tt>at()</tt> methods, MICROLA_DEBUG enabled)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#bounds-checking-at-methods-microla_debug-enabled", null ],
        [ "Division by Zero Checks", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#division-by-zero-checks", null ]
      ] ],
      [ "Comparative Strengths", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#comparative-strengths", [
        [ "MicroLA Wins", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#microla-wins", null ],
        [ "Eigen Wins", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#eigen-wins", null ],
        [ "GLM Wins", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#glm-wins", null ],
        [ "Blaze Wins", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#blaze-wins", null ]
      ] ],
      [ "Performance Tuning Tips", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#performance-tuning-tips", [
        [ "For ARM Cortex-M (CMSIS-DSP)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#for-arm-cortex-m-cmsis-dsp", null ],
        [ "For ARM Cortex-A (NEON)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#for-arm-cortex-a-neon", null ],
        [ "General Optimization", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#general-optimization", null ]
      ] ],
      [ "Summary", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#summary", null ],
      [ "Reproducing Results", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#reproducing-results", null ],
      [ "Numerical Algorithm Performance", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#numerical-algorithm-performance", [
        [ "QR Decomposition (Householder Reflections)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#qr-decomposition-householder-reflections", null ],
        [ "Eigenvalue Computation (QR Algorithm)", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#eigenvalue-computation-qr-algorithm", null ],
        [ "Matrix Decompositions Summary", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#matrix-decompositions-summary", null ]
      ] ],
      [ "Benchmark Methodology", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#benchmark-methodology", null ],
      [ "Conclusion", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#conclusion", [
        [ "🏆 Performance Winners", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#autotoc_md-performance-winners", null ],
        [ "✅ Quality Assurance", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#autotoc_md-quality-assurance", null ],
        [ "🚀 Use Case Fit", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#autotoc_md-use-case-fit", null ],
        [ "📊 Performance Summary", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#autotoc_md-performance-summary", null ],
        [ "Reproducing Benchmarks", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#reproducing-benchmarks", null ]
      ] ],
      [ "Cortex-M execution and resource measurements", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#cortex-m-execution-and-resource-measurements", [
        [ "CI regression budgets", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#ci-regression-budgets", null ],
        [ "Physical Cortex-M probes", "md__2home_2runner_2work_2microLA_2microLA_2PERFORMANCE.html#physical-cortex-m-probes", null ]
      ] ]
    ] ],
    [ "Compliance and Static Analysis Baseline", "md__2home_2runner_2work_2microLA_2microLA_2COMPLIANCE.html", [
      [ "Baseline rule sets (automated)", "md__2home_2runner_2work_2microLA_2microLA_2COMPLIANCE.html#baseline-rule-sets-automated", null ],
      [ "CI enforcement", "md__2home_2runner_2work_2microLA_2microLA_2COMPLIANCE.html#ci-enforcement", null ],
      [ "Exceptions and deviations", "md__2home_2runner_2work_2microLA_2microLA_2COMPLIANCE.html#exceptions-and-deviations", null ],
      [ "Stronger claims (MISRA / AUTOSAR / certified tools)", "md__2home_2runner_2work_2microLA_2microLA_2COMPLIANCE.html#stronger-claims-misra--autosar--certified-tools", null ],
      [ "Getting started (local)", "md__2home_2runner_2work_2microLA_2microLA_2COMPLIANCE.html#getting-started-local", null ],
      [ "Contact", "md__2home_2runner_2work_2microLA_2microLA_2COMPLIANCE.html#contact", null ]
    ] ],
    [ "MicroLA Documentation Index", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html", [
      [ "📚 Documentation Structure", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#autotoc_md-documentation-structure", [
        [ "Root Level Documentation", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#root-level-documentation", null ],
        [ "Detailed Documentation (<tt>docs/</tt>)", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#detailed-documentation-docs", null ],
        [ "Design Diagrams (<tt>design/</tt>)", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#design-diagrams-design", null ],
        [ "Examples (<tt>examples/</tt>)", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#examples-examples", null ],
        [ "Benchmarks (<tt>benchmarks/</tt>)", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#benchmarks-benchmarks", null ]
      ] ],
      [ "🎯 Quick Navigation", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#autotoc_md-quick-navigation", [
        [ "For First-Time Users", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#for-first-time-users", null ],
        [ "For API Reference", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#for-api-reference", null ],
        [ "For Optimization", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#for-optimization", null ],
        [ "For Contributors", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#for-contributors-1", null ]
      ] ],
      [ "🔧 Tools and Configuration", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#autotoc_md-tools-and-configuration", [
        [ "PlantUML Diagram Generation", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#plantuml-diagram-generation", null ],
        [ "Build System", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#build-system", null ]
      ] ],
      [ "Verification", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#verification", null ],
      [ "🔄 Maintenance", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#autotoc_md-maintenance", [
        [ "Regular Updates", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#regular-updates", null ],
        [ "Documentation Reviews", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#documentation-reviews", null ]
      ] ],
      [ "📝 License", "md__2home_2runner_2work_2microLA_2microLA_2DOCUMENTATION__INDEX.html#autotoc_md-license", null ]
    ] ],
    [ "Linear Algebra Library Documentation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html", [
      [ "Features", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#features-1", null ],
      [ "Including the Library", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#including-the-library", [
        [ "Option 1: Umbrella header plus explicit extensions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#option-1-umbrella-header-plus-explicit-extensions", null ],
        [ "Option 2: Modular Includes (Recommended for Faster Compilation)", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#option-2-modular-includes-recommended-for-faster-compilation", null ],
        [ "Header Organization", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#header-organization-1", null ]
      ] ],
      [ "Table of Contents", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#table-of-contents-2", null ],
      [ "Constants Namespace", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#constants-namespace", [
        [ "Available Constants", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#available-constants", null ],
        [ "Features", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#features-2", null ]
      ] ],
      [ "Vec Class", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#vec-class", [
        [ "Description", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#description", null ],
        [ "Query Methods", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#query-methods", null ],
        [ "Construction", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#construction", null ],
        [ "Component Access", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#component-access", null ],
        [ "Arithmetic Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#arithmetic-operations", null ],
        [ "Vector Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#vector-operations-2", null ],
        [ "Advanced Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#advanced-operations", null ],
        [ "Utility Functions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#utility-functions", null ]
      ] ],
      [ "VectorView Class", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#vectorview-class", [
        [ "Description", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#description-1", null ],
        [ "Construction", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#construction-1", null ],
        [ "Element Access", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#element-access", null ],
        [ "Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#operations", null ],
        [ "Query Methods", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#query-methods-1", null ],
        [ "Safety", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#safety", null ]
      ] ],
      [ "Mat Class", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#mat-class", [
        [ "Description", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#description-2", null ],
        [ "Query Methods", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#query-methods-2", null ],
        [ "Construction", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#construction-2", null ],
        [ "Element Access", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#element-access-1", null ],
        [ "Arithmetic Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#arithmetic-operations-1", null ],
        [ "Matrix Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#matrix-operations-1", null ],
        [ "Utility Functions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#utility-functions-1", null ]
      ] ],
      [ "SquareMat Class", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#squaremat-class", [
        [ "Solving systems", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#solving-systems", null ],
        [ "Least squares and symmetric systems", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#least-squares-and-symmetric-systems", null ],
        [ "Square solve diagnostics", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#square-solve-diagnostics", null ],
        [ "Caller-owned workspaces", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#caller-owned-workspaces", null ],
        [ "Structured matrix products", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#structured-matrix-products", null ],
        [ "Checked integer operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#checked-integer-operations", null ],
        [ "Additional Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#additional-operations", null ],
        [ "3D Rotation Matrices", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md3d-rotation-matrices", null ],
        [ "Scale and Translation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#scale-and-translation", null ]
      ] ],
      [ "Quaternion Class", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#quaternion-class", [
        [ "Description", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#description-3", null ],
        [ "Construction", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#construction-3", null ],
        [ "Component Access", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#component-access-1", null ],
        [ "Arithmetic Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#arithmetic-operations-2", null ],
        [ "Quaternion Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#quaternion-operations-1", null ],
        [ "Rotating Vectors", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#rotating-vectors", null ],
        [ "Euler Angle Conversions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#euler-angle-conversions", null ],
        [ "Interpolation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#interpolation", null ],
        [ "Comparison", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#comparison", null ]
      ] ],
      [ "Version API", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#version-api-1", [
        [ "Description", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#description-4", null ],
        [ "Version Information", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#version-information", null ],
        [ "Version Macros", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#version-macros", null ],
        [ "Version Struct", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#version-struct", null ]
      ] ],
      [ "SIMD Optimizations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#simd-optimizations-1", [
        [ "ARM NEON Optimizations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#arm-neon-optimizations", [
          [ "Enabling NEON", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#enabling-neon", null ],
          [ "NEON-Optimized Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#neon-optimized-operations", null ]
        ] ],
        [ "CMSIS-DSP Optimizations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#cmsis-dsp-optimizations", [
          [ "Enabling CMSIS", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#enabling-cmsis", null ],
          [ "CMSIS-Optimized Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#cmsis-optimized-operations", null ]
        ] ],
        [ "Performance Notes", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#performance-notes", null ],
        [ "Namespace Usage", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#namespace-usage", null ]
      ] ],
      [ "Mathematical Utilities", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#mathematical-utilities-1", [
        [ "Constants", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#constants-1", null ],
        [ "Angle Utilities", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#angle-utilities", null ],
        [ "Clamping Utilities", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#clamping-utilities", null ]
      ] ],
      [ "Common Patterns", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#common-patterns-1", [
        [ "3D Rotation Pipeline", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md3d-rotation-pipeline", null ],
        [ "Accelerometer Angle Calculation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#accelerometer-angle-calculation", null ],
        [ "Transformation Chain", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#transformation-chain", null ],
        [ "Linear Interpolation Animation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#linear-interpolation-animation", null ],
        [ "Working with contiguous element storage", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#working-with-contiguous-element-storage", null ]
      ] ],
      [ "Type Aliases", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#type-aliases-2", null ],
      [ "Build Requirements", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#build-requirements", null ],
      [ "Version", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#version-2", null ],
      [ "License", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#license-2", null ],
      [ "Embedded-safe APIs", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#embedded-safe-apis", null ]
    ] ],
    [ "MicroLA Cookbook", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html", [
      [ "Table of Contents", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#table-of-contents-3", null ],
      [ "Embedded C++20 Checklist", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#embedded-c20-checklist", null ],
      [ "IMU Sensor Fusion", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#imu-sensor-fusion", null ],
      [ "Planar Robot Kinematics", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#planar-robot-kinematics", null ],
      [ "Kalman Filtering", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#kalman-filtering-1", null ],
      [ "Extended Kalman Filtering", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#extended-kalman-filtering", [
        [ "Example 1: Constant Turn Rate and Velocity (CTRV) Model", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#example-1-constant-turn-rate-and-velocity-ctrv-model", null ],
        [ "Example 2: Range-Bearing Tracking (Radar/Sonar)", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#example-2-range-bearing-tracking-radarsonar", null ],
        [ "Example 3: Attitude Estimation with Quaternions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#example-3-attitude-estimation-with-quaternions", null ],
        [ "EKF Best Practices", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#ekf-best-practices", null ]
      ] ],
      [ "4x4 Transform Assembly", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md4x4-transform-assembly", null ],
      [ "Collision Detection", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#collision-detection", null ],
      [ "Interpolation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#interpolation-1", null ],
      [ "Allocation-Sensitive Matrix Diagnostics", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#allocation-sensitive-matrix-diagnostics", null ],
      [ "Additional Resources", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#additional-resources-1", null ],
      [ "Contributing Recipes", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#contributing-recipes", null ]
    ] ],
    [ "C++ Standard Features", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Cpp__Standard__Optimizations.html", [
      [ "C++20 Baseline", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Cpp__Standard__Optimizations.html#c20-baseline", null ],
      [ "Compile-Time Rotations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Cpp__Standard__Optimizations.html#compile-time-rotations-1", null ],
      [ "Feature Macros", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Cpp__Standard__Optimizations.html#feature-macros", null ],
      [ "Views And Future Features", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Cpp__Standard__Optimizations.html#views-and-future-features", null ],
      [ "Verification", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Cpp__Standard__Optimizations.html#verification-1", null ]
    ] ],
    [ "MicroLA Reconstruction Design", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html", [
      [ "1. Purpose and interpretation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md1-purpose-and-interpretation", [
        [ "Contents", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#contents", null ],
        [ "1.1 Intended users", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md11-intended-users", null ],
        [ "1.2 Goals and non-goals", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md12-goals-and-non-goals", null ],
        [ "1.3 Minimal compatibility check", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md13-minimal-compatibility-check", null ]
      ] ],
      [ "2. System architecture", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md2-system-architecture", [
        [ "2.1 Required module boundaries", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md21-required-module-boundaries", null ],
        [ "2.2 Dependency direction", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md22-dependency-direction", null ],
        [ "2.3 Ownership and concurrency", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md23-ownership-and-concurrency", null ]
      ] ],
      [ "3. Mathematical and representation conventions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md3-mathematical-and-representation-conventions", [
        [ "3.1 Scalars and dimensions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md31-scalars-and-dimensions", null ],
        [ "3.2 Coordinates and composition", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md32-coordinates-and-composition", null ],
        [ "3.3 Units", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md33-units", null ],
        [ "3.4 Memory and ABI", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md34-memory-and-abi", null ]
      ] ],
      [ "4. Core mathematics and view contracts", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md4-core-mathematics-and-view-contracts", [
        [ "4.1 Owning vectors", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md41-owning-vectors", [
          [ "Construction and access", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#construction-and-access", null ],
          [ "Arithmetic and comparison", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#arithmetic-and-comparison", null ],
          [ "Division, norm, and degeneracy", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#division-norm-and-degeneracy", null ],
          [ "Geometric and component helpers", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#geometric-and-component-helpers", null ]
        ] ],
        [ "4.2 Owning matrices", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md42-owning-matrices", [
          [ "Construction and access", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#construction-and-access-1", null ],
          [ "Arithmetic and norms", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#arithmetic-and-norms", null ],
          [ "Rotation constructors", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#rotation-constructors", null ]
        ] ],
        [ "4.3 Inversion, decompositions, and eigenvalues", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md43-inversion-decompositions-and-eigenvalues", [
          [ "Determinant and inverse", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#determinant-and-inverse", null ],
          [ "Hosted factorization APIs", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#hosted-factorization-apis", null ],
          [ "QR eigenvalues and allocation boundary", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#qr-eigenvalues-and-allocation-boundary", null ]
        ] ],
        [ "4.4 Quaternions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md44-quaternions", null ],
        [ "4.5 Borrowed matrix views", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md45-borrowed-matrix-views", null ],
        [ "4.6 Borrowed vector views", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md46-borrowed-vector-views", null ],
        [ "4.7 Geometry", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md47-geometry", [
          [ "Rays and planes", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#rays-and-planes", null ],
          [ "Axis-aligned boxes", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#axis-aligned-boxes", null ],
          [ "Spheres", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#spheres", null ],
          [ "Triangles", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#triangles", null ],
          [ "Free intersection functions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#free-intersection-functions", null ],
          [ "Frusta", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#frusta", null ]
        ] ]
      ] ],
      [ "5. Generic state estimation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md5-generic-state-estimation", [
        [ "5.1 Shared dimensions and state", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md51-shared-dimensions-and-state", null ],
        [ "5.2 Linear filter", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md52-linear-filter", null ],
        [ "5.3 Extended Kalman filter", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md53-extended-kalman-filter", null ],
        [ "5.4 Resource and failure policy", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md54-resource-and-failure-policy", null ]
      ] ],
      [ "6. Sensor-fusion data model and configuration", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md6-sensor-fusion-data-model-and-configuration", [
        [ "6.1 Public enumerations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md61-public-enumerations", null ],
        [ "6.2 Samples, calibration, and results", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md62-samples-calibration-and-results", null ],
        [ "6.3 Orientation policy defaults", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md63-orientation-policy-defaults", null ],
        [ "6.4 Relative policy defaults", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md64-relative-policy-defaults", null ]
      ] ],
      [ "7. Per-entity orientation state machine", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md7-per-entity-orientation-state-machine", [
        [ "7.1 Public surface", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md71-public-surface", null ],
        [ "7.2 Timing and transactional rejection", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md72-timing-and-transactional-rejection", null ],
        [ "7.3 Measurement gates and initialization", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md73-measurement-gates-and-initialization", null ],
        [ "7.4 Magnetic acceptance and learning", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md74-magnetic-acceptance-and-learning", null ],
        [ "7.5 Accelerometer-only backend", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md75-accelerometer-only-backend", null ],
        [ "7.6 Mahony-style backend", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md76-mahony-style-backend", null ],
        [ "7.7 Multiplicative EKF backend", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md77-multiplicative-ekf-backend", null ],
        [ "7.8 Drift, confidence, and validity", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md78-drift-confidence-and-validity", null ]
      ] ],
      [ "8. Relative-angle estimator", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md8-relative-angle-estimator", [
        [ "8.1 API and ownership", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md81-api-and-ownership", null ],
        [ "8.2 Alignment and reference transform", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md82-alignment-and-reference-transform", null ],
        [ "8.3 Frame and hinge checks", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md83-frame-and-hinge-checks", null ],
        [ "8.4 Scalar extraction", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md84-scalar-extraction", null ],
        [ "8.5 Relative diagnostics and publication", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md85-relative-diagnostics-and-publication", null ]
      ] ],
      [ "9. Numerical utility and platform contracts", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md9-numerical-utility-and-platform-contracts", [
        [ "9.1 Constants and precision selection", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md91-constants-and-precision-selection", null ],
        [ "9.2 Stable numerical functions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md92-stable-numerical-functions", null ],
        [ "9.3 Guarded scalar math", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md93-guarded-scalar-math", null ],
        [ "9.4 Opt-in fast math", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md94-opt-in-fast-math", null ],
        [ "9.5 Compiler gates, alignment, and allocation policy", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md95-compiler-gates-alignment-and-allocation-policy", null ],
        [ "9.6 SIMD buffer primitives", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md96-simd-buffer-primitives", null ],
        [ "9.7 Resource inspection and version", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md97-resource-inspection-and-version", null ]
      ] ],
      [ "10. Packaging and build integration", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md10-packaging-and-build-integration", [
        [ "10.1 CMake interface", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md101-cmake-interface", null ],
        [ "10.2 Zephyr and package managers", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md102-zephyr-and-package-managers", null ],
        [ "10.3 Licensing and generated documentation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md103-licensing-and-generated-documentation", null ]
      ] ],
      [ "11. Verification and acceptance", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md11-verification-and-acceptance", [
        [ "11.1 Build matrix", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md111-build-matrix", null ],
        [ "11.2 Numerical test methodology", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md112-numerical-test-methodology", null ],
        [ "11.3 Filter and fusion acceptance cases", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md113-filter-and-fusion-acceptance-cases", null ],
        [ "11.4 Tooling and reproducibility", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md114-tooling-and-reproducibility", null ],
        [ "11.5 Performance and resource acceptance", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md115-performance-and-resource-acceptance", null ]
      ] ],
      [ "12. Implementation sequence", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md12-implementation-sequence", null ],
      [ "13. Reconstruction smoke program", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md13-reconstruction-smoke-program", null ],
      [ "14. Evidence and maintenance", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md14-evidence-and-maintenance", null ]
    ] ],
    [ "MicroLA Documentation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2README.html", [
      [ "Overview", "md__2home_2runner_2work_2microLA_2microLA_2docs_2README.html#overview", null ],
      [ "Development", "md__2home_2runner_2work_2microLA_2microLA_2docs_2README.html#development", null ],
      [ "API documentation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2README.html#api-documentation", null ],
      [ "Detailed Documentation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2README.html#detailed-documentation", [
        [ "Core Documentation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2README.html#core-documentation", null ],
        [ "Advanced Topics", "md__2home_2runner_2work_2microLA_2microLA_2docs_2README.html#advanced-topics", null ],
        [ "Integration Guides", "md__2home_2runner_2work_2microLA_2microLA_2docs_2README.html#integration-guides", null ]
      ] ],
      [ "Examples", "md__2home_2runner_2work_2microLA_2microLA_2docs_2README.html#examples-2", null ],
      [ "Design Diagrams", "md__2home_2runner_2work_2microLA_2microLA_2docs_2README.html#design-diagrams", null ]
    ] ],
    [ "MicroLA Release Contract", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html", [
      [ "Language and Configuration", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#language-and-configuration", null ],
      [ "1.x API and Compatibility", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#autotoc_md1x-api-and-compatibility", null ],
      [ "1.0.0-rc.1 Qualification Gates", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#autotoc_md100-rc1-qualification-gates", null ],
      [ "Package Consumers", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#package-consumers", null ],
      [ "Ownership, Timing, and ISR Use", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#ownership-timing-and-isr-use", null ],
      [ "Validation Scope", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#validation-scope", null ],
      [ "Resource and Backend Selection", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#resource-and-backend-selection", null ],
      [ "SIMD Scope", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#simd-scope", null ],
      [ "Release Evidence", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#release-evidence", null ]
    ] ],
    [ "Sensor Fusion and Relative Angle Estimation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html", [
      [ "Overview", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#overview-1", null ],
      [ "Main Types", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#main-types", null ],
      [ "Units Policy", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#units-policy", null ],
      [ "Maintained Example", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#maintained-example", null ],
      [ "Compile-Checked Orientation Smoke Test", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#compile-checked-orientation-smoke-test", null ],
      [ "Backend Choices", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#backend-choices", [
        [ "Measurement-only recovery", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#measurement-only-recovery", null ]
      ] ],
      [ "Scalar Outputs", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#scalar-outputs", null ],
      [ "Observability Model", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#observability-model", null ],
      [ "High-Dynamics Configs", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#high-dynamics-configs", [
        [ "<tt>held_orientation_confidence</tt>", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#held_orientation_confidence", null ],
        [ "<tt>timestamp_needs_reset()</tt>", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#timestamp_needs_reset", null ]
      ] ],
      [ "Compile-Time Policy Model", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#compile-time-policy-model", null ],
      [ "Tuning Knobs", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#tuning-knobs", [
        [ "Timing and freshness", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#timing-and-freshness", null ],
        [ "Validity gates", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#validity-gates", null ],
        [ "Mahony backend gains", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#mahony-backend-gains", null ],
        [ "MEKF backend noise model", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#mekf-backend-noise-model", null ],
        [ "Frame conventions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#frame-conventions", null ],
        [ "Relative-output policy", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#relative-output-policy", null ]
      ] ],
      [ "Runtime Calibration", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#runtime-calibration", null ],
      [ "Typical Usage", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#typical-usage", null ],
      [ "Filtering Strategies for Improved Performance", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#filtering-strategies-for-improved-performance", [
        [ "Built-In Filtering", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#built-in-filtering", null ],
        [ "Pre-Filtering Raw Sensor Data", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#pre-filtering-raw-sensor-data", null ],
        [ "Application-Specific Strategies", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#application-specific-strategies", null ],
        [ "Filtering Trade-Offs", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#filtering-trade-offs", null ],
        [ "Post-Filtering Orientation Output", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#post-filtering-orientation-output", null ],
        [ "Recommended Starting Point", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#recommended-starting-point", null ]
      ] ],
      [ "Known Limitations and Failure Modes", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#known-limitations-and-failure-modes", [
        [ "Fundamental Assumptions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#fundamental-assumptions", null ],
        [ "Freefall and Zero-G Environments", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#freefall-and-zero-g-environments", null ],
        [ "High-G Impacts and Extreme Acceleration", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#high-g-impacts-and-extreme-acceleration", null ],
        [ "Running and Rhythmic Motion", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#running-and-rhythmic-motion", null ],
        [ "High Angular Rates", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#high-angular-rates", null ],
        [ "Magnetometer Disturbances", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#magnetometer-disturbances", null ],
        [ "Summary Table", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#summary-table", null ],
        [ "Design Response", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#design-response", null ]
      ] ],
      [ "Current Scope Notes", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#current-scope-notes", null ]
    ] ],
    [ "SIMD Optimization Guide", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SIMD__Optimizations.html", [
      [ "Implemented Paths", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SIMD__Optimizations.html#implemented-paths", null ],
      [ "Configuration", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SIMD__Optimizations.html#configuration", null ],
      [ "Memory And Alignment", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SIMD__Optimizations.html#memory-and-alignment", null ],
      [ "Reproducible Benchmarks", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SIMD__Optimizations.html#reproducible-benchmarks", null ],
      [ "Accuracy And Target Validation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SIMD__Optimizations.html#accuracy-and-target-validation", null ],
      [ "References", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SIMD__Optimizations.html#references-1", null ]
    ] ],
    [ "MicroLA Troubleshooting Guide", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html", [
      [ "Table of Contents", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#table-of-contents-4", null ],
      [ "Compilation Issues", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#compilation-issues", [
        [ "Error: \"no member named 'MICROLA_CONSTEXPR' in namespace 'microla'\"", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#error-no-member-named-microla_constexpr-in-namespace-microla", null ],
        [ "Error: \"cannot convert 'microla::Vec<float, 3>' to 'float*'\"", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#error-cannot-convert-microlavecfloat-3-to-float", null ],
        [ "Error: \"call to constexpr function is not a constant expression\"", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#error-call-to-constexpr-function-is-not-a-constant-expression", null ],
        [ "Warning: \"unused variable\" for temporaries", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#warning-unused-variable-for-temporaries", null ],
        [ "Error: \"no matching function for call to 'Mat<float, 4, 4>::Mat(int)'\"", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#error-no-matching-function-for-call-to-matfloat-4-4matint", null ],
        [ "Compilation time too long (>60 seconds)", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#compilation-time-too-long-60-seconds", null ]
      ] ],
      [ "Linker Errors", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#linker-errors", [
        [ "Error: \"undefined reference to 'microla::version()'\"", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#error-undefined-reference-to-microlaversion", null ],
        [ "Error: \"multiple definition of 'microla::constants::pi'\"", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#error-multiple-definition-of-microlaconstantspi", null ],
        [ "Error: \"undefined reference to '__aeabi_uldivmod'\" (ARM Cortex-M)", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#error-undefined-reference-to-__aeabi_uldivmod-arm-cortex-m", null ]
      ] ],
      [ "Runtime Problems", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#runtime-problems", [
        [ "Segmentation fault / Access violation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#segmentation-fault--access-violation", null ],
        [ "NaN (Not-a-Number) propagation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#nan-not-a-number-propagation", null ],
        [ "Incorrect rotation results", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#incorrect-rotation-results", null ],
        [ "Matrix inversion fails", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#matrix-inversion-fails", null ]
      ] ],
      [ "Performance Issues", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#performance-issues", [
        [ "Operations slower than expected", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#operations-slower-than-expected", null ],
        [ "High memory usage", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#high-memory-usage", null ]
      ] ],
      [ "SIMD/Platform-Specific Issues", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#simdplatform-specific-issues", [
        [ "NEON not detected on ARM", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#neon-not-detected-on-arm", null ],
        [ "SIMD results differ from scalar", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#simd-results-differ-from-scalar", null ],
        [ "Illegal instruction / SIGILL on ARM Cortex-M", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#illegal-instruction--sigill-on-arm-cortex-m", null ]
      ] ],
      [ "Build System Integration", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#build-system-integration", [
        [ "CMake: \"Target 'microla' not found\"", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#cmake-target-microla-not-found", null ],
        [ "Zephyr: \"module 'microla' not found\"", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#zephyr-module-microla-not-found", null ],
        [ "PlatformIO / Arduino integration", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#platformio--arduino-integration", null ]
      ] ],
      [ "Debugging Techniques", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#debugging-techniques", [
        [ "Enable assertions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#enable-assertions", null ],
        [ "Print matrix contents", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#print-matrix-contents", null ],
        [ "Sanitizer instrumentation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#sanitizer-instrumentation", null ],
        [ "GDB debugging", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#gdb-debugging", null ]
      ] ],
      [ "Common Error Messages", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#common-error-messages", null ],
      [ "Getting Help", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#getting-help", [
        [ "Bug Report Template", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#bug-report-template", null ]
      ] ]
    ] ],
    [ "Namespaces", "namespaces.html", [
      [ "Namespace List", "namespaces.html", "namespaces_dup" ],
      [ "Namespace Members", "namespacemembers.html", [
        [ "All", "namespacemembers.html", "namespacemembers_dup" ],
        [ "Functions", "namespacemembers_func.html", null ],
        [ "Variables", "namespacemembers_vars.html", null ],
        [ "Typedefs", "namespacemembers_type.html", null ],
        [ "Enumerations", "namespacemembers_enum.html", null ]
      ] ]
    ] ],
    [ "Concepts", "concepts.html", "concepts" ],
    [ "Classes", "annotated.html", [
      [ "Class List", "annotated.html", "annotated_dup" ],
      [ "Class Index", "classes.html", null ],
      [ "Class Hierarchy", "hierarchy.html", "hierarchy" ],
      [ "Class Members", "functions.html", [
        [ "All", "functions.html", "functions_dup" ],
        [ "Functions", "functions_func.html", "functions_func" ],
        [ "Variables", "functions_vars.html", null ],
        [ "Typedefs", "functions_type.html", null ],
        [ "Enumerations", "functions_enum.html", null ],
        [ "Enumerator", "functions_eval.html", null ]
      ] ]
    ] ],
    [ "Files", "files.html", [
      [ "File List", "files.html", "files_dup" ],
      [ "File Members", "globals.html", [
        [ "All", "globals.html", null ],
        [ "Macros", "globals_defs.html", null ]
      ] ]
    ] ]
  ] ]
];

var NAVTREEINDEX =
[
"annotated.html",
"classmicrola_1_1Mat.html#a55aca8641f50aff0df8b3e0e8c0f7f3b",
"classmicrola_1_1Quaternion.html#a8728db2c366a5689565e31d25e99caf6",
"classmicrola_1_1Vec.html#adedb13e737230855ec2aaab0a03b5b11",
"functions_d.html",
"md__2home_2runner_2work_2microLA_2microLA_2CONTRIBUTING.html#documentation-1",
"md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#utility-functions-1",
"namespacemembers_h.html",
"namespacemicrola_1_1fusion_1_1detail.html#ad90d4e9908726fa55a220d9cc6086dd4",
"simd__helpers_8hpp.html#a53cc6c85bec64e65d502e179a01a1041",
"structmicrola_1_1fusion_1_1OrientationConfigBase.html#a8cde7a5ee6c68119e6e26415f6d0dcbe",
"structmicrola_1_1geometry_1_1Frustum.html#a61798c7bac01531933cd8ade5749e01e"
];

var SYNCONMSG = 'click to disable panel synchronisation';
var SYNCOFFMSG = 'click to enable panel synchronisation';