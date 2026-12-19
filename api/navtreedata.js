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
    [ "Features", "index.html#autotoc_md1", null ],
    [ "Quick Start", "index.html#autotoc_md2", [
      [ "As a Git Submodule", "index.html#autotoc_md3", null ],
      [ "Installed CMake package", "index.html#autotoc_md4", null ],
      [ "As a Zephyr Module", "index.html#autotoc_md5", null ],
      [ "Direct Include", "index.html#autotoc_md6", null ]
    ] ],
    [ "Usage Examples", "index.html#autotoc_md7", [
      [ "Vector Operations", "index.html#autotoc_md8", null ],
      [ "Matrix Operations", "index.html#autotoc_md9", null ],
      [ "Quaternion Rotations", "index.html#autotoc_md10", null ],
      [ "Mathematical Utilities", "index.html#autotoc_md11", null ],
      [ "Compile-Time Rotations", "index.html#autotoc_md12", null ],
      [ "Kalman Filtering", "index.html#autotoc_md13", null ],
      [ "Safe Math (Safety-Critical Systems)", "index.html#autotoc_md14", null ],
      [ "Fast Math (High-Performance Approximations)", "index.html#autotoc_md15", null ],
      [ "Numerical Stability", "index.html#autotoc_md16", null ]
    ] ],
    [ "Examples", "index.html#autotoc_md17", [
      [ "Basic Usage (<span class=\"tt\">basic_usage.cpp</span>)", "index.html#autotoc_md18", null ],
      [ "Sensor Fusion (<span class=\"tt\">sensor_fusion.cpp</span>)", "index.html#autotoc_md19", null ],
      [ "Kalman Filtering (<span class=\"tt\">kalman_demo.cpp</span>)", "index.html#autotoc_md20", null ],
      [ "Robotics Kinematics (<span class=\"tt\">robotics_kinematics.cpp</span>)", "index.html#autotoc_md21", null ],
      [ "Graphics Pipeline (<span class=\"tt\">graphics_pipeline.cpp</span>)", "index.html#autotoc_md22", null ],
      [ "Compile-Time Rotations (<span class=\"tt\">constexpr_rotations.cpp</span>)", "index.html#autotoc_md23", null ],
      [ "Advanced Features (<span class=\"tt\">advanced_features_demo.cpp</span>)", "index.html#autotoc_md24", null ]
    ] ],
    [ "Performance Benchmarks", "index.html#autotoc_md25", null ],
    [ "Documentation", "index.html#autotoc_md26", null ],
    [ "SIMD Optimizations", "index.html#autotoc_md27", [
      [ "ARM NEON (Cortex-A, ARM64, Apple Silicon)", "index.html#autotoc_md28", null ],
      [ "CMSIS-DSP (Cortex-M)", "index.html#autotoc_md29", null ]
    ] ],
    [ "Additional Documentation", "index.html#autotoc_md30", null ],
    [ "Library Components", "index.html#autotoc_md31", [
      [ "Header Organization", "index.html#autotoc_md32", null ],
      [ "Vec&lt;T, N&gt;", "index.html#autotoc_md33", null ],
      [ "Mat&lt;T, R, C&gt;", "index.html#autotoc_md34", null ],
      [ "SquareMat&lt;T, N&gt;", "index.html#autotoc_md35", null ],
      [ "Quaternion&lt;T&gt;", "index.html#autotoc_md36", null ],
      [ "Version API", "index.html#autotoc_md37", null ]
    ] ],
    [ "Requirements", "index.html#autotoc_md38", null ],
    [ "Performance", "index.html#autotoc_md39", null ],
    [ "Building Examples and Tests", "index.html#autotoc_md40", null ],
    [ "Integration with Zephyr", "index.html#autotoc_md41", null ],
    [ "Testing", "index.html#autotoc_md42", [
      [ "Unit Tests", "index.html#autotoc_md43", null ],
      [ "Sanitizers", "index.html#autotoc_md44", null ],
      [ "Development Checks", "index.html#autotoc_md45", null ]
    ] ],
    [ "Using with IAR Embedded Workbench", "index.html#autotoc_md46", null ],
    [ "AI-Assisted Development", "index.html#autotoc_md47", null ],
    [ "License", "index.html#autotoc_md48", [
      [ "AI Generation Disclosure", "index.html#autotoc_md49", null ]
    ] ],
    [ "Contributing", "index.html#autotoc_md50", null ],
    [ "Authors", "index.html#autotoc_md51", null ],
    [ "Version", "index.html#autotoc_md52", null ],
    [ "MicroLA Quick Reference", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html", [
      [ "Quick Links", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md54", null ],
      [ "Vectors", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md56", null ],
      [ "Matrices", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md58", null ],
      [ "Quaternions", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md60", null ],
      [ "Constants", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md62", null ],
      [ "Utilities", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md64", null ],
      [ "Compile-Time Operations", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md66", null ],
      [ "Type Aliases", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md68", null ],
      [ "Build Options", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md70", [
        [ "Enable SIMD (all platforms)", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md71", null ],
        [ "Platform-specific SIMD", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md72", null ]
      ] ],
      [ "Performance Tips", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md74", null ],
      [ "Common Patterns", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md76", [
        [ "Transform Point by Matrix", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md77", null ],
        [ "Transform Vector by Quaternion", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md78", null ],
        [ "Build MVP Matrix (Graphics)", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md79", null ],
        [ "Sensor Fusion (IMU)", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md80", null ],
        [ "Forward Kinematics", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md81", null ]
      ] ],
      [ "Quick Reference for SquareMat (hosted)", "md__2home_2runner_2work_2microLA_2microLA_2QUICK__REFERENCE.html#autotoc_md83", null ]
    ] ],
    [ "Linear Algebra Library Documentation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html", [
      [ "Features", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md86", null ],
      [ "Including the Library", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md87", [
        [ "Option 1: All-in-One Include", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md88", null ],
        [ "Option 2: Modular Includes (Recommended for Faster Compilation)", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md89", null ],
        [ "Header Organization", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md90", null ]
      ] ],
      [ "Table of Contents", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md91", null ],
      [ "Constants Namespace", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md93", [
        [ "Usage", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md94", null ],
        [ "Available Constants", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md95", null ],
        [ "Features", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md96", null ]
      ] ],
      [ "Vec Class", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md98", [
        [ "Description", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md99", null ],
        [ "Query Methods", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md100", null ],
        [ "Construction", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md101", null ],
        [ "Component Access", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md102", null ],
        [ "Arithmetic Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md103", null ],
        [ "Vector Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md104", null ],
        [ "Advanced Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md105", null ],
        [ "Utility Functions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md106", null ]
      ] ],
      [ "VectorView Class", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md108", [
        [ "Description", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md109", null ],
        [ "Construction", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md110", null ],
        [ "Element Access", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md111", null ],
        [ "Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md112", null ],
        [ "Query Methods", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md113", null ],
        [ "Safety", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md114", null ]
      ] ],
      [ "Mat Class", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md116", [
        [ "Description", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md117", null ],
        [ "Query Methods", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md118", null ],
        [ "Construction", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md119", null ],
        [ "Element Access", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md120", null ],
        [ "Arithmetic Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md121", null ],
        [ "Matrix Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md122", null ],
        [ "Utility Functions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md123", null ]
      ] ],
      [ "SquareMat Class", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md125", [
        [ "Additional Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md126", null ],
        [ "3D Rotation Matrices", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md127", null ],
        [ "Scale and Translation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md128", null ]
      ] ],
      [ "Quaternion Class", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md130", [
        [ "Description", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md131", null ],
        [ "Construction", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md132", null ],
        [ "Component Access", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md133", null ],
        [ "Arithmetic Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md134", null ],
        [ "Quaternion Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md135", null ],
        [ "Rotating Vectors", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md136", null ],
        [ "Euler Angle Conversions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md137", null ],
        [ "Interpolation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md138", null ],
        [ "Comparison", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md139", null ]
      ] ],
      [ "Version API", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md141", [
        [ "Description", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md142", null ],
        [ "Version Information", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md143", null ],
        [ "Version Macros", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md144", null ],
        [ "Version Struct", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md145", null ]
      ] ],
      [ "SIMD Optimizations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md147", [
        [ "ARM NEON Optimizations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md148", [
          [ "Enabling NEON", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md149", null ],
          [ "NEON-Optimized Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md150", null ]
        ] ],
        [ "CMSIS-DSP Optimizations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md151", [
          [ "Enabling CMSIS", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md152", null ],
          [ "CMSIS-Optimized Operations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md153", null ]
        ] ],
        [ "Performance Notes", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md154", null ],
        [ "Namespace Usage", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md155", null ]
      ] ],
      [ "Mathematical Utilities", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md157", [
        [ "Constants", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md158", null ],
        [ "Angle Utilities", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md159", null ],
        [ "Clamping Utilities", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md160", null ]
      ] ],
      [ "Common Patterns", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md162", [
        [ "3D Rotation Pipeline", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md163", null ],
        [ "Accelerometer Angle Calculation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md164", null ],
        [ "Transformation Chain", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md165", null ],
        [ "Linear Interpolation Animation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md166", null ],
        [ "Working with POD Types", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md167", null ]
      ] ],
      [ "Type Aliases", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md169", null ],
      [ "Build Requirements", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md170", null ],
      [ "Version", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md171", null ],
      [ "License", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md172", null ],
      [ "Embedded-safe APIs", "md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md174", null ]
    ] ],
    [ "MicroLA Cookbook", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html", [
      [ "Table of Contents", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md176", null ],
      [ "Embedded C++20 Checklist", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md178", null ],
      [ "IMU Sensor Fusion", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md180", null ],
      [ "Planar Robot Kinematics", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md182", null ],
      [ "Kalman Filtering", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md184", null ],
      [ "Extended Kalman Filtering", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md186", [
        [ "Example 1: Constant Turn Rate and Velocity (CTRV) Model", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md187", null ],
        [ "Example 2: Range-Bearing Tracking (Radar/Sonar)", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md188", null ],
        [ "Example 3: Attitude Estimation with Quaternions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md189", null ],
        [ "EKF Best Practices", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md190", null ]
      ] ],
      [ "4x4 Transform Assembly", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md191", null ],
      [ "Collision Detection", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md193", null ],
      [ "Interpolation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md195", null ],
      [ "Allocation-Sensitive Matrix Diagnostics", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md197", null ],
      [ "Additional Resources", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md199", null ],
      [ "Contributing Recipes", "md__2home_2runner_2work_2microLA_2microLA_2docs_2COOKBOOK.html#autotoc_md200", null ]
    ] ],
    [ "C++ Standard Features", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Cpp__Standard__Optimizations.html", [
      [ "C++20 Baseline", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Cpp__Standard__Optimizations.html#autotoc_md203", null ],
      [ "Compile-Time Rotations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Cpp__Standard__Optimizations.html#autotoc_md204", null ],
      [ "Feature Macros", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Cpp__Standard__Optimizations.html#autotoc_md205", null ],
      [ "Views And Future Features", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Cpp__Standard__Optimizations.html#autotoc_md206", null ],
      [ "Verification", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Cpp__Standard__Optimizations.html#autotoc_md207", null ]
    ] ],
    [ "MicroLA Reconstruction Design", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html", [
      [ "1. Purpose and interpretation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md209", [
        [ "Contents", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md210", null ],
        [ "1.1 Intended users", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md211", null ],
        [ "1.2 Goals and non-goals", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md212", null ],
        [ "1.3 Minimal compatibility check", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md213", null ]
      ] ],
      [ "2. System architecture", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md214", [
        [ "2.1 Required module boundaries", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md215", null ],
        [ "2.2 Dependency direction", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md216", null ],
        [ "2.3 Ownership and concurrency", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md217", null ]
      ] ],
      [ "3. Mathematical and representation conventions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md218", [
        [ "3.1 Scalars and dimensions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md219", null ],
        [ "3.2 Coordinates and composition", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md220", null ],
        [ "3.3 Units", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md221", null ],
        [ "3.4 Memory and ABI", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md222", null ]
      ] ],
      [ "4. Core mathematics and view contracts", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md223", [
        [ "4.1 Owning vectors", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md224", [
          [ "Construction and access", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md225", null ],
          [ "Arithmetic and comparison", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md226", null ],
          [ "Division, norm, and degeneracy", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md227", null ],
          [ "Geometric and component helpers", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md228", null ]
        ] ],
        [ "4.2 Owning matrices", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md229", [
          [ "Construction and access", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md230", null ],
          [ "Arithmetic and norms", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md231", null ],
          [ "Rotation constructors", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md232", null ]
        ] ],
        [ "4.3 Inversion, decompositions, and eigenvalues", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md233", [
          [ "Determinant and inverse", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md234", null ],
          [ "Hosted factorization APIs", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md235", null ],
          [ "QR eigenvalues and allocation boundary", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md236", null ]
        ] ],
        [ "4.4 Quaternions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md237", null ],
        [ "4.5 Borrowed matrix views", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md238", null ],
        [ "4.6 Borrowed vector views", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md239", null ],
        [ "4.7 Geometry", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md240", [
          [ "Rays and planes", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md241", null ],
          [ "Axis-aligned boxes", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md242", null ],
          [ "Spheres", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md243", null ],
          [ "Triangles", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md244", null ],
          [ "Free intersection functions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md245", null ],
          [ "Frusta", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md246", null ]
        ] ]
      ] ],
      [ "5. Generic state estimation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md247", [
        [ "5.1 Shared dimensions and state", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md248", null ],
        [ "5.2 Linear filter", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md249", null ],
        [ "5.3 Extended Kalman filter", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md250", null ],
        [ "5.4 Resource and failure policy", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md251", null ]
      ] ],
      [ "6. Sensor-fusion data model and configuration", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md252", [
        [ "6.1 Public enumerations", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md253", null ],
        [ "6.2 Samples, calibration, and results", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md254", null ],
        [ "6.3 Orientation policy defaults", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md255", null ],
        [ "6.4 Relative policy defaults", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md256", null ]
      ] ],
      [ "7. Per-entity orientation state machine", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md257", [
        [ "7.1 Public surface", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md258", null ],
        [ "7.2 Timing and transactional rejection", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md259", null ],
        [ "7.3 Measurement gates and initialization", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md260", null ],
        [ "7.4 Magnetic acceptance and learning", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md261", null ],
        [ "7.5 Accelerometer-only backend", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md262", null ],
        [ "7.6 Mahony-style backend", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md263", null ],
        [ "7.7 Multiplicative EKF backend", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md264", null ],
        [ "7.8 Drift, confidence, and validity", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md265", null ]
      ] ],
      [ "8. Relative-angle estimator", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md266", [
        [ "8.1 API and ownership", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md267", null ],
        [ "8.2 Alignment and reference transform", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md268", null ],
        [ "8.3 Frame and hinge checks", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md269", null ],
        [ "8.4 Scalar extraction", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md270", null ],
        [ "8.5 Relative diagnostics and publication", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md271", null ]
      ] ],
      [ "9. Numerical utility and platform contracts", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md272", [
        [ "9.1 Constants and precision selection", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md273", null ],
        [ "9.2 Stable numerical functions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md274", null ],
        [ "9.3 Guarded scalar math", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md275", null ],
        [ "9.4 Opt-in fast math", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md276", null ],
        [ "9.5 Compiler gates, alignment, and allocation policy", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md277", null ],
        [ "9.6 SIMD buffer primitives", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md278", null ],
        [ "9.7 Resource inspection and version", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md279", null ]
      ] ],
      [ "10. Packaging and build integration", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md280", [
        [ "10.1 CMake interface", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md281", null ],
        [ "10.2 Zephyr and package managers", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md282", null ],
        [ "10.3 Licensing and generated documentation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md283", null ]
      ] ],
      [ "11. Verification and acceptance", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md284", [
        [ "11.1 Build matrix", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md285", null ],
        [ "11.2 Numerical test methodology", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md286", null ],
        [ "11.3 Filter and fusion acceptance cases", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md287", null ],
        [ "11.4 Tooling and reproducibility", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md288", null ],
        [ "11.5 Performance and resource acceptance", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md289", null ]
      ] ],
      [ "12. Implementation sequence", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md290", null ],
      [ "13. Reconstruction smoke program", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md291", null ],
      [ "14. Evidence and maintenance", "md__2home_2runner_2work_2microLA_2microLA_2docs_2Design.html#autotoc_md292", null ]
    ] ],
    [ "MicroLA Release Contract", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html", [
      [ "Language and Configuration", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#autotoc_md302", null ],
      [ "1.x API and Compatibility", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#autotoc_md303", null ],
      [ "1.0.0-rc.1 Qualification Gates", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#autotoc_md304", null ],
      [ "Package Consumers", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#autotoc_md305", null ],
      [ "Ownership, Timing, and ISR Use", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#autotoc_md306", null ],
      [ "Validation Scope", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#autotoc_md307", null ],
      [ "Resource and Backend Selection", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#autotoc_md308", null ],
      [ "SIMD Scope", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#autotoc_md309", null ],
      [ "Release Evidence", "md__2home_2runner_2work_2microLA_2microLA_2docs_2RELEASE__CONTRACT.html#autotoc_md310", null ]
    ] ],
    [ "Sensor Fusion and Relative Angle Estimation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html", [
      [ "Overview", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md312", null ],
      [ "Main Types", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md313", null ],
      [ "Units Policy", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md314", null ],
      [ "Maintained Example", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md315", null ],
      [ "Compile-Checked Orientation Smoke Test", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md316", null ],
      [ "Backend Choices", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md317", [
        [ "Measurement-only recovery", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md318", null ]
      ] ],
      [ "Scalar Outputs", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md319", null ],
      [ "Observability Model", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md320", null ],
      [ "High-Dynamics Configs", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md321", [
        [ "<span class=\"tt\">held_orientation_confidence</span>", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md322", null ],
        [ "<span class=\"tt\">timestamp_needs_reset()</span>", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md323", null ]
      ] ],
      [ "Compile-Time Policy Model", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md324", null ],
      [ "Tuning Knobs", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md325", [
        [ "Timing and freshness", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md326", null ],
        [ "Validity gates", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md327", null ],
        [ "Mahony backend gains", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md328", null ],
        [ "MEKF backend noise model", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md329", null ],
        [ "Frame conventions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md330", null ],
        [ "Relative-output policy", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md331", null ]
      ] ],
      [ "Runtime Calibration", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md332", null ],
      [ "Typical Usage", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md333", null ],
      [ "Filtering Strategies for Improved Performance", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md334", [
        [ "Built-In Filtering", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md335", null ],
        [ "Pre-Filtering Raw Sensor Data", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md336", null ],
        [ "Application-Specific Strategies", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md337", null ],
        [ "Filtering Trade-Offs", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md338", null ],
        [ "Post-Filtering Orientation Output", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md339", null ],
        [ "Recommended Starting Point", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md340", null ]
      ] ],
      [ "Known Limitations and Failure Modes", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md341", [
        [ "Fundamental Assumptions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md342", null ],
        [ "Freefall and Zero-G Environments", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md343", null ],
        [ "High-G Impacts and Extreme Acceleration", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md344", null ],
        [ "Running and Rhythmic Motion", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md345", null ],
        [ "High Angular Rates", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md346", null ],
        [ "Magnetometer Disturbances", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md347", null ],
        [ "Summary Table", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md348", null ],
        [ "Design Response", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md349", null ]
      ] ],
      [ "Current Scope Notes", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SENSOR__FUSION.html#autotoc_md350", null ]
    ] ],
    [ "SIMD Optimization Guide", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SIMD__Optimizations.html", [
      [ "Implemented Paths", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SIMD__Optimizations.html#autotoc_md352", null ],
      [ "Configuration", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SIMD__Optimizations.html#autotoc_md353", null ],
      [ "Memory And Alignment", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SIMD__Optimizations.html#autotoc_md354", null ],
      [ "Reproducible Benchmarks", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SIMD__Optimizations.html#autotoc_md355", null ],
      [ "Accuracy And Target Validation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SIMD__Optimizations.html#autotoc_md356", null ],
      [ "References", "md__2home_2runner_2work_2microLA_2microLA_2docs_2SIMD__Optimizations.html#autotoc_md357", null ]
    ] ],
    [ "MicroLA Troubleshooting Guide", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html", [
      [ "Table of Contents", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md359", null ],
      [ "Compilation Issues", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md361", [
        [ "Error: \"no member named 'MICROLA_CONSTEXPR' in namespace 'microla'\"", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md362", null ],
        [ "Error: \"cannot convert 'microla::Vec&lt;float, 3&gt;' to 'float*'\"", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md364", null ],
        [ "Error: \"call to constexpr function is not a constant expression\"", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md366", null ],
        [ "Warning: \"unused variable\" for temporaries", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md368", null ],
        [ "Error: \"no matching function for call to 'Mat&lt;float, 4, 4&gt;::Mat(int)'\"", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md370", null ],
        [ "Compilation time too long (&gt;60 seconds)", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md372", null ]
      ] ],
      [ "Linker Errors", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md374", [
        [ "Error: \"undefined reference to 'microla::version()'\"", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md375", null ],
        [ "Error: \"multiple definition of 'microla::constants::pi'\"", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md377", null ],
        [ "Error: \"undefined reference to '__aeabi_uldivmod'\" (ARM Cortex-M)", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md379", null ]
      ] ],
      [ "Runtime Problems", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md381", [
        [ "Segmentation fault / Access violation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md382", null ],
        [ "NaN (Not-a-Number) propagation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md384", null ],
        [ "Incorrect rotation results", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md386", null ],
        [ "Matrix inversion fails", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md388", null ]
      ] ],
      [ "Performance Issues", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md390", [
        [ "Operations slower than expected", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md391", null ],
        [ "High memory usage", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md393", null ]
      ] ],
      [ "SIMD/Platform-Specific Issues", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md395", [
        [ "NEON not detected on ARM", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md396", null ],
        [ "SIMD results differ from scalar", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md398", null ],
        [ "Illegal instruction / SIGILL on ARM Cortex-M", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md400", null ]
      ] ],
      [ "Build System Integration", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md402", [
        [ "CMake: \"Target 'microla' not found\"", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md403", null ],
        [ "Zephyr: \"module 'microla' not found\"", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md405", null ],
        [ "PlatformIO / Arduino integration", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md407", null ]
      ] ],
      [ "Debugging Techniques", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md409", [
        [ "Enable assertions", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md410", null ],
        [ "Print matrix contents", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md412", null ],
        [ "Sanitizer instrumentation", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md414", null ],
        [ "GDB debugging", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md416", null ]
      ] ],
      [ "Common Error Messages", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md418", null ],
      [ "Getting Help", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md420", [
        [ "Bug Report Template", "md__2home_2runner_2work_2microLA_2microLA_2docs_2TROUBLESHOOTING.html#autotoc_md421", null ]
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
"classmicrola_1_1Mat.html#aa2c8ad85da9fb20a747e686ab1d64842",
"classmicrola_1_1Vec.html#a1d54b6d227c704fae6244da7bbff40a1",
"classmicrola_1_1fusion_1_1RelativeAngleEstimator.html#a887a71db7b241308e8752633ee2a5cc7",
"md__2home_2runner_2work_2microLA_2microLA_2docs_2API__Documentation.html#autotoc_md143",
"namespacemembers_enum.html",
"namespacemicrola_1_1memory__info.html#a6803d9829af832e81bcf9859a3a31eb5",
"structmicrola_1_1fusion_1_1OrientationConfigBase.html#a11f962d7581d37a71a07845adb6d6e98",
"structmicrola_1_1geometry_1_1AABB.html#a197a47e2e66c496c40609c99e4010b78"
];

var SYNCONMSG = 'click to disable panel synchronization';
var SYNCOFFMSG = 'click to enable panel synchronization';
var LISTOFALLMEMBERS = 'List of all members';