# Sample Zephyr Project Configuration for MicroLA

This directory contains Zephyr RTOS integration files for MicroLA.

## Files

- **module.yml**: Zephyr module metadata
- **CMakeLists.txt**: Zephyr-specific build configuration
- **Kconfig**: Configuration options for MicroLA

## Using MicroLA in Zephyr

### 1. Add as a Zephyr Module

In your application's `west.yml`:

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

Then run:

```bash
west update
```

### 2. Enable in prj.conf

```conf
# Enable MicroLA
CONFIG_MICROUTIL=y
CONFIG_MICROUTIL_ETL=n
CONFIG_MICROUTIL_MDSPAN=n
CONFIG_MICROLA=y

# Optional: Enable ARM NEON optimizations (Cortex-A/ARM64 only)
# CONFIG_MICROLA_NEON=y

# Optional: Enable CMSIS-DSP optimizations (Cortex-M only)
# CONFIG_MICROLA_CMSIS=y
# CONFIG_CMSIS_DSP=y

# Optional: Enable ARM MVE (Helium) optimizations (Cortex-M55/M85)
# CONFIG_MICROLA_MVE=y
```

### 3. Use in Your Application

Enable C++20 and a full C++ standard library in `prj.conf`. The example
uses floating-point formatting, which also needs the corresponding printk
formatting support.

```conf
CONFIG_CPP=y
CONFIG_STD_CPP20=y
CONFIG_REQUIRES_FULL_LIBCPP=y
CONFIG_CBPRINTF_FP_SUPPORT=y
```

See the [example application](#example-application) for the build and source files.

## Configuration Options

### CONFIG_MICROLA

Enable the MicroLA library. This adds the include path and makes the library available to your application.

### CONFIG_MICROLA_NEON

Enable ARM NEON SIMD optimizations. Requires:
- ARM Cortex-A processor or ARM64/AArch64
- Zephyr toolchain and board settings that enable NEON

Selected float vector, matrix and quaternion operations use NEON intrinsics.

### CONFIG_MICROLA_CMSIS

Enable CMSIS-DSP hardware acceleration. Requires:
- ARM Cortex-M processor
- CONFIG_CMSIS_DSP=y

Selected float operations dispatch to CMSIS-DSP. Enable the CMSIS-DSP components used by the application.

### CONFIG_MICROLA_MVE

Enable ARM MVE (Helium) optimizations. Requires:
- Zephyr `CONFIG_ARMV8_1_M_MVEI` support on the selected target (e.g. a
  Helium-equipped Cortex-M55 or M85). Cortex-M33 does not provide MVE.

Zephyr supplies the architecture flags; the module adds the MVE feature definitions.

When enabled, MicroLA can compile MVE-specific paths where available. (MVE kernels are currently reserved for future optimization work.)

### CONFIG_MICROLA_DEBUG

Enable debug assertions and bounds checking. Adds runtime checks for development and testing. Disable for production builds.

## Example Application

```cmake
# CMakeLists.txt
cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(microla_demo)

target_sources(app PRIVATE src/main.cpp)
target_link_libraries(app PUBLIC microla)
```

```c++
// src/main.cpp
#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <microla/microla.hpp>
#include <microla/quaternion.hpp>
#include <microla/version.hpp>

using namespace microla;

int main(void)
{
    printk("MicroLA %s Demo\n", get_version_string());

    // Vector operations
    Vec<float, 3> a(1.0F, 0.0F, 0.0F);
    Vec<float, 3> b(0.0F, 1.0F, 0.0F);
    Vec<float, 3> c = a.cross(b);

    printk("Cross product: (%f, %f, %f)\n", c[0], c[1], c[2]);

    // Quaternion rotation
    Quaternion<float> q(Vec<float, 3>(0, 0, 1), 1.57F);
    Vec<float, 3> rotated = q.rotate(a);

    printk("Rotated: (%f, %f, %f)\n", rotated[0], rotated[1], rotated[2]);
    return 0;
}
```

## Performance on Zephyr

MicroLA is optimized for embedded systems:
- Core vector, matrix, and quaternion arithmetic avoid dynamic allocation
- Standard-layout, trivially copyable core types compatible with Zephyr integration
- Optional CMSIS-DSP acceleration on ARM
- Minimal flash/RAM footprint

Measure linked image size and stack use with the target configuration.
The [resource probes](../PERFORMANCE.md#compile-only-target-resources)
provide compile-only estimates.
