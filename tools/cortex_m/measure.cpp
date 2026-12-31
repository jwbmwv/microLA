// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

// Bare-metal Cortex-M probe. Run a single workload on a painted process stack.
#include <microla/matrix.hpp>
#include <cstdint>

extern auto microla_target_mekf_step(float) noexcept -> float;
extern auto microla_target_mahony_step(float) noexcept -> float;
extern "C" std::uint32_t stack_bottom[], stack_top[];
extern "C" unsigned char data_start[], data_end[], data_load[], bss_start[], bss_end[];

namespace
{
using Word = std::uint32_t;
constexpr Word paint = 0xa5a5a5a5U;

void semihost(Word operation, const void* argument)
{
    register Word command asm("r0") = operation;
    register const void* parameter asm("r1") = argument;
    asm volatile("bkpt 0xab" : "+r"(command), "+r"(parameter) : : "memory");
}

void print_number(Word value)
{
    char digits[12]{};
    unsigned pos = 11;
    do
    {
        digits[--pos] = static_cast<char>('0' + value % 10);
        value /= 10;
    } while (value);
    semihost(4, digits + pos);
}

[[gnu::noinline]] auto solve_probe(float input) -> float
{
    microla::Mat<float, 3, 3> a{{4.F, 1.F, 0.F}, {1.F, 4.F, 1.F}, {0.F, 1.F, 4.F}};
    microla::CholeskySolver<float, 3> solver;
    microla::Vec<float, 3> b(input, 2.F, 3.F), x;
    if (!solver.factor(a))
        return -1.F;
    for (unsigned index = 0; index < 8; ++index)
    {
        b[0] = input + static_cast<float>(index);
        if (!solver.solve(b, x))
            return -1.F;
    }
    return (a * x - b).length_squared() < 1e-8F ? 1.F : -1.F;
}
}  // namespace

// The wrapper uses the base AAPCS (float in r0), including on FPU targets.
#ifdef __ARM_PCS_VFP
#error "Build this probe with soft or softfp argument passing"
#endif
// Enter and leave process stack without accessing the caller's main stack.
asm(".syntax unified\n.thumb\n.thumb_func\n"
    "probe_call:\n"
    "push {r4,lr}\n"
    "msr psp,r2\n"
    "movs r3,#2\n"
    "msr control,r3\nisb\n"
    "blx r1\n"
    "movs r3,#0\n"
    "msr control,r3\nisb\n"
    "pop {r4,pc}\n");
using Probe = float (*)(float);
extern "C" float probe_call(float, Probe, Word*);

static auto measure(const char* name, Probe function) -> bool
{
    volatile Word* const timer = reinterpret_cast<volatile Word*>(0xe000e010U);
    const Word count =
        (reinterpret_cast<std::uintptr_t>(stack_top) - reinterpret_cast<std::uintptr_t>(stack_bottom)) / 4;
    volatile Word* const stack = stack_bottom;
    for (Word i = 0; i < count; ++i)
        stack[i] = paint;
    timer[1] = 0xffffffU;
    timer[2] = 0;
    timer[0] = 5;
    const float result = probe_call(1.F, function, stack_top);
    const Word ticks = 0xffffffU - timer[2];
    const bool wrapped = (timer[0] & (1U << 16)) != 0;
    timer[0] = 0;
    Word untouched = 0;
    while (untouched < count && stack[untouched] == paint)
        ++untouched;
    semihost(4, name);
    semihost(4, " stack_watermark_bytes=");
    print_number((count - untouched) * 4);
#ifdef MICROLA_BOARD_PROBE
    semihost(4, " core_cycles=");
#else
    semihost(4, " simulated_ticks=");
#endif
    print_number(ticks);
    semihost(4, "\n");
    return !wrapped && ticks > 0 && untouched > 0 && result > 0.99F && result <= 1.001F;
}

extern "C" [[noreturn]] void reset()
{
#if defined(__ARM_FP) && __ARM_FP
    // Permit CP10 and CP11 before the first floating-point instruction.
    auto* const cpacr = reinterpret_cast<volatile Word*>(0xe000ed88U);
    *cpacr = *cpacr | (0xfU << 20);
    asm volatile("dsb\nisb" ::: "memory");
#endif
    auto source = data_load;
    for (auto dest = data_start; dest != data_end; ++dest)
        *dest = *source++;
    for (auto dest = bss_start; dest != bss_end; ++dest)
        *dest = 0;
    const bool ok = measure("mahony", microla_target_mahony_step) && measure("mekf", microla_target_mekf_step) &&
                    measure("cholesky_8_rhs", solve_probe);
    const Word exit_args[]{0x20026U, ok ? 0U : 1U};
    semihost(0x20, exit_args);
    for (;;)
    {
    }
}
