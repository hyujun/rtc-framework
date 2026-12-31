/* Force-included into every translation unit by rtc_deps.cmake.
 *
 * Eigen aligns its fixed-size types to the vector width the compiler was told
 * to use, so an object crossing between two units compiled for different widths
 * is laid out differently on each side. That compiles, links, and fails at run
 * time. Each unit therefore defines the same absolute symbol with its width as
 * the value: the linker accepts any number of equal definitions and reports
 * "multiple definition of `rtc_eigen_abi_align'" for two different ones --
 * including a target that overrides the options on its own. Hidden, so it
 * covers one executable or shared library; between shared libraries the
 * variant in the dependencies' SONAME does this job.
 */
#if defined(__linux__)
#if defined(__AVX512F__)
__asm__(".globl rtc_eigen_abi_align\n.hidden rtc_eigen_abi_align\n.set rtc_eigen_abi_align, 64\n");
#elif defined(__AVX__)
__asm__(".globl rtc_eigen_abi_align\n.hidden rtc_eigen_abi_align\n.set rtc_eigen_abi_align, 32\n");
#else
__asm__(".globl rtc_eigen_abi_align\n.hidden rtc_eigen_abi_align\n.set rtc_eigen_abi_align, 16\n");
#endif
#endif
