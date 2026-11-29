#ifndef TONTON_COMPILER_HINTS_H
#define TONTON_COMPILER_HINTS_H

// tonton builds on its own, so it carries its own copy of this hint rather than including another
// library's. Brackets a region built at a fixed optimisation level, whatever the unit's own:
//     TONTON_OPTIMIZE_BEGIN(O3) ... TONTON_OPTIMIZE_END(O3)
// O0 keeps code the optimiser would otherwise delete. O3 is a speed hint; clang has no pragma that
// raises the level, so under clang it is nothing. The branches test __clang__ first: clang defines
// __GNUC__ on Linux but not for x86_64-pc-windows-msvc, so a __GNUC__ test would give the two
// targets different code. Each compiler silently drops the other's pragma spelling.
#define TONTON_OPTIMIZE_BEGIN(level) TONTON_OPTIMIZE_BEGIN_##level
#define TONTON_OPTIMIZE_END(level) TONTON_OPTIMIZE_END_##level
#if defined(__clang__)
#define TONTON_OPTIMIZE_BEGIN_O0 _Pragma("clang optimize off")
#define TONTON_OPTIMIZE_END_O0 _Pragma("clang optimize on")
#define TONTON_OPTIMIZE_BEGIN_O3
#define TONTON_OPTIMIZE_END_O3
#elif defined(__GNUC__)
#define TONTON_OPTIMIZE_BEGIN_O0 _Pragma("GCC push_options") _Pragma("GCC optimize(\"O0\")")
#define TONTON_OPTIMIZE_END_O0 _Pragma("GCC pop_options")
#define TONTON_OPTIMIZE_BEGIN_O3 _Pragma("GCC push_options") _Pragma("GCC optimize(\"O3\")")
#define TONTON_OPTIMIZE_END_O3 _Pragma("GCC pop_options")
#else
#define TONTON_OPTIMIZE_BEGIN_O0
#define TONTON_OPTIMIZE_END_O0
#define TONTON_OPTIMIZE_BEGIN_O3
#define TONTON_OPTIMIZE_END_O3
#endif

#endif // TONTON_COMPILER_HINTS_H
