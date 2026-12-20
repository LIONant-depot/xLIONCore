#pragma once
// The test clock (2026-12-21): a test run's time, independent of the wall clock. XLION_FIXED_STEP=1 with XLION_MAX_FPS=<n>: every frame moves the
// game, the animation's own clocks and the motion trace by exactly 1/n s (XLION_UNEVEN_FRAMES=1: the same hitch pattern as the capped run - every
// 10th frame 30 ms, every 7th 4 ms), and nothing sleeps: a scripted course gives the same trace run after run, as fast as the machine steps it.
// Unset: Now() is the steady clock, as before. (Same-build replicates of one course gave 5, 17 and 16 pops at a wall-clock 60 fps cap.)
#include <chrono>
#include <cstdint>
#include <cstdlib>

#if !defined(XLIONCORE_API)
    #if defined(XLIONCORE_BUILD_SHARED)
        #if defined(XLIONCORE_EXPORTS)
            #define XLIONCORE_API __declspec(dllexport)
        #else
            #define XLIONCORE_API __declspec(dllimport)
        #endif
    #else
        #define XLIONCORE_API
    #endif
#endif

namespace xlioncore::test_clock
{
    inline double FrameDt() noexcept           // (0: not a fixed-step run)
    {
#if defined(_MSC_VER)
    #pragma warning(push)
    #pragma warning(disable: 4996)
#endif
        static const double s = []
        {
            const char* pF = std::getenv("XLION_FIXED_STEP"); const char* pM = std::getenv("XLION_MAX_FPS");
            const double f = pM ? std::atof(pM) : 0.0;
            return (pF && *pF == '1' && f > 0) ? 1.0 / f : 0.0;
        }();
#if defined(_MSC_VER)
    #pragma warning(pop)
#endif
        return s;
    }
    inline bool Uneven() noexcept
    {
#if defined(_MSC_VER)
    #pragma warning(push)
    #pragma warning(disable: 4996)
#endif
        static const bool s = [] { const char* e = std::getenv("XLION_UNEVEN_FRAMES"); return e && *e == '1'; }();
#if defined(_MSC_VER)
    #pragma warning(pop)
#endif
        return s;
    }
    // (one clock for the process: kept in memory named after the process (xlioncore_editor.cpp), because LIONCore itself is loaded once per
    // open Level (LC000001.dll...) and any static here or there is one copy per module - 2026-12-21's first fixed-step runs froze on that)
    XLIONCORE_API double TestClockSeconds() noexcept;          // the virtual time, s since the first tick
    XLIONCORE_API double TestClockTick() noexcept;             // once a frame: moves it by one frame's dt (that dt; 0: not a fixed-step run)

    // now, for anything that times a frame: the virtual time in a fixed-step run, the steady clock otherwise
    inline std::chrono::steady_clock::time_point Now() noexcept
    {
        if (FrameDt() <= 0) return std::chrono::steady_clock::now();
        return std::chrono::steady_clock::time_point{} + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(1000.0 + TestClockSeconds()));
    }
    inline double Tick() noexcept { return TestClockTick(); }
}
