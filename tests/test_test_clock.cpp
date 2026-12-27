// A fixed-step test run takes the same steps in every frame, however long the program had been open: one step a frame at 60, one in two at 120, two at 30.
//   cl /std:c++20 /EHsc /O2 /I src test_test_clock.cpp
#include "../src/game/xlioncore_test_clock.h"
#include <cstdio>

namespace xlioncore::test_clock { double TestClockSeconds() noexcept { return 0; } double TestClockTick() noexcept { return 0; } }      // (the library's: not asked here)

int main()
{
    using namespace std::chrono; int nBad = 0; const float Step = 1.0f / 60.0f;
    for (const int Fps : { 30, 60, 120, 240 })
    {
        int nUneven = 0, nPlain = 0; const double F = 1.0 / Fps;
        for (int Start = 0; Start < 400; ++Start)
        {
            double T = 0; for (int i = 0; i < Start; ++i) T += F;
            const auto At = [](double S) { return steady_clock::time_point{} + duration_cast<steady_clock::duration>(duration<double>(1000.0 + S)); };
            float A = 0, B = 0; auto Was = At(T);
            for (int i = 1; i <= 600; ++i)
            {
                T += F; const auto Now = At(T); int n = 0, m = 0;
                A += xlioncore::test_clock::SecondsBetween(Was, Now, F); while (A >= Step) { A -= Step; ++n; }
                B += duration<float>(Now - Was).count(); while (B >= Step) { B -= Step; ++m; }
                const int Due = Fps <= 60 ? 60 / Fps : (i % (Fps / 60) == 0); nUneven += n != Due; nPlain += m != Due; Was = Now;
            }
        }
        std::printf("%d a second: frames with another count of steps than due: %d of 240000 (%d by the clock's own nanoseconds)\n", Fps, nUneven, nPlain); nBad += nUneven != 0;
    }
    const auto T0 = steady_clock::time_point{} + seconds(5); if (xlioncore::test_clock::SecondsBetween(T0, T0 + milliseconds(30), 1.0 / 60) != 0.03f) { ++nBad; std::printf("FAIL a hitch keeps its own length\n"); }
    if (xlioncore::test_clock::SecondsBetween(T0, T0 + milliseconds(17), 0) != 0.017f) { ++nBad; std::printf("FAIL the wall's clock is left as it is\n"); }
    std::printf("test_clock: %s\n", nBad ? "FAILED" : "all passed"); return nBad;
}
