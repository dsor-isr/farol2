# MovingAverageFilter

See the [README](../README.md) and
[header](../include/farol2_utils/filters/moving_average_filter.hpp).

`configure(std::size_t window_samples, ...)` selects an arithmetic average over
at most that many samples. Use an explicitly typed sample count to distinguish
it from `configure(double window_seconds, ...)`, which selects a duration-weighted
average over the most recent time window. The oldest sample's weight is trimmed
when only part of its interval remains inside the window.

Both overloads accept `wrap_angle=false`, `use_fixed_Ts=false`, `Ts=0.0`.
Sample count must be at least one; duration and any enabled fixed Ts must be
positive. `step(x, dt)` takes seconds. In sample-count mode the interval does not
weight samples, and `step(x)` is allowed without fixed Ts. Time-window mode needs
runtime positive dt or configured fixed Ts; `step(x)` alone requires fixed mode.

Angle mode unwraps each input against the preceding sample before averaging,
then returns `y()` wrapped to [0, 2π). Inputs must be radians. This assumes
successive changes smaller than a half-turn; it does not infer extra rotations.

Before the window fills, only available samples contribute. `reset(y0)` clears
history and temporarily reports y0, but does not insert a synthetic sample; the
next sample starts a new average. `configure` also resets. Stepping before
configuration throws. The caller must provide finite inputs and intervals.

```cpp
#include <farol2_utils/filters/moving_average_filter.hpp>
farol2_utils::MovingAverageFilter average;
average.configure(std::size_t{20});
average.step(sample);
const double filtered = average.y();
```

A rectangular sample window introduces approximately `(N-1)/2` samples of delay
for uniformly sampled signals. A larger window smooths more and responds later;
account for that delay when using it before a controller or estimator.
