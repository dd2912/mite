# Optional planar search

`mite::PlanarTracker` accepts the same grayscale reference, integer seeds and time-ordered events as `mite::MiteTracker`. The original rigid tracker and its defaults remain available. The planar tracker is experimental. Set the options explicitly when comparing settings.

```cpp
#include "mite/PlanarTracker.hpp"

mite::PlanarOptions options;
options.interval = 382;
options.shape_step = 0.004;
options.shape_norm = 0.00025;
options.move_cost = 0;
options.reversal_cost = 0;
mite::PlanarTracker tracker(gray, points, options);
for (const auto& event : events) {
    auto changed = tracker.addEvent(event);
    if (changed & 1) {
        auto center = tracker.state(0).position;
        auto parameters = tracker.shape(0);
        // Consume the current position and shape here.
    }
}
```

Each point retains the last 191 nearby events. A sign histogram compares the latest event polarity with the reference gradient at each location. The score is mutual information in bits per pixel. Between wider searches the tracker tests the unchanged pose, eight neighboring center locations and two one-degree turns. Every `interval` local events after initialization it also evaluates simultaneous changes in all eight parameters. An interval of zero disables this step. A value of one evaluates it on every subsequent local event, at substantial computational cost.

The full set includes the unchanged pose. Three choices per parameter give 6,561 candidates at an interior location before geometric rejection. The first two parameters move the center one pixel per step. The six values in `shape()` specify rotation in degrees and integer offsets for horizontal stretch, vertical stretch, symmetric shear and two perspective coefficients. For patch offsets x and y about the original rotation center (25.5, 25.5), use

```text
a = 1 + stretch_x / 25      d = 1 + stretch_y / 25
b = shear / 25              p = perspective_x / 625
q = perspective_y / 625
u = (a*x + b*y) / (1 + p*x + q*y)
v = (b*x + d*y) / (1 + p*x + q*y)
```

Rotate the result by the accumulated angle and restore the center. Warps always start from the original patch. Singular, flipped and pole-crossing shapes and centers outside the image are rejected. The wider pass reconstructs scores from the current event history, then retains only the small neighborhood for incremental updates.

The unchanged pose has zero cost. Each changed deformation parameter pays `shape_step` plus `shape_norm` times any increase in its squared step count. A moving center pays `move_cost`. Within `reversal_window_us` microseconds of the last accepted displacement, a step against it costs `reversal_cost` times the negative part of their dot product. This is a directional smoothness prior. It does not estimate physical acceleration. Costs have the same units as the score. After costs, a change must still clear the original improvement threshold. The statistics count local events, joint searches, geometrically valid candidates, accepted shape changes and perspective steps.

An optional motion prior uses only accepted positions. Two successive exponential filters of the held center have the same time constant, `motion_time_us` in microseconds. They advance analytically on the event clock, including zero elapsed time at ties. Twice the first smoothed position minus the second estimates the current center under constant velocity. The estimate affects scoring only. It never moves the patch by itself. A proposed move pays `prediction_cost` in bits per pixel for each additional squared pixel of distance to this estimate. Reductions earn no bonus. The default cost is zero. With a long gap the estimate relaxes to the last center. This discourages jitter and bursts of implausible motion but can delay genuine sudden turns.

Build and run the deterministic checks without a display.

```sh
cmake -S . -B build -DMITE_BUILD_VIEWER=OFF -DBUILD_TESTING=ON -DCMAKE_BUILD_TYPE=Release
cmake --build build --target planar_test
ctest --test-dir build -R planar_tracker --output-on-failure
```
