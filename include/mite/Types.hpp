#pragma once

#include <cstdint>
#include <opencv2/core.hpp>

namespace mite
{
    // Sensor coordinates, timestamp in microseconds, polarity -1 or +1.
    struct Event
    {
        int x{0};
        int y{0};
        std::int64_t timestamp{0};
        int polarity{1};
    };

    struct TrackState
    {
        cv::Point position;
        std::int64_t timestamp{0};
        double rotation_degrees{0.0};
    };
} // namespace mite
