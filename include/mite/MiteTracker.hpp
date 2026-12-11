#pragma once

#include "mite/Types.hpp"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace mite
{
    class MiteTrack;

    // Independent rigid MITE tracks sharing one event stream. All settings are fixed.
    class MiteTracker
    {
    public:
        static constexpr int kPatchSize = 51;
        static constexpr int kPatchRadius = 25;
        static constexpr std::size_t kMaxTracks = 16;

        // The reference is an 8-bit grayscale image in event sensor coordinates.
        // Centers stay inside the image; missing patch pixels replicate its edge.
        MiteTracker(const cv::Mat &reference_image, cv::Point point);
        MiteTracker(const cv::Mat &reference_image, const std::vector<cv::Point> &points);
        ~MiteTracker();

        MiteTracker(const MiteTracker &) = delete;
        MiteTracker &operator=(const MiteTracker &) = delete;

        // Bit i is set when track i fills its initial buffer or changes pose.
        // Requires validated events: in-bounds coordinates, polarity -1 or +1,
        // and nonnegative, nondecreasing timestamps in microseconds.
        // EventReader supplies events satisfying these requirements.
        std::uint64_t addEvent(const Event &event);
        std::size_t size() const;
        const TrackState &state(std::size_t track_id = 0) const;

    private:
        cv::Size sensor_size_;
        std::vector<std::unique_ptr<MiteTrack>> tracks_;
    };
} // namespace mite
