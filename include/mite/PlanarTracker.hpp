#pragma once
#include "mite/MiteTracker.hpp"
#include <array>

namespace mite
{
    struct PlanarOptions
    {
        // Schedule in accepted local events. Zero disables the wide pass.
        unsigned interval{382};
        // Mutual information costs in bits per scoring pixel.
        double shape_step{0.004};
        double shape_norm{0.00025};
        double move_cost{0.0};
        double reversal_cost{0.0};
        std::int64_t reversal_window_us{2000};
        // Cost per squared pixel of extra error relative to recent motion.
        double prediction_cost{0.0};
        std::int64_t motion_time_us{3000};
    };

    struct PlanarStatistics
    {
        std::uint64_t local_events{}, searches{}, candidates{}, deformations{}, perspective_steps{};
    };

    class PlanarTrack;

    // A causal, independent planar tracker per point. Same input contract as MiteTracker.
    class PlanarTracker
    {
    public:
        PlanarTracker(const cv::Mat &image, const std::vector<cv::Point> &points,
                      PlanarOptions options = {});
        ~PlanarTracker();
        std::uint64_t addEvent(const Event &event);
        const TrackState &state(std::size_t id = 0) const;
        const PlanarStatistics &statistics(std::size_t id = 0) const;
        // Turn (degrees), stretch x/y and symmetric shear (steps of 1/25),
        // perspective x/y (steps of 1/625 per pixel), all relative to the seed.
        std::array<int, 6> shape(std::size_t id = 0) const;
    private:
        std::vector<std::unique_ptr<PlanarTrack>> tracks_;
    };
}
