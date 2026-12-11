#pragma once

#include "mite/MiteTracker.hpp"

#include <array>
#include <map>
#include <memory>

namespace mite
{
    class MiteTrack
    {
    public:
        MiteTrack(const cv::Mat &patch, const cv::Mat &gradient_x, const cv::Mat &gradient_y, cv::Point point,
                  cv::Size sensor_size);
        bool addEvent(const Event &event);
        const TrackState &state() const;

    private:
        static constexpr int kSize = MiteTracker::kPatchSize;
        static constexpr float kHalfSize = kSize / 2.0F;
        static constexpr int kRadius = MiteTracker::kPatchRadius;
        static constexpr int kRadiusSqr = kRadius * kRadius;
        static constexpr int kPixels = kSize * kSize;
        static constexpr int kGradientBins = 8 * 8;
        static constexpr int kCandidates = 11;
        static constexpr std::size_t kBufferCapacity = 191;
        using Labels = std::array<unsigned char, kPixels>;

        struct GradientReference
        {
            Labels labels{};
            std::array<int, kGradientBins> gradients{};
            double gradient_sum{0};
        };

        struct Histogram
        {
            std::array<int, kGradientBins> gradients{};
            std::array<int, 3 * kGradientBins> joint{};
            std::array<int, 3> events{};
            std::array<unsigned short, kPixels> positive{}, negative{};
            std::array<unsigned char, kPixels> status{};
            double gradient_sum{0}, joint_sum{0}, event_sum{0};
        };

        static unsigned char gradientLabel(double x, double y);
        static int referenceIndex(std::size_t candidate);
        static cv::Point shift(std::size_t candidate);
        bool validCenter(cv::Point point) const;
        void buildGradientHistogram(GradientReference &reference) const;
        const GradientReference &rotatedReference(int angle);
        void prepareGradients();
        void rebuildHistograms(std::uint16_t candidates = (1U << kCandidates) - 1);
        void translateHistograms(cv::Point movement);
        void updateEvent(const Event &event, int delta, std::uint16_t candidates = (1U << kCandidates) - 1);
        void adjustCount(int &count, int delta, double &sum) const;
        double score(std::size_t candidate) const;

        cv::Size sensor_size_;
        TrackState state_;
        cv::Mat reference_patch_;
        std::array<GradientReference, 3> references_{};
        std::map<int, GradientReference> rotation_cache_;
        // Allocate once; translations reassign handles instead of copying histogram arrays.
        std::array<std::unique_ptr<Histogram>, kCandidates> histograms_{};
        std::array<bool, kPixels> in_radius_{};
        std::array<double, kPixels + 1> count_log_count_{};
        std::array<Event, kBufferCapacity> buffer_{};
        std::size_t head_{0}, buffered_{0};
        int scoring_pixels_{0};
        bool initialized_{false};
    };
} // namespace mite
