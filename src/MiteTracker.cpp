#include "mite/MiteTracker.hpp"
#include "mite/MiteTrack.hpp"

#include <opencv2/imgproc.hpp>
#include <stdexcept>

namespace mite
{
    MiteTracker::MiteTracker(const cv::Mat &reference_image, cv::Point point)
        : MiteTracker(reference_image, std::vector<cv::Point>{point})
    {
    }

    MiteTracker::MiteTracker(const cv::Mat &reference_image, const std::vector<cv::Point> &points)
        : sensor_size_(reference_image.size())
    {
        if (reference_image.empty() || reference_image.type() != CV_8UC1)
        {
            throw std::invalid_argument("MITE needs a nonempty 8-bit grayscale reference image");
        }
        if (points.empty() || points.size() > kMaxTracks)
        {
            throw std::invalid_argument("MITE needs 1 to 16 points");
        }
        for (const auto &point : points)
        {
            if (point.x < 0 || point.y < 0 || point.x >= sensor_size_.width || point.y >= sensor_size_.height)
            {
                throw std::invalid_argument("Every point must be inside the reference image");
            }
        }

        // Replicate before differentiating, including at the sensor edge. The extra
        // pixel supplies Sobel context for patches that cross the image boundary.
        constexpr int padding = kPatchRadius + 1;
        cv::Mat padded, gradient_x, gradient_y;
        cv::copyMakeBorder(reference_image, padded, padding, padding, padding, padding, cv::BORDER_REPLICATE);

        cv::Sobel(padded, gradient_x, CV_64F, 1, 0, 3);
        cv::Sobel(padded, gradient_y, CV_64F, 0, 1, 3);

        tracks_.reserve(points.size());
        for (const auto &point : points)
        {
            const cv::Rect patch(point.x + 1, point.y + 1, kPatchSize, kPatchSize);
            tracks_.push_back(std::make_unique<MiteTrack>(padded(patch), gradient_x(patch), gradient_y(patch),
                                                          point, sensor_size_));
        }
    }

    MiteTracker::~MiteTracker() = default;

    std::uint64_t MiteTracker::addEvent(const Event &event)
    {
        std::uint64_t updated = 0;
        for (std::size_t i = 0; i < tracks_.size(); ++i)
        {
            if (tracks_[i]->addEvent(event))
            {
                updated |= std::uint64_t{1} << i;
            }
        }
        return updated;
    }

    std::size_t MiteTracker::size() const
    {
        return tracks_.size();
    }

    const TrackState &MiteTracker::state(std::size_t track_id) const
    {
        return tracks_.at(track_id)->state();
    }
} // namespace mite
