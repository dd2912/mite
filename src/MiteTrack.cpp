#include "mite/MiteTrack.hpp"

#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>

namespace mite
{
    MiteTrack::MiteTrack(const cv::Mat &patch, const cv::Mat &gradient_x, const cv::Mat &gradient_y,
                         cv::Point point, cv::Size sensor_size)
        : sensor_size_(sensor_size)
    {
        state_.position = point;
        patch.convertTo(reference_patch_, CV_64F);
        for (int y = 0; y < kSize; ++y)
        {
            for (int x = 0; x < kSize; ++x)
            {
                const auto pixel = static_cast<std::size_t>(y * kSize + x);
                const int dx = x - kRadius, dy = y - kRadius;
                in_radius_[pixel] = dx * dx + dy * dy <= kRadiusSqr;
                scoring_pixels_ += in_radius_[pixel];
                references_[1].labels[pixel] =
                    gradientLabel(gradient_x.at<double>(y, x), gradient_y.at<double>(y, x));
            }
        }
        for (std::size_t i = 1; i < count_log_count_.size(); ++i)
        {
            count_log_count_[i] = static_cast<double>(i) * std::log2(static_cast<double>(i));
        }
        // Preserve the supplied Sobel context at patch borders for the initial reference.
        buildGradientHistogram(references_[1]);
        for (auto &histogram : histograms_)
        {
            histogram = std::make_unique<Histogram>();
        }
        prepareGradients();
    }

    unsigned char MiteTrack::gradientLabel(double x, double y)
    {
        // Native bins truncate before clamping; integer zero belongs to bin 3.
        const int bx = std::clamp(static_cast<int>(x) + 255, 0, 511) / 64;
        const int by = std::clamp(static_cast<int>(y) + 255, 0, 511) / 64;
        return static_cast<unsigned char>(by * 8 + bx);
    }

    int MiteTrack::referenceIndex(std::size_t candidate)
    {
        return candidate < 9 ? 1 : (candidate == 9 ? 2 : 0);
    }

    namespace
    {
        struct Offset
        {
            int x, y;
        };
        constexpr Offset kShifts[] = {{0, 0},  {-1, -1}, {0, -1}, {1, -1}, {-1, 0}, {1, 0},
                                      {-1, 1}, {0, 1},   {1, 1},  {0, 0},  {0, 0}};
    } // namespace

    cv::Point MiteTrack::shift(std::size_t candidate)
    {
        static_assert(std::size(kShifts) == kCandidates);
        return {kShifts[candidate].x, kShifts[candidate].y};
    }

    bool MiteTrack::validCenter(cv::Point point) const
    {
        return point.x >= 0 && point.y >= 0 && point.x < sensor_size_.width && point.y < sensor_size_.height;
    }

    void MiteTrack::buildGradientHistogram(GradientReference &reference) const
    {
        reference.gradients.fill(0);
        for (std::size_t pixel = 0; pixel < reference.labels.size(); ++pixel)
        {
            if (in_radius_[pixel])
            {
                ++reference.gradients[reference.labels[pixel]];
            }
        }
        reference.gradient_sum = 0;
        for (const auto count : reference.gradients)
        {
            reference.gradient_sum += count_log_count_[static_cast<std::size_t>(count)];
        }
    }

    const MiteTrack::GradientReference &MiteTrack::rotatedReference(int angle)
    {
        const auto cached = rotation_cache_.find(angle);
        if (cached != rotation_cache_.end())
        {
            return cached->second;
        }

        // Keep the native half-pixel rotation center and replicated patch borders.
        const cv::Point2f center(kSize * 0.5F, kSize * 0.5F);
        cv::Mat rotated, gradient_x, gradient_y;
        cv::warpAffine(reference_patch_, rotated, cv::getRotationMatrix2D(center, angle, 1.0),
                       reference_patch_.size(), cv::INTER_LINEAR, cv::BORDER_REPLICATE);
        cv::Sobel(rotated, gradient_x, CV_64F, 1, 0, 3);
        cv::Sobel(rotated, gradient_y, CV_64F, 0, 1, 3);
        GradientReference reference;
        for (int y = 0; y < kSize; ++y)
        {
            for (int x = 0; x < kSize; ++x)
            {
                reference.labels[static_cast<std::size_t>(y * kSize + x)] =
                    gradientLabel(gradient_x.at<double>(y, x), gradient_y.at<double>(y, x));
            }
        }
        buildGradientHistogram(reference);
        return rotation_cache_.emplace(angle, std::move(reference)).first->second;
    }

    void MiteTrack::prepareGradients()
    {
        const int angle = static_cast<int>(state_.rotation_degrees);
        references_[0] = rotatedReference(angle - 1);
        references_[2] = rotatedReference(angle + 1);
        for (std::size_t candidate = 0; candidate < histograms_.size(); ++candidate)
        {
            auto &histogram = *histograms_[candidate];
            const auto &reference = references_[referenceIndex(candidate)];
            histogram.gradients = reference.gradients;
            histogram.gradient_sum = reference.gradient_sum;
        }
    }

    void MiteTrack::rebuildHistograms(std::uint16_t candidates)
    {
        for (std::size_t candidate = 0; candidate < histograms_.size(); ++candidate)
        {
            if ((candidates & (1U << candidate)) == 0)
            {
                continue;
            }
            auto &histogram = *histograms_[candidate];
            histogram.joint.fill(0);
            std::copy(histogram.gradients.begin(), histogram.gradients.end(),
                      histogram.joint.begin() + kGradientBins);
            histogram.events = {0, scoring_pixels_, 0};
            histogram.positive.fill(0);
            histogram.negative.fill(0);
            histogram.status.fill(1);
            histogram.joint_sum = histogram.gradient_sum;
            histogram.event_sum = count_log_count_[static_cast<std::size_t>(scoring_pixels_)];
        }
        const auto tail = (head_ + kBufferCapacity - buffered_) % kBufferCapacity;
        for (std::size_t i = 0; i < buffered_; ++i)
        {
            updateEvent(buffer_[(tail + i) % kBufferCapacity], 1, candidates);
        }
    }

    void MiteTrack::translateHistograms(cv::Point movement)
    {
        static constexpr int kCandidateAtShift[3][3] = {{1, 2, 3}, {4, 0, 5}, {6, 7, 8}};
        auto previous_histograms = std::move(histograms_);
        // Preserve overlapping absolute poses, including their FIFO counts and latest polarity.
        for (std::size_t candidate = 0; candidate < 9; ++candidate)
        {
            const auto previous_shift = movement + shift(candidate);
            if (std::abs(previous_shift.x) <= 1 && std::abs(previous_shift.y) <= 1)
            {
                const auto previous = kCandidateAtShift[previous_shift.y + 1][previous_shift.x + 1];
                histograms_[candidate] = std::move(previous_histograms[previous]);
            }
        }
        std::uint16_t rebuild = (1U << 9) | (1U << 10);
        std::size_t spare = 0;
        for (std::size_t candidate = 0; candidate < 9; ++candidate)
        {
            if (!histograms_[candidate])
            {
                while (!previous_histograms[spare])
                {
                    ++spare;
                }
                histograms_[candidate] = std::move(previous_histograms[spare++]);
                rebuild |= 1U << candidate;
            }
        }
        // The two rotated candidates have new centers and cannot use translation histograms.
        histograms_[9] = std::move(previous_histograms[9]);
        histograms_[10] = std::move(previous_histograms[10]);
        rebuildHistograms(rebuild);
    }

    void MiteTrack::adjustCount(int &count, int delta, double &sum) const
    {
        sum -= count_log_count_[static_cast<std::size_t>(count)];
        count += delta;
        sum += count_log_count_[static_cast<std::size_t>(count)];
    }

    void MiteTrack::updateEvent(const Event &event, int delta, std::uint16_t candidates)
    {
        // The one-pixel translations extend the union of scoring disks by one on each side.
        constexpr int extent = kRadius + 1;
        constexpr int width = 2 * extent + 1;
        static constexpr auto support = []
        {
            std::array<std::uint16_t, width * width> masks{};
            for (int y = -extent; y <= extent; ++y)
            {
                for (int x = -extent; x <= extent; ++x)
                {
                    unsigned mask = 0;
                    for (int i = 0; i < kCandidates; ++i)
                    {
                        const int dx = x - kShifts[i].x, dy = y - kShifts[i].y;
                        if (dx * dx + dy * dy <= kRadiusSqr)
                        {
                            mask |= 1U << i;
                        }
                    }
                    masks[(y + extent) * width + x + extent] = static_cast<std::uint16_t>(mask);
                }
            }
            return masks;
        }();
        static constexpr auto offsets = []
        {
            std::array<int, kCandidates> result{};
            for (int i = 0; i < kCandidates; ++i)
            {
                result[i] = kShifts[i].y * kSize + kShifts[i].x;
            }
            return result;
        }();

        // Older FIFO entries can be outside every disk after translations.
        const int x = event.x - state_.position.x, y = event.y - state_.position.y;
        if (x < -extent || x > extent || y < -extent || y > extent)
        {
            return;
        }
        candidates &= support[(y + extent) * width + x + extent];
        const int center_pixel = (y + kRadius) * kSize + x + kRadius;
        for (std::size_t candidate = 0; candidate < histograms_.size(); ++candidate)
        {
            if ((candidates & (1U << candidate)) == 0)
            {
                continue;
            }
            const auto pixel = static_cast<std::size_t>(center_pixel - offsets[candidate]);
            auto &histogram = *histograms_[candidate];
            const int event_bin = event.polarity > 0 ? 2 : 0;
            const int old_bin = histogram.status[pixel];
            auto &count = event_bin == 2 ? histogram.positive[pixel] : histogram.negative[pixel];
            if (delta > 0)
            {
                ++count;
                histogram.status[pixel] = static_cast<unsigned char>(event_bin);
            }
            else
            {
                if (count == 0)
                {
                    continue;
                }
                --count;
                if (old_bin == event_bin && count == 0)
                {
                    histogram.status[pixel] = event_bin == 2 && histogram.negative[pixel] > 0   ? 0
                                              : event_bin == 0 && histogram.positive[pixel] > 0 ? 2
                                                                                                : 1;
                }
            }
            const int new_bin = histogram.status[pixel];
            if (old_bin == new_bin)
            {
                continue;
            }
            const int gradient = references_[referenceIndex(candidate)].labels[pixel];
            adjustCount(histogram.joint[old_bin * kGradientBins + gradient], -1, histogram.joint_sum);
            adjustCount(histogram.events[old_bin], -1, histogram.event_sum);
            adjustCount(histogram.joint[new_bin * kGradientBins + gradient], 1, histogram.joint_sum);
            adjustCount(histogram.events[new_bin], 1, histogram.event_sum);
        }
    }

    double MiteTrack::score(std::size_t candidate) const
    {
        const auto &histogram = *histograms_[candidate];
        return (histogram.joint_sum - histogram.gradient_sum - histogram.event_sum +
                count_log_count_[static_cast<std::size_t>(scoring_pixels_)]) /
               scoring_pixels_;
    }

    bool MiteTrack::addEvent(const Event &event)
    {
        const auto dx = static_cast<std::int64_t>(event.x) - state_.position.x;
        const auto dy = static_cast<std::int64_t>(event.y) - state_.position.y;
        // Admission is strictly inside the disk; scoring includes its circumference.
        if (dx * dx + dy * dy >= kRadius * kRadius)
        {
            return false;
        }

        const auto removed = buffer_[head_];
        buffer_[head_] = event;
        head_ = (head_ + 1) % kBufferCapacity;
        buffered_ = std::min(buffered_ + 1, kBufferCapacity);
        state_.timestamp = event.timestamp;
        if (!initialized_)
        {
            if (buffered_ < kBufferCapacity)
            {
                return false;
            }
            rebuildHistograms();
            initialized_ = true;
            return true;
        }

        updateEvent(removed, -1);
        updateEvent(event, 1);
        const double center_score = score(0);
        // Match 3DV_private's ec_tracking runner (its library default is 0.05).
        double best_score = center_score + std::max(1e-6, std::abs(center_score) * 0.02);
        std::size_t best = 0;
        for (std::size_t candidate = 1; candidate < histograms_.size(); ++candidate)
        {
            if (!validCenter(state_.position + shift(candidate)))
            {
                continue;
            }
            const double candidate_score = score(candidate);
            if (candidate_score > best_score)
            {
                best = candidate;
                best_score = candidate_score;
            }
        }
        if (best == 0)
        {
            return false;
        }

        if (best >= 9)
        {
            references_[1] = references_[referenceIndex(best)];
            state_.rotation_degrees += best == 9 ? 1.0 : -1.0;
            prepareGradients();
            rebuildHistograms();
        }
        else
        {
            const auto movement = shift(best);
            state_.position += movement;
            translateHistograms(movement);
        }
        return true;
    }

    const TrackState &MiteTrack::state() const
    {
        return state_;
    }
} // namespace mite
