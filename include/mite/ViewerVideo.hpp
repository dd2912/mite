#pragma once

#include <chrono>
#include <cstddef>
#include <filesystem>
#include <opencv2/core.hpp>
#include <opencv2/videoio.hpp>

namespace mite::viewer
{
    void validateRecordingPath(const std::filesystem::path &path);
    std::filesystem::path recordingPath(const std::filesystem::path &base, std::size_t run);

    // Captures the rendered canvas at 60 fps using presentation times. Repeated
    // frames preserve time spent displaying a window or waiting for the tracker.
    class VideoRecording
    {
    public:
        using Clock = std::chrono::steady_clock;

        VideoRecording(const std::filesystem::path &path, cv::Size canvas_size);
        ~VideoRecording();
        VideoRecording(const VideoRecording &) = delete;
        VideoRecording &operator=(const VideoRecording &) = delete;

        void show(const cv::Mat &canvas, Clock::time_point time = Clock::now());
        void finish(Clock::time_point time = Clock::now());
        bool active() const;

    private:
        void flushUntil(Clock::time_point time);

        static constexpr double kFps = 60.0;
        cv::VideoWriter writer_;
        cv::Size canvas_size_;
        cv::Size video_size_;
        cv::Mat previous_;
        Clock::time_point start_;
        Clock::time_point last_;
        std::size_t frames_{0};
    };
} // namespace mite::viewer
