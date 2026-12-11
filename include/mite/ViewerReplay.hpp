#pragma once

#include "mite/Types.hpp"

#include <cstddef>
#include <filesystem>
#include <functional>
#include <optional>

namespace mite::viewer
{
    constexpr std::int64_t kWindowNanoseconds = 10'000'000;

    struct Input
    {
        cv::Mat image;
        std::filesystem::path events;
        std::optional<std::int64_t> seed_time;
    };

    struct Frame
    {
        cv::Mat counts;
        TrackState state;
        std::int64_t begin;
        std::int64_t end;
    };

    struct Result
    {
        std::size_t events{0};
        std::size_t updates{0};
        bool stopped{false};
    };

    struct Viewport
    {
        cv::Size canvas;
        cv::Rect image;
        cv::Size sensor;
    };

    Input readInput(const std::filesystem::path &directory);
    Viewport viewport(cv::Size sensor);
    std::optional<cv::Point> sensorPoint(cv::Point canvas_point, const Viewport &view);
    cv::Mat renderFrame(const Frame &frame, cv::Size display_size = {});
    cv::Mat renderSeedView(const cv::Mat &seed, bool saving, double speed = 0.5);
    cv::Mat renderPlaybackView(const Frame &frame, bool saving, bool finished, double speed = 0.5,
                               bool recording = false);

    // Runs on the tracking thread. Each submitted frame owns its event counts;
    // returning false from display, or true from stop, ends playback cleanly.
    Result replay(const Input &input, cv::Point point,
                  const std::optional<std::filesystem::path> &output_directory,
                  const std::function<bool(Frame)> &display, const std::function<bool()> &stop);
} // namespace mite::viewer
