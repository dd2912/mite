#include "mite/ViewerVideo.hpp"
#include "mite/ViewerStyle.hpp"

#include <algorithm>
#include <cctype>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace mite::viewer
{
    namespace
    {
        int codec(const std::filesystem::path &path)
        {
            auto extension = path.extension().string();
            std::transform(extension.begin(), extension.end(), extension.begin(),
                           [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
            if (extension == ".mp4")
            {
                return cv::VideoWriter::fourcc('m', 'p', '4', 'v');
            }
            if (extension == ".avi")
            {
                return cv::VideoWriter::fourcc('M', 'J', 'P', 'G');
            }
            throw std::invalid_argument("--record requires an .mp4 or .avi file");
        }
    } // namespace

    void validateRecordingPath(const std::filesystem::path &path)
    {
        codec(path);
        if (std::filesystem::exists(path) || std::filesystem::is_symlink(path))
        {
            throw std::runtime_error("Recording already exists; choose a new --record file: " +
                                     path.string());
        }
    }

    std::filesystem::path recordingPath(const std::filesystem::path &base, std::size_t run)
    {
        if (run == 1)
        {
            return base;
        }
        std::ostringstream name;
        name << base.stem().string() << "_run_" << std::setfill('0') << std::setw(3) << run
             << base.extension().string();
        return base.parent_path() / name.str();
    }

    VideoRecording::VideoRecording(const std::filesystem::path &path, cv::Size canvas_size)
        : canvas_size_(canvas_size),
          video_size_(canvas_size.width + canvas_size.width % 2, canvas_size.height + canvas_size.height % 2)
    {
        validateRecordingPath(path);
        if (canvas_size.empty())
        {
            throw std::invalid_argument("Cannot record an empty canvas");
        }
        if (!path.parent_path().empty())
        {
            std::filesystem::create_directories(path.parent_path());
        }
        if (!writer_.open(path.string(), codec(path), kFps, video_size_))
        {
            throw std::runtime_error("Cannot open video encoder for " + path.string() +
                                     "; check OpenCV video codec support or try .avi");
        }
    }

    VideoRecording::~VideoRecording()
    {
        // An interrupted run still needs its container finalized. Normal exits
        // call finish explicitly so encoding errors can be reported to the user.
        try
        {
            finish();
        }
        catch (...)
        {
        }
    }

    bool VideoRecording::active() const
    {
        return writer_.isOpened();
    }

    void VideoRecording::flushUntil(Clock::time_point time)
    {
        if (time < last_)
        {
            throw std::invalid_argument("Video presentation times must be nondecreasing");
        }
        const auto elapsed = std::chrono::duration<double>(time - start_).count();
        while (static_cast<double>(frames_) / kFps < elapsed)
        {
            writer_.write(previous_);
            ++frames_;
        }
        last_ = time;
    }

    void VideoRecording::show(const cv::Mat &canvas, Clock::time_point time)
    {
        if (!active())
        {
            throw std::runtime_error("Recording is already finished");
        }
        if (canvas.size() != canvas_size_ || canvas.type() != CV_8UC3)
        {
            throw std::invalid_argument("Recorded frames must match the BGR viewer canvas");
        }
        if (previous_.empty())
        {
            start_ = last_ = time;
        }
        else
        {
            flushUntil(time);
        }
        // Pad odd dimensions rather than allowing codecs to truncate UI edges.
        // This also owns a copy, independent of later canvas changes.
        cv::copyMakeBorder(canvas, previous_, 0, video_size_.height - canvas.rows, 0,
                           video_size_.width - canvas.cols, cv::BORDER_CONSTANT, style::bgr(style::kCanvas));
    }

    void VideoRecording::finish(Clock::time_point time)
    {
        if (!active())
        {
            return;
        }
        if (!previous_.empty())
        {
            flushUntil(time);
            // Include the most recently presented UI, even when quit/restart or
            // EOF follows it before the next 60 fps sample would have occurred.
            writer_.write(previous_);
            ++frames_;
        }
        writer_.release();
    }
} // namespace mite::viewer
