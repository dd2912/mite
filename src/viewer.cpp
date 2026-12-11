#include "mite/ViewerReplay.hpp"
#include "mite/ViewerVideo.hpp"
#include "mite/ViewerWindow.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <exception>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>

namespace
{
    using mite::viewer::Action;
    using mite::viewer::kWindow;
    using mite::viewer::Window;

    void usage(std::ostream &output)
    {
        output << "Usage: mite_viewer INPUT_DIR [OUTPUT_DIR] [--speed FACTOR] [--record FILE.mp4]\n\n"
                  "INPUT_DIR contains events.txt and one seed image, or images.txt naming it.\n"
                  "images.txt: timestamp_seconds relative/image.png (one row).\n"
                  "Click a point on the seed image to start. Esc / Q quits.\n"
                  "Closing the window also quits when OpenCV reports window visibility.\n"
                  "Resize/maximize the window to enlarge it; F toggles fullscreen.\n"
                  "R restarts from the seed image so you can choose a point and run again.\n"
                  "--speed sets playback speed (default 0.5 = half speed; 1 = original speed).\n"
                  "--record captures the rendered UI to .mp4 (or .avi) during playback.\n"
                  "Recording starts after point selection and ends at EOF, restart, or quit.\n"
                  "Restarts use FILE_run_002.mp4, FILE_run_003.mp4, etc.; existing files are preserved.\n"
                  "Displays signed event counts in separate 10 ms windows.\n"
                  "A crosshair marks the point; the red/green outline rotates with the tracked pose.\n"
                  "Tracking and display run on separate threads.\n"
                  "OUTPUT_DIR is optional; when supplied, saves tracks.txt without overwriting it.\n"
                  "Tracks are saved only with OUTPUT_DIR; video is saved only with --record.\n";
    }

    struct Selection
    {
        mite::viewer::Viewport view;
        std::optional<cv::Point> point;
    };

    void selectPoint(int event, int x, int y, int, void *context)
    {
        auto &selection = *static_cast<Selection *>(context);
        if (event == cv::EVENT_LBUTTONDOWN)
        {
            selection.point = mite::viewer::sensorPoint({x, y}, selection.view);
        }
    }

    // HighGUI stays on the main/UI thread. The worker owns the event reader,
    // tracker, and optional output file; a single-slot queue bounds memory.
    class Playback
    {
    public:
        Playback(const mite::viewer::Input &input, cv::Point point,
                 const std::optional<std::filesystem::path> &output)
            : worker_(
                  [this, &input, point, output]
                  {
                      try
                      {
                          const auto result = mite::viewer::replay(
                              input, point, output,
                              [this](mite::viewer::Frame frame)
                              {
                                  std::unique_lock<std::mutex> lock(mutex_);
                                  changed_.wait(lock, [this] { return !pending_ || stop_; });
                                  if (stop_)
                                  {
                                      return false;
                                  }
                                  pending_ = std::move(frame);
                                  return true;
                              },
                              [this] { return stop_.load(); });
                          std::cout << (result.stopped ? "Stopped after " : "Processed ") << result.events
                                    << " events (" << result.updates << " initialization/pose updates).\n";
                          if (output && std::filesystem::is_regular_file(*output / "tracks.txt"))
                          {
                              std::cout << "Saved " << (*output / "tracks.txt") << '\n';
                          }
                      }
                      catch (...)
                      {
                          std::lock_guard<std::mutex> lock(mutex_);
                          error_ = std::current_exception();
                      }
                      std::lock_guard<std::mutex> lock(mutex_);
                      finished_ = true;
                  })
        {
        }

        ~Playback()
        {
            {
                std::lock_guard<std::mutex> lock(mutex_);
                stop_ = true;
            }
            changed_.notify_all();
            worker_.join();
        }

        std::optional<mite::viewer::Frame> nextFrame(bool &finished, bool consume)
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (error_)
            {
                std::rethrow_exception(error_);
            }
            finished = finished_ && !pending_;
            if (!consume)
            {
                return std::nullopt;
            }
            auto frame = std::move(pending_);
            pending_.reset();
            finished = finished_;
            changed_.notify_one();
            return frame;
        }

    private:
        std::mutex mutex_;
        std::condition_variable changed_;
        std::atomic<bool> stop_{false};
        std::optional<mite::viewer::Frame> pending_;
        std::exception_ptr error_;
        bool finished_{false};
        std::thread worker_;
    };

    Action runPlayback(const mite::viewer::Input &input, cv::Point point,
                       const std::optional<std::filesystem::path> &output, double speed,
                       const std::optional<std::filesystem::path> &video_path, Window &window)
    {
        std::unique_ptr<mite::viewer::VideoRecording> recording;
        if (video_path)
        {
            recording = std::make_unique<mite::viewer::VideoRecording>(
                *video_path, mite::viewer::viewport(input.image.size()).canvas);
        }
        const auto present = [&](const mite::viewer::Frame &frame, bool finished)
        {
            const bool active = recording && recording->active();
            const auto canvas = mite::viewer::renderPlaybackView(frame, output.has_value(), finished, speed,
                                                                 active && !finished);
            cv::imshow(kWindow, canvas);
            if (active)
            {
                recording->show(canvas);
            }
        };
        const auto finish_recording = [&]
        {
            if (recording && recording->active())
            {
                recording->finish();
                std::cout << "Saved video " << *video_path << '\n';
            }
        };
        auto current_frame = mite::viewer::Frame{cv::Mat::zeros(input.image.size(), CV_32SC1),
                                                 {point, 0, 0},
                                                 input.seed_time.value_or(0),
                                                 input.seed_time.value_or(0)};
        present(current_frame, false);
        cv::setWindowTitle(kWindow, "MITE viewer - Tracking; R restart; Esc / Q quit");
        Playback playback(input, point, output);
        bool announced_end = false, first_frame = true;
        auto last_frame_time = std::chrono::steady_clock::now();
        const double interval_seconds = 0.01 / speed;
        for (;;)
        {
            const auto elapsed =
                std::chrono::duration<double>(std::chrono::steady_clock::now() - last_frame_time);
            bool finished = false;
            auto frame = playback.nextFrame(finished, first_frame || elapsed.count() >= interval_seconds);
            if (frame)
            {
                current_frame = std::move(*frame);
                first_frame = false;
            }
            if (frame || (finished && !announced_end))
            {
                present(current_frame, finished);
                last_frame_time = std::chrono::steady_clock::now();
            }
            if (finished && !announced_end)
            {
                finish_recording();
                cv::setWindowTitle(kWindow, "MITE viewer - Finished; R to run again; Esc / Q quit");
                announced_end = true;
            }
            const auto action = window.pollAction();
            if (action != Action::Continue)
            {
                finish_recording();
                return action;
            }
        }
    }
} // namespace

int main(int argc, char **argv)
{
    if (argc == 2 && std::string(argv[1]) == "--help")
    {
        usage(std::cout);
        return 0;
    }
    if (argc < 2 || std::string(argv[1]).rfind("--", 0) == 0)
    {
        usage(std::cerr);
        return 1;
    }
    try
    {
        std::optional<std::filesystem::path> output;
        std::optional<std::filesystem::path> video;
        double speed = 0.5;
        bool speed_supplied = false;
        for (int i = 2; i < argc; ++i)
        {
            const std::string argument(argv[i]);
            if (argument == "--speed")
            {
                if (speed_supplied || ++i >= argc)
                {
                    throw std::invalid_argument("Expected one positive factor after --speed");
                }
                speed_supplied = true;
                const std::string value(argv[i]);
                std::size_t consumed = 0;
                try
                {
                    speed = std::stod(value, &consumed);
                }
                catch (const std::exception &)
                {
                    throw std::invalid_argument("--speed must be a finite positive number");
                }
                if (consumed != value.size() || !std::isfinite(speed) || speed <= 0 ||
                    !std::isfinite(0.01 / speed))
                {
                    throw std::invalid_argument("--speed must be a finite positive number");
                }
            }
            else if (argument == "--record")
            {
                if (video || ++i >= argc || std::string(argv[i]).rfind("--", 0) == 0)
                {
                    throw std::invalid_argument("Expected one .mp4 or .avi file after --record");
                }
                video = argv[i];
                mite::viewer::validateRecordingPath(*video);
            }
            else if (!output && argument.rfind("--", 0) != 0)
            {
                output = argument;
            }
            else
            {
                throw std::invalid_argument("Unexpected argument: " + argument);
            }
        }
        const auto input = mite::viewer::readInput(argv[1]);
        if (output && std::filesystem::exists(*output / "tracks.txt"))
        {
            throw std::runtime_error("Output tracks.txt already exists; choose a new output directory");
        }

        const auto view = mite::viewer::viewport(input.image.size());
        Window window(view.canvas);
        std::cout << "Click a point on the seed image to start. Resize/maximize or F for fullscreen. "
                     "R restarts; Esc / Q quits. Playback speed: "
                  << speed << "x.\n";
        std::size_t next_run = 1;
        for (;;)
        {
            Selection selection{view, std::nullopt};
            cv::setMouseCallback(kWindow, selectPoint, &selection);
            cv::setWindowTitle(kWindow, "MITE viewer - Click a point to track; Esc / Q to quit");
            cv::imshow(kWindow, mite::viewer::renderSeedView(input.image, output.has_value(), speed));
            while (!selection.point)
            {
                if (window.pollAction() == Action::Quit)
                {
                    return 0;
                }
            }
            cv::setMouseCallback(kWindow, nullptr);

            auto run_output = output;
            auto run_video = video;
            for (;;)
            {
                const auto run = next_run++;
                if (output && run > 1)
                {
                    std::ostringstream name;
                    name << "run_" << std::setfill('0') << std::setw(3) << run;
                    run_output = *output / name.str();
                }
                if (video)
                {
                    run_video = mite::viewer::recordingPath(*video, run);
                }
                if (run == 1 || ((!run_output || !std::filesystem::exists(*run_output)) &&
                                 (!run_video || (!std::filesystem::exists(*run_video) &&
                                                 !std::filesystem::is_symlink(*run_video)))))
                {
                    break;
                }
            }
            if (runPlayback(input, *selection.point, run_output, speed, run_video, window) == Action::Quit)
            {
                return 0;
            }
        }
    }
    catch (const std::exception &error)
    {
        std::cerr << "mite_viewer: " << error.what() << '\n';
        return 1;
    }
}
