#include "mite/ViewerReplay.hpp"
#include "mite/ViewerStyle.hpp"

#include "mite/EventReader.hpp"
#include "mite/MiteTracker.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <sstream>
#include <stdexcept>
#include <utility>
#include <vector>

namespace mite::viewer
{
    namespace
    {
        void text(cv::Mat &image, const std::string &label, cv::Point position, double size = 0.45,
                  std::uint32_t color = style::kText)
        {
            cv::putText(image, label, position, cv::FONT_HERSHEY_SIMPLEX, size, style::bgr(color), 1,
                        cv::LINE_AA);
        }

        cv::Mat chrome(const Viewport &view, const std::string &status, const std::string &detail,
                       bool saving, double speed, bool recording = false)
        {
            cv::Mat canvas(view.canvas, CV_8UC3, style::bgr(style::kCanvas));
            text(canvas, "MITE", {24, 34}, 0.8);
            text(canvas, "EVENT TRACKER", {102, 33}, 0.4, style::kMuted);
            text(canvas, detail, {24, 58}, 0.43, style::kMuted);
            cv::rectangle(canvas, {780, 18, 156, 30}, style::bgr(style::kSurface), cv::FILLED);
            text(canvas, status, {794, 38}, 0.43,
                 status == "SELECT POINT" ? style::kNegative : style::kPositive);
            if (recording)
            {
                cv::circle(canvas, {686, 32}, 4, style::bgr(style::kRed), cv::FILLED, cv::LINE_AA);
                text(canvas, "REC", {698, 38}, 0.43, style::kRed);
            }
            cv::line(canvas, {24, 74}, {936, 74}, style::bgr(style::kBorder));
            cv::rectangle(canvas, view.image + cv::Size(2, 2) - cv::Point(1, 1), style::bgr(style::kBorder),
                          1);

            const int y = view.canvas.height - 24;
            cv::circle(canvas, {30, y - 4}, 4, style::bgr(style::kPositive), cv::FILLED, cv::LINE_AA);
            text(canvas, "Positive", {42, y}, 0.42);
            cv::circle(canvas, {146, y - 4}, 4, style::bgr(style::kNegative), cv::FILLED, cv::LINE_AA);
            text(canvas, "Negative", {158, y}, 0.42);
            text(canvas,
                 saving      ? "SAVING TRACKS"
                 : recording ? "VIDEO ONLY"
                             : "VIEW ONLY",
                 {290, y}, 0.4, saving ? style::kGreen : style::kMuted);
            std::ostringstream rate;
            rate << speed << "x speed";
            text(canvas, rate.str(), {450, y}, 0.4, style::kMuted);
            text(canvas, "R restart   F fullscreen   Esc / Q quit", {610, y}, 0.4, style::kMuted);
            return canvas;
        }
    } // namespace

    Input readInput(const std::filesystem::path &directory)
    {
        if (!std::filesystem::is_directory(directory))
        {
            throw std::runtime_error("Not an input directory: " + directory.string());
        }
        Input input;
        input.events = directory / "events.txt";
        if (!std::filesystem::is_regular_file(input.events))
        {
            throw std::runtime_error("Missing event file: " + input.events.string());
        }

        std::filesystem::path image_path;
        const auto manifest_path = directory / "images.txt";
        if (std::filesystem::exists(manifest_path))
        {
            std::ifstream manifest(manifest_path);
            if (!manifest)
            {
                throw std::runtime_error("Cannot open: " + manifest_path.string());
            }
            std::string line;
            while (std::getline(manifest, line))
            {
                line = line.substr(0, line.find('#'));
                std::istringstream row(line);
                std::string timestamp, filename, extra;
                if (!(row >> timestamp))
                {
                    continue;
                }
                if (!image_path.empty() || !(row >> filename) || (row >> extra))
                {
                    throw std::runtime_error("Expected one timestamp/image row in " + manifest_path.string());
                }
                input.seed_time = EventReader::parseTimestampNanoseconds(timestamp);
                image_path = directory / filename;
            }
            if (manifest.bad())
            {
                throw std::runtime_error("Error reading: " + manifest_path.string());
            }
        }
        else
        {
            const std::vector<std::string> extensions = {".png", ".jpg", ".jpeg", ".bmp",
                                                         ".pgm", ".ppm", ".tif",  ".tiff"};
            for (const auto &entry : std::filesystem::directory_iterator(directory))
            {
                auto extension = entry.path().extension().string();
                std::transform(extension.begin(), extension.end(), extension.begin(),
                               [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
                if (!entry.is_regular_file() ||
                    std::find(extensions.begin(), extensions.end(), extension) == extensions.end())
                {
                    continue;
                }
                if (!image_path.empty())
                {
                    throw std::runtime_error("Multiple images; use images.txt to identify the seed image");
                }
                image_path = entry.path();
            }
        }
        if (image_path.empty())
        {
            throw std::runtime_error("No seed image found in " + directory.string());
        }
        input.image = cv::imread(image_path.string(), cv::IMREAD_GRAYSCALE);
        if (input.image.empty())
        {
            throw std::runtime_error("Cannot read seed image: " + image_path.string());
        }
        return input;
    }

    Viewport viewport(cv::Size sensor)
    {
        const double scale = std::min(912.0 / sensor.width, 512.0 / sensor.height);
        const cv::Size size(std::max(1, cvRound(sensor.width * scale)),
                            std::max(1, cvRound(sensor.height * scale)));
        return {{960, size.height + 160}, {(960 - size.width) / 2, 96, size.width, size.height}, sensor};
    }

    std::optional<cv::Point> sensorPoint(cv::Point canvas_point, const Viewport &view)
    {
        if (!view.image.contains(canvas_point))
        {
            return std::nullopt;
        }
        const auto local = canvas_point - view.image.tl();
        return cv::Point(
            static_cast<int>(static_cast<std::int64_t>(local.x) * view.sensor.width / view.image.width),
            static_cast<int>(static_cast<std::int64_t>(local.y) * view.sensor.height / view.image.height));
    }

    cv::Mat renderFrame(const Frame &frame, cv::Size display_size)
    {
        cv::Mat pixels(frame.counts.size(), CV_8UC3, style::bgr(style::kBackground));
        pixels.setTo(style::bgr(style::kPositive), frame.counts > 0);
        pixels.setTo(style::bgr(style::kNegative), frame.counts < 0);
        if (display_size.empty())
        {
            display_size = pixels.size();
        }
        cv::Mat image;
        cv::resize(pixels, image, display_size, 0, 0, cv::INTER_NEAREST);
        const double sx = static_cast<double>(display_size.width) / pixels.cols;
        const double sy = static_cast<double>(display_size.height) / pixels.rows;
        const cv::Point center(cvRound((frame.state.position.x + 0.5) * sx - 0.5),
                               cvRound((frame.state.position.y + 0.5) * sy - 0.5));
        const cv::Size axes(std::max(1, cvRound(MiteTracker::kPatchRadius * sx)),
                            std::max(1, cvRound(MiteTracker::kPatchRadius * sy)));
        // getRotationMatrix2D (used by the tracker) rotates positive angles
        // counterclockwise; ellipse's image-coordinate angle has the opposite sign.
        const double angle = -frame.state.rotation_degrees;
        cv::ellipse(image, center, axes, 0, 0, 360, style::bgr(style::kBackground), 4, cv::LINE_AA);
        cv::ellipse(image, center, axes, angle, 180, 360, style::bgr(style::kRed), 2, cv::LINE_AA);
        cv::ellipse(image, center, axes, angle, 0, 180, style::bgr(style::kGreen), 2, cv::LINE_AA);
        cv::drawMarker(image, center, style::bgr(style::kCrosshairHalo), cv::MARKER_CROSS, 31, 7,
                       cv::LINE_AA);
        cv::drawMarker(image, center, style::bgr(style::kCrosshair), cv::MARKER_CROSS, 31, 3, cv::LINE_AA);
        return image;
    }

    cv::Mat renderSeedView(const cv::Mat &seed, bool saving, double speed)
    {
        const auto view = viewport(seed.size());
        auto canvas = chrome(view, "SELECT POINT", "Click a feature to begin. Resize or maximize the window.",
                             saving, speed);
        cv::Mat color;
        cv::cvtColor(seed, color, cv::COLOR_GRAY2BGR);
        cv::resize(color, canvas(view.image), view.image.size(), 0, 0, cv::INTER_LINEAR);
        return canvas;
    }

    cv::Mat renderPlaybackView(const Frame &frame, bool saving, bool finished, double speed, bool recording)
    {
        const auto view = viewport(frame.counts.size());
        std::ostringstream detail;
        detail << "10 ms windows    /    t " << std::fixed << std::setprecision(3)
               << frame.end / 1'000'000'000.0 << " s    /    x " << frame.state.position.x << "  y "
               << frame.state.position.y << "    /    angle " << std::setprecision(1)
               << frame.state.rotation_degrees << " deg";
        auto canvas =
            chrome(view, finished ? "FINISHED" : "TRACKING", detail.str(), saving, speed, recording);
        renderFrame(frame, view.image.size()).copyTo(canvas(view.image));
        return canvas;
    }

    Result replay(const Input &input, cv::Point point,
                  const std::optional<std::filesystem::path> &output_directory,
                  const std::function<bool(Frame)> &display, const std::function<bool()> &stop)
    {
        MiteTracker tracker(input.image, point);
        EventReader reader(input.events, input.image.size());
        Event event;
        bool available = reader.next(event);
        while (available && input.seed_time && reader.timestampNanoseconds() < *input.seed_time)
        {
            if (stop())
            {
                return {0, 0, true};
            }
            available = reader.next(event);
        }
        if (!available)
        {
            throw std::runtime_error("Event file contains no events at or after the seed time");
        }

        const auto start = input.seed_time.value_or(reader.timestampNanoseconds());
        std::ofstream output;
        if (output_directory)
        {
            const auto path = *output_directory / "tracks.txt";
            if (std::filesystem::exists(path))
            {
                throw std::runtime_error("Output tracks.txt already exists; choose a new output directory");
            }
            std::filesystem::create_directories(*output_directory);
            output.open(path);
            if (!output)
            {
                throw std::runtime_error("Cannot write: " + path.string());
            }
        }
        const auto save = [&](std::int64_t timestamp)
        {
            if (!output_directory)
            {
                return;
            }
            const auto &state = tracker.state();
            output << "0 " << timestamp / 1'000'000'000 << '.' << std::setfill('0') << std::setw(9)
                   << timestamp % 1'000'000'000 << ' ' << state.position.x << ' ' << state.position.y << ' '
                   << state.rotation_degrees << '\n';
            if (!output)
            {
                throw std::runtime_error("Failed writing tracks.txt");
            }
        };
        save(start);

        Result result;
        auto begin = start;
        auto last_time = start;
        cv::Mat counts = cv::Mat::zeros(input.image.size(), CV_32SC1);
        bool window_has_events = false;
        const auto submit = [&](std::int64_t end)
        {
            const bool accepted = display({std::move(counts), tracker.state(), begin, end});
            // Allocate fresh storage; queued frames are immutable on the UI thread.
            counts = cv::Mat::zeros(input.image.size(), CV_32SC1);
            window_has_events = false;
            return accepted;
        };
        do
        {
            if (stop())
            {
                result.stopped = true;
                break;
            }
            const auto timestamp = reader.timestampNanoseconds();
            // Half-open windows: an event on the boundary belongs to the next frame.
            while (timestamp - begin >= kWindowNanoseconds)
            {
                if (stop() || !submit(begin + kWindowNanoseconds))
                {
                    result.stopped = true;
                    break;
                }
                begin += kWindowNanoseconds;
            }
            if (result.stopped)
            {
                break;
            }
            ++result.events;
            if (tracker.addEvent(event))
            {
                ++result.updates;
                save(timestamp);
            }
            counts.at<int>(event.y, event.x) += event.polarity;
            window_has_events = true;
            last_time = timestamp;
        } while (reader.next(event));
        if (!result.stopped && window_has_events && !submit(last_time))
        {
            result.stopped = true;
        }
        if (output_directory)
        {
            output.flush();
            if (!output)
            {
                throw std::runtime_error("Failed writing tracks.txt");
            }
        }
        return result;
    }
} // namespace mite::viewer
