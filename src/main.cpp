#include "mite/EventReader.hpp"
#include "mite/MiteTracker.hpp"

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
    void usage(std::ostream &output)
    {
        output << "Usage: mite_runner EVENTS.txt REFERENCE.png OUTPUT_DIR [POINTS.txt]\n\n"
                  "Events: timestamp_seconds x y polarity (one event per line).\n"
                  "Points: x y (one point per line, up to 16); omitted = automatic corners.\n"
                  "The image must match the event sensor coordinates at the start of the file.\n"
                  "Saves tracks.txt without a header (track_id timestamp_seconds x y rotation_degrees).\n"
                  "Existing output files are preserved.\n"
                  "MITE uses (2% score gate, partial border patches).\n";
    }

    /**
     * @brief reads a list of points from a text file. Each line should be x y
     *
     * @param path
     * @return std::vector<cv::Point>
     */
    std::vector<cv::Point> readPoints(const std::filesystem::path &path)
    {
        std::ifstream input(path);
        if (!input)
        {
            throw std::runtime_error("Cannot open points file: " + path.string());
        }
        std::vector<cv::Point> points;
        std::string line;
        std::size_t line_number = 0;
        while (std::getline(input, line))
        {
            ++line_number;
            std::istringstream row(line);
            row >> std::ws;
            if (row.eof())
            {
                continue;
            }
            cv::Point point;
            std::string extra;
            if (!(row >> point.x >> point.y) || (row >> extra))
            {
                throw std::runtime_error(path.string() + ":" + std::to_string(line_number) +
                                         ": Expected two integer coordinates: x y");
            }
            points.push_back(point);
            if (points.size() > mite::MiteTracker::kMaxTracks)
            {
                throw std::runtime_error("Points file contains more than 16 points");
            }
        }
        if (input.bad())
        {
            throw std::runtime_error("Error reading points file: " + path.string());
        }
        return points;
    }

    /**
     * @brief If the user does not provide a POINTS.txt file, this function will select corners
     *        from the reference image to use as points for tracking.
     *
     * @param image
     * @return std::vector<cv::Point>
     */
    std::vector<cv::Point> selectPoints(const cv::Mat &image)
    {
        const int radius = mite::MiteTracker::kPatchRadius;
        if (image.cols <= 2 * radius || image.rows <= 2 * radius)
        {
            throw std::runtime_error("Reference image must be at least 51 x 51 pixels");
        }
        const int margin = image.cols > 90 && image.rows > 90 ? radius + 20 : radius;
        cv::Mat smooth, mask = cv::Mat::zeros(image.size(), CV_8UC1);
        mask(cv::Rect(margin, margin, image.cols - 2 * margin, image.rows - 2 * margin)).setTo(255);
        cv::GaussianBlur(image, smooth, {5, 5}, 1.0);
        std::vector<cv::Point2f> corners;
        cv::goodFeaturesToTrack(smooth, corners, mite::MiteTracker::kMaxTracks, 0.01, 80, mask);
        if (corners.empty())
        {
            throw std::runtime_error("No suitable corners found; supply a POINTS.txt file");
        }
        std::vector<cv::Point> points;
        for (const auto &corner : corners)
        {
            points.emplace_back(cvRound(corner.x), cvRound(corner.y));
        }
        return points;
    }

    std::ofstream openMiteTracksFile(const std::filesystem::path &tracks_path)
    {
        if (std::filesystem::exists(tracks_path))
        {
            throw std::runtime_error("Output files already exist; choose a new output directory");
        }
        std::filesystem::create_directories(tracks_path.parent_path());
        std::ofstream output(tracks_path);
        if (!output)
        {
            throw std::runtime_error("Cannot write: " + tracks_path.string());
        }
        return output;
    }

    void writeState(std::ostream &output, std::size_t id, std::int64_t timestamp,
                    const mite::TrackState &state)
    {
        output << id << ' ' << timestamp / 1'000'000'000 << '.' << std::setfill('0') << std::setw(9)
               << timestamp % 1'000'000'000 << ' ' << state.position.x << ' ' << state.position.y << ' '
               << state.rotation_degrees << '\n';
    }
} // namespace

int main(int argc, char **argv)
{
    if (argc == 2 && std::string(argv[1]) == "--help")
    {
        usage(std::cout);
        return 0;
    }
    if (argc < 4 || argc > 5)
    {
        usage(std::cerr);
        return 1;
    }
    try
    {
        const std::filesystem::path events_path(argv[1]);
        const std::filesystem::path image_path(argv[2]);
        const std::filesystem::path output_dir(argv[3]);

        const cv::Mat image = cv::imread(image_path.string(), cv::IMREAD_GRAYSCALE);
        if (image.empty())
        {
            throw std::runtime_error("Cannot read reference image: " + image_path.string());
        }

        const auto points = argc == 5 ? readPoints(argv[4]) : selectPoints(image);
        mite::MiteTracker tracker(image, points);

        // The first event supplies the timestamp for the initial track states.
        mite::EventReader events(events_path, image.size());
        mite::Event event;
        if (!events.next(event))
        {
            throw std::runtime_error("Event file contains no events");
        }
        const auto initial_timestamp = events.timestampNanoseconds();

        const auto tracks_path = output_dir / "tracks.txt";
        auto output = openMiteTracksFile(tracks_path);

        for (std::size_t id = 0; id < tracker.size(); ++id)
        {
            writeState(output, id, initial_timestamp, tracker.state(id));
        }

        std::size_t event_count = 0, update_count = 0;
        do
        {
            ++event_count;
            const auto updated = tracker.addEvent(event);
            for (std::size_t id = 0; id < tracker.size(); ++id)
            {
                if ((updated & (std::uint64_t{1} << id)) == 0)
                {
                    continue;
                }
                ++update_count;
                const auto &state = tracker.state(id);
                writeState(output, id, events.timestampNanoseconds(), state);
            }
        } while (events.next(event));

        output.flush();
        if (!output)
        {
            throw std::runtime_error("Failed writing: " + tracks_path.string());
        }
        std::cout << "Processed " << event_count << " events across " << tracker.size() << " tracks ("
                  << update_count << " initialization/pose updates).\n"
                  << "Saved " << tracks_path << '\n';
        return 0;
    }
    catch (const std::exception &error)
    {
        std::cerr << "mite_runner: " << error.what() << '\n';
        return 1;
    }
}
