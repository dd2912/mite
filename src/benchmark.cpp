#include "mite/EventReader.hpp"
#include "mite/MiteTracker.hpp"

#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <stdexcept>
#include <string_view>
#include <vector>

int main(int argc, char **argv)
{
    const bool help = argc == 2 && std::string_view(argv[1]) == "--help";
    if (argc != 1 && argc != 4)
    {
        (help ? std::cout : std::cerr)
            << "Usage: mite_benchmark [EVENTS.txt REFERENCE.png POINTS.txt]\n"
               "Supply one x y point, or run without arguments from the repository root for shapes.\n";
        return help ? 0 : 1;
    }

    try
    {
        const char *events_path = argc == 4 ? argv[1] : "examples/shapes/events.txt";
        const char *image_path = argc == 4 ? argv[2] : "examples/shapes/seed_00000164.png";
        const char *points_path = argc == 4 ? argv[3] : "examples/shapes/points.txt";
        const auto image = cv::imread(image_path, cv::IMREAD_GRAYSCALE);
        if (image.empty())
        {
            throw std::runtime_error("Cannot read reference image");
        }
        std::ifstream points(points_path);
        cv::Point seed;
        if (!(points >> seed.x >> seed.y) || !(points >> std::ws).eof())
        {
            throw std::runtime_error("Expected a points file containing exactly one x y pair");
        }

        mite::MiteTracker tracker(image, seed);
        mite::EventReader reader(events_path, image.size());
        mite::Event event;
        if (!reader.next(event))
        {
            throw std::runtime_error("Event file contains no events");
        }
        // Event::timestamp is truncated to microseconds. Keep the original endpoints for T_w.
        const auto first_ns = reader.timestampNanoseconds();
        std::vector<mite::Event> events{event};
        while (reader.next(event))
        {
            events.push_back(event);
        }
        const auto window = std::chrono::nanoseconds(reader.timestampNanoseconds() - first_ns);

        using Clock = std::chrono::steady_clock;
        const auto start = Clock::now();
        for (const auto &item : events)
        {
            tracker.addEvent(item);
        }
        const auto elapsed = Clock::now() - start;
        if (elapsed == Clock::duration::zero())
        {
            throw std::runtime_error("Processing time is below the clock resolution");
        }

        const auto processing_s = std::chrono::duration<double>(elapsed).count();
        const auto window_s = std::chrono::duration<double>(window).count();
        const auto &state = tracker.state();
        std::cout << "Events = " << events.size() << "\n"
                  << "Final pose (x y degrees) = " << state.position.x << ' ' << state.position.y << ' '
                  << state.rotation_degrees << "\n"
                  << std::fixed << std::setprecision(9) << "T_p = " << processing_s << " s\n"
                  << "T_w = " << window_s << " s\n"
                  << "T_w / T_p = " << window_s / processing_s << "x real time\n";
    }
    catch (const std::exception &error)
    {
        std::cerr << "mite_benchmark: " << error.what() << '\n';
        return 1;
    }
}
