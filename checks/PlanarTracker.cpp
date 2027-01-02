#include "mite/PlanarTracker.hpp"
#include <iostream>
#include <stdexcept>

namespace
{
    void check(bool value, const char *message)
    {
        if (!value) throw std::runtime_error(message);
    }

    void testRigidCompatibility()
    {
        cv::RNG rng(2983);
        cv::Mat image(100, 120, CV_8UC1);
        rng.fill(image, cv::RNG::UNIFORM, 0, 256);
        const std::vector<cv::Point> seeds{{62, 53}, {4, 3}};
        mite::MiteTracker stock(image, seeds);
        mite::PlanarOptions options;
        options.interval = 0;
        mite::PlanarTracker planar(image, seeds, options);
        int changes = 0;
        for (int i = 0; i < 12000; ++i)
        {
            auto p = seeds[i % 2];
            const mite::Event e{std::max(0, p.x + rng.uniform(-17, 18)),
                                std::max(0, p.y + rng.uniform(-17, 18)),
                                i / 3, rng.uniform(0, 2) ? -1 : 1};
            auto updates = stock.addEvent(e);
            check(updates == planar.addEvent(e), "rigid update mask");
            changes += updates != 0;
            for (std::size_t k = 0; k < seeds.size(); ++k)
            {
                check(stock.state(k).position == planar.state(k).position, "rigid center");
                check(stock.state(k).rotation_degrees == planar.state(k).rotation_degrees, "rigid angle");
                check(planar.statistics(k).searches == 0, "disabled wide pass");
            }
        }
        check(changes > 2, "no rigid motion tested");
    }

    void testSearch()
    {
        cv::Mat flat(90, 90, CV_8UC1, cv::Scalar(53));
        mite::PlanarOptions options;
        options.interval = 16;
        mite::PlanarTracker interior(flat, {{40, 40}}, options), corner(flat, {{0, 0}}, options);
        for (int i = 0; i < 191 + 16; ++i)
        {
            interior.addEvent({40, 40, i, (i % 3) ? 1 : -1});
            corner.addEvent({0, 0, i, (i % 3) ? 1 : -1});
        }
        check(interior.statistics().searches == 1, "unexpected cadence");
        check(interior.statistics().candidates == 6561, "incomplete Cartesian product");
        check(corner.statistics().candidates == 4 * 729, "out-of-bounds center");
        check(interior.state().position == cv::Point(40, 40), "flat patch moved");
        check(interior.shape() == std::array<int, 6>{}, "flat patch deformed");
    }

    void testPrediction()
    {
        cv::RNG rng(130);
        cv::Mat image(96, 96, CV_8UC1);
        rng.fill(image, cv::RNG::UNIFORM, 0, 256);
        const cv::Point start(48, 48);
        mite::PlanarOptions options;
        options.interval = 0;
        options.prediction_cost = 0.001;
        mite::PlanarTracker tied(image, {start}, options), spaced(image, {start}, options);
        options.prediction_cost = 10;
        mite::PlanarTracker pinned(image, {start}, options);
        bool time_matters = false;
        for (int i = 0; i < 3000; ++i)
        {
            mite::Event event{rng.uniform(30, 67), rng.uniform(30, 67), 100, rng.uniform(0, 2) ? 1 : -1};
            tied.addEvent(event);
            event.timestamp += 100000LL * i;
            spaced.addEvent(event);
            pinned.addEvent(event);
            check(pinned.state().position == start, "large prediction cost ignored");
            time_matters |= tied.state().position != spaced.state().position;
        }
        check(time_matters, "motion filter ignored elapsed time");
        options.motion_time_us = 0;
        try {
            mite::PlanarTracker invalid(image, {start}, options);
        } catch (const std::invalid_argument &) {
            return;
        }
        throw std::runtime_error("accepted zero motion time");
    }

    void testRegularization()
    {
        cv::RNG rng(77);
        cv::Mat image(128, 128, CV_8UC1);
        rng.fill(image, cv::RNG::UNIFORM, 0, 256);
        mite::PlanarOptions free{32, 0, 0, 0, 0};
        mite::PlanarOptions guarded{32, 1, 0, 0, 0};
        mite::PlanarTracker a(image, {{64, 64}}, free), b(image, {{64, 64}}, guarded);
        for (int i = 0; i < 640; ++i)
        {
            mite::Event e{rng.uniform(50, 79), rng.uniform(50, 79), i, rng.uniform(0, 2) ? 1 : -1};
            a.addEvent(e);
            b.addEvent(e);
        }
        check(a.statistics().perspective_steps > 0, "no perspective changes exercised");
        check(b.statistics().searches > 0 && b.statistics().deformations == 0, "shape cost ignored");
    }
}

int main()
{
    testRigidCompatibility();
    testSearch();
    testPrediction();
    testRegularization();
    std::cout << "Planar tracker checks passed\n";
}
