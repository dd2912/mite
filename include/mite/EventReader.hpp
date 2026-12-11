#pragma once

#include "mite/Types.hpp"

#include <filesystem>
#include <fstream>
#include <string>

namespace mite
{
    // Streaming text reader: decimal seconds, x, y, polarity. No events are preloaded.
    class EventReader
    {
    public:
        EventReader(const std::filesystem::path &path, cv::Size sensor_size);
        // Validates event fields and timestamp order, normalizing polarity to -1 or +1.
        bool next(Event &event);
        std::int64_t timestampNanoseconds() const;
        static std::int64_t parseTimestampNanoseconds(const std::string &text);

    private:
        [[noreturn]] void fail(const std::string &message) const;

        std::filesystem::path path_;
        std::ifstream input_;
        cv::Size sensor_size_;
        std::string line_buffer_;
        std::size_t line_{0};
        std::int64_t last_timestamp_ns_{-1};
    };
} // namespace mite
