#include "mite/EventReader.hpp"

#include <charconv>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace mite
{
    namespace
    {
        std::from_chars_result readTimestamp(const char *begin, const char *end, std::int64_t &timestamp)
        {
            std::int64_t seconds = 0;
            const auto whole = std::from_chars(begin, end, seconds);
            if (whole.ec != std::errc{} || *begin == '-')
            {
                return {begin, std::errc::invalid_argument};
            }
            const char *cursor = whole.ptr;
            std::uint32_t nanoseconds = 0;
            if (cursor != end && *cursor == '.')
            {
                const char *fraction = cursor + 1;
                const auto decimal = std::from_chars(fraction, end, nanoseconds);
                const auto digits = decimal.ptr - fraction;
                if (decimal.ec != std::errc{} || digits > 9)
                {
                    return {fraction, std::errc::invalid_argument};
                }
                for (auto places = digits; places < 9; ++places)
                {
                    nanoseconds *= 10;
                }
                cursor = decimal.ptr;
            }
            constexpr std::int64_t kNanosecondsPerSecond = 1'000'000'000;
            if (seconds > (std::numeric_limits<std::int64_t>::max() - nanoseconds) / kNanosecondsPerSecond)
            {
                return {cursor, std::errc::result_out_of_range};
            }
            timestamp = seconds * kNanosecondsPerSecond + nanoseconds;
            return {cursor, std::errc{}};
        }

        bool readIntegerField(const char *&cursor, const char *end, int &value)
        {
            if (cursor == end || *cursor != ' ')
            {
                return false;
            }
            const auto parsed = std::from_chars(cursor + 1, end, value);
            cursor = parsed.ptr;
            return parsed.ec == std::errc{};
        }

        bool readPlainRow(std::string_view line, Event &event, std::int64_t &timestamp_ns)
        {
            const char *end = line.data() + line.size();
            const auto timestamp = readTimestamp(line.data(), end, timestamp_ns);
            if (timestamp.ec != std::errc{})
            {
                return false;
            }
            const char *cursor = timestamp.ptr;
            int x, y, polarity;
            if (!readIntegerField(cursor, end, x) || !readIntegerField(cursor, end, y) ||
                !readIntegerField(cursor, end, polarity) || cursor != end ||
                std::locale() != std::locale::classic())
            {
                return false;
            }
            // Commit the fields together so the fallback sees the caller's original event.
            event.x = x;
            event.y = y;
            event.polarity = polarity;
            return true;
        }
    } // namespace

    EventReader::EventReader(const std::filesystem::path &path, cv::Size sensor_size)
        : path_(path), input_(path), sensor_size_(sensor_size)
    {
        if (!input_)
        {
            throw std::runtime_error("Cannot open event file: " + path.string());
        }
    }

    std::int64_t EventReader::parseTimestampNanoseconds(const std::string &text)
    {
        std::int64_t timestamp = 0;
        const char *end = text.data() + text.size();
        const auto parsed = readTimestamp(text.data(), end, timestamp);
        if (parsed.ec == std::errc{} && parsed.ptr == end)
        {
            return timestamp;
        }

        // Keep the original diagnostic order when a timestamp has multiple errors.
        const auto dot = text.find('.');
        if (text.empty() || dot == 0 ||
            (dot != std::string::npos && (dot + 1 == text.size() || text.size() - dot - 1 > 9)))
        {
            throw std::invalid_argument(
                "Timestamp must be nonnegative decimal seconds with at most 9 decimals");
        }
        if (text.find_first_not_of("0123456789.") != std::string::npos)
        {
            throw std::invalid_argument("Timestamp must be nonnegative decimal seconds");
        }
        if (parsed.ec == std::errc::result_out_of_range && parsed.ptr == end)
        {
            throw std::invalid_argument("Timestamp is too large");
        }
        throw std::invalid_argument("Invalid timestamp");
    }

    [[noreturn]] void EventReader::fail(const std::string &message) const
    {
        throw std::runtime_error(path_.string() + ":" + std::to_string(line_) + ": " + message);
    }

    bool EventReader::next(Event &event)
    {
        while (std::getline(input_, line_buffer_))
        {
            ++line_;
            std::int64_t timestamp_ns = 0;
            if (!readPlainRow(line_buffer_, event, timestamp_ns))
            {
                const auto comment = line_buffer_.find('#');
                if (comment != std::string::npos)
                {
                    line_buffer_.resize(comment);
                }
                std::istringstream row(line_buffer_);
                std::string timestamp, extra;
                if (!(row >> timestamp))
                {
                    continue;
                }
                if (!(row >> event.x >> event.y >> event.polarity) || (row >> extra))
                {
                    fail("Expected four whitespace-separated fields: timestamp_seconds x y polarity");
                }
                try
                {
                    timestamp_ns = parseTimestampNanoseconds(timestamp);
                }
                catch (const std::invalid_argument &error)
                {
                    fail(error.what());
                }
            }
            if (timestamp_ns < last_timestamp_ns_)
            {
                fail("Event timestamps must be nondecreasing");
            }
            if (event.x < 0 || event.y < 0 || event.x >= sensor_size_.width || event.y >= sensor_size_.height)
            {
                fail("Event coordinates are outside the reference image");
            }
            if (event.polarity != -1 && event.polarity != 0 && event.polarity != 1)
            {
                fail("Polarity must be -1 or 0 (negative), or 1 (positive)");
            }
            event.polarity = event.polarity > 0 ? 1 : -1;
            event.timestamp = timestamp_ns / 1000;
            last_timestamp_ns_ = timestamp_ns;
            return true;
        }
        if (input_.bad())
        {
            fail("Error reading event file");
        }
        return false;
    }

    std::int64_t EventReader::timestampNanoseconds() const
    {
        return last_timestamp_ns_;
    }
} // namespace mite
