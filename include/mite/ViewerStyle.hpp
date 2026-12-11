#pragma once

#include <cstdint>
#include <opencv2/core.hpp>

namespace mite::viewer::style
{
    // Material palette values from Color/pretty_colors/mc.py, kept in RGB order.
    constexpr std::uint32_t kCanvas = 0x212121;        // GREY900
    constexpr std::uint32_t kBackground = 0x263238;    // BLUEGREY900
    constexpr std::uint32_t kSurface = 0x37474f;       // BLUEGREY800
    constexpr std::uint32_t kBorder = 0x455a64;        // BLUEGREY700
    constexpr std::uint32_t kText = 0xeceff1;          // BLUEGREY50
    constexpr std::uint32_t kMuted = 0x90a4ae;         // BLUEGREY300
    constexpr std::uint32_t kPositive = 0x90caf9;      // BLUE200
    constexpr std::uint32_t kNegative = 0xf48fb1;      // PINK200
    constexpr std::uint32_t kRed = 0xef5350;           // RED400
    constexpr std::uint32_t kGreen = 0x66bb6a;         // GREEN400
    constexpr std::uint32_t kCrosshair = 0xffffff;     // WHITE
    constexpr std::uint32_t kCrosshairHalo = 0x000000; // BLACK

    inline cv::Scalar bgr(std::uint32_t rgb)
    {
        return {static_cast<double>(rgb & 255), static_cast<double>((rgb >> 8) & 255),
                static_cast<double>((rgb >> 16) & 255)};
    }
} // namespace mite::viewer::style
