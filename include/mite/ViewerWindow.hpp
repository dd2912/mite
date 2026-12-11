#pragma once

#include <opencv2/core/types.hpp>

namespace mite::viewer
{
    inline constexpr const char *kWindow = "MITE viewer";

    enum class Action
    {
        Continue,
        Quit,
        Restart
    };

    class Window
    {
    public:
        explicit Window(cv::Size size);
        ~Window();
        Window(const Window &) = delete;
        Window &operator=(const Window &) = delete;

        Action pollAction();

    private:
        bool visibility_observed_{false};
        bool visibility_warning_{false};
    };
} // namespace mite::viewer
