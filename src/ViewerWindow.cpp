#include "mite/ViewerWindow.hpp"

#include <iostream>
#include <opencv2/highgui.hpp>

namespace mite::viewer
{
    Window::Window(cv::Size size)
    {
        cv::namedWindow(kWindow, cv::WINDOW_NORMAL | cv::WINDOW_KEEPRATIO | cv::WINDOW_GUI_NORMAL);
        cv::resizeWindow(kWindow, size.width, size.height);
    }

    Window::~Window()
    {
        // Some backends have already destroyed the window after a close click.
        try
        {
            cv::destroyAllWindows();
        }
        catch (const cv::Exception &)
        {
        }
    }

    Action Window::pollAction()
    {
        const auto key = cv::waitKey(1) & 0xff;
        if (key == 27 || key == 'q' || key == 'Q')
        {
            return Action::Quit;
        }

        try
        {
            const auto visible = cv::getWindowProperty(kWindow, cv::WND_PROP_VISIBLE);
            if (visible >= 1)
            {
                visibility_observed_ = true;
            }
            else if (visibility_observed_)
            {
                return Action::Quit;
            }
            else if (visible < 0 && !visibility_warning_)
            {
                // GTK and Wayland builds can return -1 for an unsupported property.
                // A window may also report 0 while it is still being mapped.
                std::cerr << "mite_viewer: OpenCV cannot report window visibility; use Esc / Q to quit.\n";
                visibility_warning_ = true;
            }
        }
        catch (const cv::Exception &error)
        {
            // Qt may destroy its GUI receiver when the last window is closed.
            if (visibility_observed_ && error.code == cv::Error::StsNullPtr)
            {
                return Action::Quit;
            }
            throw;
        }

        if (key == 'f' || key == 'F')
        {
            const auto fullscreen = cv::getWindowProperty(kWindow, cv::WND_PROP_FULLSCREEN);
            if (fullscreen >= 0)
            {
                cv::setWindowProperty(kWindow, cv::WND_PROP_FULLSCREEN,
                                      fullscreen == cv::WINDOW_FULLSCREEN ? cv::WINDOW_NORMAL
                                                                          : cv::WINDOW_FULLSCREEN);
            }
            else
            {
                std::cerr << "mite_viewer: Fullscreen is unavailable with this OpenCV GUI backend.\n";
            }
        }
        return key == 'r' || key == 'R' ? Action::Restart : Action::Continue;
    }
} // namespace mite::viewer
