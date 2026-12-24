#pragma once

//! Christmas easter egg: snow falls over the step 1 window from 24 December to 1 January (local time), with
//! "Merry Christmas", or "Happy New Year" on 1 January.
//! Set HDMAPPING_LET_IT_SNOW=1 to see it on any other day. N stops and restarts it. Follows window resizes and
//! fullscreen. Draws only on ImGui's foreground draw list, so it never touches the 3D view, the processing or its
//! results.
class ChristmasSnow
{
public:
    //! Draws one frame of snow; call between rlImGuiBegin() and rlImGuiEnd(). Does nothing outside the season.
    void draw();

private:
    //! x and y are fractions of the window; radius in pixels, speed in pixels per second
    struct Flake
    {
        float x, y, radius, speed, phase;
    };
    static constexpr int kMaxFlakes = 1000;

    bool initialized = false;
    const char* greeting = nullptr; //!< set when in season (or forced by the environment variable)
    bool snowing = true; //!< toggled with N
    Flake flakes[kMaxFlakes]{};
};
