#pragma once

namespace raylib_widgets
{
    //! "Additive rendering" on/off item for a View menu.
    void additiveRenderingMenuItem(bool& enabled);

    //! "Additive rendering" section for a Settings window: the on/off switch and, while it is on, its options.
    //! @param frames number of frames until all points are shown, 1 to max_frames
    //! @param first_frame_percent share of the points drawn in the first frame, 1 to max_first_frame_percent
    void additiveRenderingSettings(bool& enabled, int& frames, int max_frames, int& first_frame_percent, int max_first_frame_percent);
} // namespace raylib_widgets
