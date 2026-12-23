#pragma once

#include <Core/raylib_render.hpp>

#include <cstddef>
#include <functional>
#include <vector>

//! Draws the point clouds progressively: one part of the points per frame, added to an off-screen image (color and
//! depth) until all parts are in it. The finished image is then reused, so a still view costs almost nothing. The
//! image restarts as soon as anything it depends on changes.
class CloudAccumulator
{
public:
    static constexpr int kMaxFrames = 60;
    static constexpr int kMaxFirstFramePercent = 25;

    //! Off: render() draws all points in every frame.
    bool enabled = true;
    //! Number of frames until all points are in the image, 1 to kMaxFrames. Small clouds and high decimation need fewer.
    int frames = 30;
    //! Share of the points drawn in the first frame, 1 to kMaxFirstFramePercent; the other frames share the rest. This is
    //! what stays visible while the view keeps changing. Ignored if `frames` is 1.
    int first_frame_percent = 10;

    CloudAccumulator() = default;
    CloudAccumulator(const CloudAccumulator&) = delete;
    CloudAccumulator& operator=(const CloudAccumulator&) = delete;

    //! Draws the next part, if any is missing, and copies the image into the current frame, depth tested. Call with
    //! the default framebuffer bound and the 3D matrices set.
    //! @param state every value the image depends on (poses, colors, point size, ...) except the 3D matrices and the
    //! frame size, which are handled here; a change restarts the image
    //! @param points number of points of all drawn clouds, before decimation
    //! @param decimate only every n-th point is drawn
    //! @param draw draws the given part of all clouds
    void render(std::vector<double> state, size_t points, int decimate, const std::function<void(PointPart)>& draw);

    static void appendPose(std::vector<double>& state, const Eigen::Affine3d& pose);

    //! Frees the GPU objects; call while the GL context exists.
    void release();

private:
    bool resize(int width, int height);
    void releaseImage();
    void composite();

    std::vector<double> state_;
    int frame_ = 0; //!< frames drawn into the image so far
    int drawn_slices_ = 0;
    int width_ = 0;
    int height_ = 0;
    unsigned int framebuffer_ = 0;
    unsigned int color_ = 0;
    unsigned int depth_ = 0;
    unsigned int vao_ = 0; //!< empty; a core profile needs one bound to draw
    Shader shader_{};
};
