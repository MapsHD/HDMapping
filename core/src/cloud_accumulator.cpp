#include <Core/cloud_accumulator.hpp>

#include "external/glad.h"
#include "raymath.h"
#include "rlgl.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <numeric>
#include <utility>

namespace
{
    //! Each frame draws at least about this many points, so small clouds don't get sparse for no gain.
    constexpr size_t kMinPointsPerFrame = 1'000'000;
    //! Drivers may limit the vertex attribute stride to 2048 bytes: 128 of ScanRenderer's 16-byte vertices.
    constexpr int kMaxVertexStep = 128;

    // One triangle that covers the whole viewport.
    constexpr const char* kCompositeVS = R"(
#version 330
void main()
{
    vec2 corner = vec2((gl_VertexID == 1) ? 3.0 : -1.0, (gl_VertexID == 2) ? 3.0 : -1.0);
    gl_Position = vec4(corner, 0.0, 1.0);
}
)";

    // Writes the points' depth too, so lines and trajectories are hidden by the points in front of them.
    constexpr const char* kCompositeFS = R"(
#version 330
uniform sampler2D colorImage;
uniform sampler2D depthImage;
out vec4 finalColor;
void main()
{
    ivec2 pixel = ivec2(gl_FragCoord.xy);
    float depth = texelFetch(depthImage, pixel, 0).r;
    if (depth >= 1.0) discard; // no point here
    gl_FragDepth = depth;
    finalColor = vec4(texelFetch(colorImage, pixel, 0).rgb, 1.0);
}
)";

    // Bitwise, so a NaN pose doesn't restart the image every frame.
    bool sameState(const std::vector<double>& a, const std::vector<double>& b)
    {
        return a.size() == b.size() && (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(double)) == 0);
    }

    // Step for visiting all slices in an order that spreads any first few of them evenly (golden ratio). Neighbouring
    // slices hold neighbouring points, so drawing them in sequence would leave clumps and gaps.
    int sliceStep(int slices)
    {
        int step = std::max(1, static_cast<int>(std::lround(slices * 0.618)));
        while (std::gcd(step, slices) != 1)
            step++;
        return step;
    }
} // namespace

void CloudAccumulator::appendPose(std::vector<double>& state, const Eigen::Affine3d& pose)
{
    state.insert(state.end(), pose.data(), pose.data() + 16);
}

void CloudAccumulator::render(std::vector<double> state, size_t points, int decimate, const std::function<void(PointPart)>& draw)
{
    // Lines queued so far belong to the frame, not to the image.
    rlDrawRenderBatchActive();

    if (!enabled)
    {
        releaseImage();
        draw(PointPart{});
        return;
    }

    decimate = std::max(1, decimate);
    // The points are split into interleaved slices: some in the first frame, the rest spread over the other frames.
    const int slices = std::max(1, kMaxVertexStep / decimate);
    const size_t useful_frames = points / decimate / kMinPointsPerFrame + 1;
    const int frame_count = static_cast<int>(std::min<size_t>(useful_frames, std::min(std::clamp(frames, 1, kMaxFrames), slices)));
    const double first_share =
        std::max(std::clamp(first_frame_percent, 1, kMaxFirstFramePercent) / 100.0, 1.0 / static_cast<double>(useful_frames));
    const int first_slices = frame_count == 1 ? slices : std::clamp(static_cast<int>(std::lround(slices * first_share)), 1, slices);

    const float16 mvp = MatrixToFloatV(MatrixMultiply(rlGetMatrixModelview(), rlGetMatrixProjection()));
    state.insert(state.end(), mvp.v, mvp.v + 16);
    state.push_back(decimate);
    state.push_back(frame_count);
    state.push_back(first_slices);

    const int width = GetRenderWidth();
    const int height = GetRenderHeight();
    const bool resized = width != width_ || height != height_;
    if (resized && !resize(width, height))
    {
        draw(PointPart{});
        return;
    }

    if (resized || !sameState(state, state_))
    {
        state_ = std::move(state);
        frame_ = 0;
        drawn_slices_ = 0;
    }

    if (drawn_slices_ < slices)
    {
        const int target = frame_ == 0 ? first_slices : first_slices + (slices - first_slices) * frame_ / (frame_count - 1);

        rlEnableFramebuffer(framebuffer_);
        if (frame_ == 0)
        {
            rlClearColor(0, 0, 0, 0);
            rlClearScreenBuffers();
        }
        if (target - drawn_slices_ == slices)
        {
            draw(PointPart{});
        }
        else
        {
            const int step = sliceStep(slices);
            for (int i = drawn_slices_; i < target; i++)
                draw(PointPart{ i * step % slices, slices });
        }
        rlDisableFramebuffer();
        drawn_slices_ = target;
        frame_++;
    }

    composite();
}

void CloudAccumulator::composite()
{
    rlEnableShader(shader_.id);
    rlActiveTextureSlot(1);
    rlEnableTexture(depth_);
    rlActiveTextureSlot(0);
    rlEnableTexture(color_);
    const int color_slot = 0;
    const int depth_slot = 1;
    rlSetUniform(rlGetLocationUniform(shader_.id, "colorImage"), &color_slot, RL_SHADER_UNIFORM_INT, 1);
    rlSetUniform(rlGetLocationUniform(shader_.id, "depthImage"), &depth_slot, RL_SHADER_UNIFORM_INT, 1);

    rlEnableVertexArray(vao_);
    rlDrawVertexArray(0, 3);
    rlDisableVertexArray();

    rlActiveTextureSlot(1);
    rlDisableTexture();
    rlActiveTextureSlot(0);
    rlDisableTexture();
    rlDisableShader();
}

bool CloudAccumulator::resize(int width, int height)
{
    releaseImage();
    if (width <= 0 || height <= 0)
    {
        return false;
    }

    if (vao_ == 0)
    {
        vao_ = rlLoadVertexArray();
        shader_ = LoadShaderFromMemory(kCompositeVS, kCompositeFS);
    }

    color_ = rlLoadTexture(nullptr, width, height, RL_PIXELFORMAT_UNCOMPRESSED_R8G8B8A8, 1);

    // Not rlLoadTextureDepth(): it leaves the precision to the driver, which may pick 16 bits.
    glGenTextures(1, &depth_);
    glBindTexture(GL_TEXTURE_2D, depth_);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_DEPTH_COMPONENT32F, width, height, 0, GL_DEPTH_COMPONENT, GL_FLOAT, nullptr);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glBindTexture(GL_TEXTURE_2D, 0);

    framebuffer_ = rlLoadFramebuffer();
    rlFramebufferAttach(framebuffer_, color_, RL_ATTACHMENT_COLOR_CHANNEL0, RL_ATTACHMENT_TEXTURE2D, 0);
    rlFramebufferAttach(framebuffer_, depth_, RL_ATTACHMENT_DEPTH, RL_ATTACHMENT_TEXTURE2D, 0);
    const bool complete = rlFramebufferComplete(framebuffer_);
    rlDisableFramebuffer();

    if (!complete)
    {
        TraceLog(LOG_WARNING, "CloudAccumulator: framebuffer incomplete, drawing all points every frame");
        releaseImage();
        return false;
    }

    width_ = width;
    height_ = height;
    return true;
}

void CloudAccumulator::releaseImage()
{
    if (framebuffer_ != 0)
    {
        rlUnloadFramebuffer(framebuffer_); // also deletes the attached depth texture
        rlUnloadTexture(color_);
    }
    framebuffer_ = color_ = depth_ = 0;
    width_ = height_ = 0;
}

void CloudAccumulator::release()
{
    releaseImage();
    if (vao_ != 0)
    {
        rlUnloadVertexArray(vao_);
        UnloadShader(shader_);
        vao_ = 0;
    }
    state_.clear();
}
