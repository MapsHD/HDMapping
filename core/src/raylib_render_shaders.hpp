#pragma once

// GLSL source for ScanRenderer's point shader. Split out of raylib_render.cpp
// to keep the .cpp free of embedded shader text; included only there.
#include <RaylibWidgets/Shaders.h>

#include <string>

namespace raylib_render_shaders
{
    // vertexIntensity is per-point LAS/LAZ intensity, normalized to [0,1] per
    // scan at upload time (see ScanRenderer::rebuild). vertexPosition is
    // already world-space (rebuild() applies pc.m_pose before uploading), so
    // it doubles as the Elevation/Distance color modes' input with no extra
    // per-vertex data needed. colorMode selects between the flat per-scan
    // pointColor (0, the original app's only mode) and the ScanColorMode
    // gradients (1/2/3), matching the enum's Intensity/Elevation/Distance
    // ordering exactly (see ScanRenderer::draw()'s static_cast below).
    // model displaces the cached world-space points to the pose actually shown
    // (identity for a plain draw; a pose delta for drawCachedWithTransform() or
    // useInitialPose). It is applied before fragWorldPos, not folded into mvp, so
    // the intersection slab and the Elevation/Distance gradients follow the
    // displaced points instead of the pose they were cached at.
    // Points hidden by an intersection slab or the section view are dropped here
    // rather than with a fragment discard, so they are never rasterized.
    inline constexpr const char* kPointVS = R"(
#version 330
layout(location = 0) in vec3 vertexPosition;
layout(location = 1) in float vertexIntensity;
layout(location = 3) in vec4 vertexColor; // bound only for clouds with colours, read only by colorMode 5
uniform mat4 mvp;
uniform mat4 model;
uniform float pointSize;
// Intersection slabs around the world planes through the origin: xzOn/yzOn/xyOn are 0/1 (bool uniforms aren't
// portable pre-4.x), intersectionWidth is the half-width in world units. All off: no slab test.
uniform int xzOn;
uniform int yzOn;
uniform int xyOn;
uniform float intersectionWidth;
// Section view: a point is kept when dot(plane.xyz, p) + plane.w >= 0 for each plane.
uniform int clipPlaneCount;
uniform vec4 clipPlanes[6];
out float fragIntensity;
out vec3 fragRgb;
out vec3 fragWorldPos;

bool isShown(vec3 p)
{
    if (xzOn != 0 || yzOn != 0 || xyOn != 0)
    {
        bool inSlab = false;
        if (xzOn != 0 && abs(p.y) < intersectionWidth) inSlab = true;
        if (yzOn != 0 && abs(p.x) < intersectionWidth) inSlab = true;
        if (xyOn != 0 && abs(p.z) < intersectionWidth) inSlab = true;
        if (!inSlab) return false;
    }

    for (int i = 0; i < clipPlaneCount; ++i)
    {
        if (dot(clipPlanes[i].xyz, p) + clipPlanes[i].w < 0.0) return false;
    }
    return true;
}

void main()
{
    vec4 worldPos = model * vec4(vertexPosition, 1.0);
    gl_Position = mvp * worldPos;
    gl_PointSize = pointSize;
    fragIntensity = vertexIntensity;
    fragRgb = vertexColor.rgb;
    fragWorldPos = worldPos.xyz;

    // Behind the far plane, so the GPU clips the point before rasterization.
    if (!isShown(worldPos.xyz))
        gl_Position = vec4(0.0, 0.0, 2.0, 1.0);
}
)";

    // jet() is shared (raylib_widgets/Shaders.h) with camera_lidar_calibration's
    // and camera_lidar_trajectory_viewer's point shaders -- was byte-for-byte
    // duplicated here.
    inline const std::string kPointFS = std::string(R"(
#version 330
uniform vec4 pointColor;
uniform int colorMode;
uniform int colormap;
uniform float elevMin;
uniform float elevMax;
uniform vec3 distCenter;
uniform float distMax;
in float fragIntensity;
in vec3 fragRgb;
in vec3 fragWorldPos;
out vec4 finalColor;
)") + raylib_widgets::kColormapsGLSL +
        R"(
void main()
{
    if (colorMode == 1)
    {
        finalColor = vec4(applyColormap(colormap, fragIntensity), pointColor.a);
    }
    else if (colorMode == 2)
    {
        float range = max(elevMax - elevMin, 1e-6);
        finalColor = vec4(applyColormap(colormap, (fragWorldPos.z - elevMin) / range), pointColor.a);
    }
    else if (colorMode == 3)
    {
        float d = length(fragWorldPos - distCenter);
        finalColor = vec4(applyColormap(colormap, d / max(distMax, 1e-6)), pointColor.a);
    }
    else if (colorMode == 4)
    {
        // Flat color shaded by intensity. sqrt lifts the typically low-skewed intensity distribution;
        // the 0.35 floor keeps low-intensity points' hue visible.
        finalColor = vec4(pointColor.rgb * mix(0.35, 1.0, sqrt(fragIntensity)), pointColor.a);
    }
    else if (colorMode == 5)
    {
        finalColor = vec4(fragRgb, pointColor.a);
    }
    else
    {
        finalColor = pointColor;
    }
}
)";
} // namespace raylib_render_shaders
