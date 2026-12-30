#pragma once

#include <Core/point_cloud.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <vector>

//! RGB of a cloud's points for a LAS/LAZ export: the cloud's own colours or, when it has none, grey from its intensity.
//! Holds a reference to the cloud.
class CloudRgb
{
public:
    explicit CloudRgb(const PointCloud& pc)
        : pc_(pc)
        , has_colors_(pc.has_colors())
    {
        if (!has_colors_ && !pc.intensities.empty())
        {
            const auto [lowest, highest] = std::minmax_element(pc.intensities.begin(), pc.intensities.end());
            min_ = *lowest;
            range_ = std::max(1.0f, static_cast<float>(*highest) - min_);
        }
    }

    std::array<uint8_t, 3> at(size_t i) const
    {
        if (has_colors_)
            return pc_.colors[i];
        const float intensity = i < pc_.intensities.size() ? (static_cast<float>(pc_.intensities[i]) - min_) / range_ : 0.0f;
        // Same shading as ScanColorMode::FlatIntensity, for white
        const auto grey = static_cast<uint8_t>(std::lround(255.0f * (0.35f + 0.65f * std::sqrt(intensity))));
        return { grey, grey, grey };
    }

private:
    const PointCloud& pc_;
    bool has_colors_ = false;
    float min_ = 0.0f;
    float range_ = 1.0f;
};

//! True when a visible cloud has colours.
inline bool any_visible_colors(const std::vector<PointCloud>& clouds)
{
    return std::any_of(
        clouds.begin(),
        clouds.end(),
        [](const PointCloud& pc)
        {
            return pc.visible && pc.has_colors();
        });
}
