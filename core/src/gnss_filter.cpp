#include <pch/pch.h>

#include <Core/gnss_filter_json.h>

bool GnssFilter::needs_dop() const
{
    return max_hdop || max_vdop || dop_scaling;
}

bool GnssFilter::has_valid_dop(double hdop, const std::optional<double>& vdop)
{
    return hdop > 0 && vdop && *vdop > 0;
}

bool GnssFilter::accepts(int fix_quality, double hdop, const std::optional<double>& vdop) const
{
    if (!accepted_fix_quality.contains(fix_quality))
        return false;
    if (needs_dop() && !has_valid_dop(hdop, vdop))
        return false;
    if (max_hdop && hdop > *max_hdop)
        return false;
    if (max_vdop && *vdop > *max_vdop)
        return false;
    return true;
}

GnssFilter::Weights GnssFilter::weights(double hdop, const std::optional<double>& vdop, double unscaled_weight) const
{
    if (!dop_scaling || !has_valid_dop(hdop, vdop))
        return { unscaled_weight, unscaled_weight };
    const double sigma_horizontal = dop_scaling->horizontal_m * hdop;
    const double sigma_vertical = dop_scaling->vertical_m * *vdop;
    return { 1.0 / (sigma_horizontal * sigma_horizontal), 1.0 / (sigma_vertical * sigma_vertical) };
}

nlohmann::json gnss_filter_to_json(const GnssFilter& filter)
{
    nlohmann::json j;
    j["accepted_fix_quality"] = filter.accepted_fix_quality;
    if (filter.max_hdop)
        j["max_hdop"] = *filter.max_hdop;
    if (filter.max_vdop)
        j["max_vdop"] = *filter.max_vdop;
    if (filter.dop_scaling)
        j["dop_scaling"] = { { "horizontal_m", filter.dop_scaling->horizontal_m }, { "vertical_m", filter.dop_scaling->vertical_m } };
    return j;
}

GnssFilter gnss_filter_from_json(const nlohmann::json& j)
{
    GnssFilter filter;
    if (j.contains("accepted_fix_quality"))
        filter.accepted_fix_quality = j["accepted_fix_quality"].get<std::set<int>>();
    if (j.contains("max_hdop"))
        filter.max_hdop = j["max_hdop"].get<double>();
    if (j.contains("max_vdop"))
        filter.max_vdop = j["max_vdop"].get<double>();
    if (j.contains("dop_scaling"))
    {
        const GnssFilter::DopScaling defaults;
        const auto& s = j["dop_scaling"];
        filter.dop_scaling =
            GnssFilter::DopScaling{ s.value("horizontal_m", defaults.horizontal_m), s.value("vertical_m", defaults.vertical_m) };
    }
    return filter;
}
