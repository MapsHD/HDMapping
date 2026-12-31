#pragma once

#include <optional>
#include <set>

//! Decides which GNSS measurements take part in GNSS fusion, by solution type (GGA fix quality) and by HDOP/VDOP, and
//! how much each one weighs. Rejected measurements stay loaded; they are only left out of the optimization.
struct GnssFilter
{
    //! Observation sigmas proportional to DOP: sigma = range error * DOP (DOP is unitless).
    struct DopScaling
    {
        double horizontal_m = 10.0; //!< range error for x and y: sigma_xy = horizontal_m * HDOP [m]
        double vertical_m = 10.0; //!< range error for z: sigma_z = vertical_m * VDOP [m]
    };

    //! GGA fix quality codes that are accepted: 1 single, 2 DGPS, 4 RTK fixed, 5 RTK float (0 is an invalid fix).
    std::set<int> accepted_fix_quality{ 1, 2, 4, 5 };
    //! Largest accepted HDOP; empty turns the gate off.
    std::optional<double> max_hdop;
    //! Largest accepted VDOP; empty turns the gate off.
    std::optional<double> max_vdop;
    //! Weights from DOP; empty keeps one weight for every measurement.
    std::optional<DopScaling> dop_scaling;

    //! True while a DOP gate or DOP scaling is on: measurements without a valid HDOP and VDOP are then rejected.
    bool needs_dop() const;
    //! True if HDOP and VDOP are both present and positive.
    static bool has_valid_dop(double hdop, const std::optional<double>& vdop);
    //! True if a measurement with these values passes every gate.
    bool accepts(int fix_quality, double hdop, const std::optional<double>& vdop) const;

    struct Weights
    {
        double horizontal; //!< weight of the x and y residuals
        double vertical; //!< weight of the z residual
    };
    //! Observation weights (1 / sigma^2) of an accepted measurement: from dop_scaling if set, else `unscaled_weight`.
    Weights weights(double hdop, const std::optional<double>& vdop, double unscaled_weight) const;
};
