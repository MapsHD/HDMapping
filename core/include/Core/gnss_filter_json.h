#pragma once

#include <Core/gnss_filter.h>

#include <nlohmann/json.hpp>

//! The filter as the "gnss_filter" session JSON object; a gate that is off is left out. Kept apart from gnss_filter.h
//! so that tools without nlohmann/json can include gnss.h.
nlohmann::json gnss_filter_to_json(const GnssFilter& filter);

//! Reads gnss_filter_to_json() output; missing keys keep the GnssFilter defaults.
GnssFilter gnss_filter_from_json(const nlohmann::json& j);
