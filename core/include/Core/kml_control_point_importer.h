#pragma once

#include <Core/control_point_importer.h>

//! Reads GCPs/CPs from the point placemarks of KML and KMZ files. The altitude is read as the WGS84 ellipsoid height,
//! as RTK apps (e.g. SW Maps) write it; Google Earth writes 0. A point is named by its SW Maps remarks if it has any, else by its placemark
//! name; a remark already used in the file gets the placemark name appended, so that no point is skipped as a duplicate.
class KmlControlPointImporter final : public ControlPointImporter
{
public:
    std::string formatName() const override;
    std::vector<std::string> extensions() const override;
    std::optional<std::vector<ImportedControlPoint>> read(const std::filesystem::path& path) const override;
};
