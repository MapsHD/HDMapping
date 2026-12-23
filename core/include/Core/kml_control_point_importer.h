#pragma once

#include <Core/control_point_importer.h>

//! Reads GCPs/CPs from the point placemarks of Google Earth KML and KMZ files. KML heights are ignored (Google Earth
//! clamps them to the ground).
class KmlControlPointImporter final : public ControlPointImporter
{
public:
    std::string formatName() const override;
    std::vector<std::string> extensions() const override;
    std::optional<std::vector<ImportedControlPoint>> read(const std::filesystem::path& path) const override;
};
