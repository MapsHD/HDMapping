#include <Core/kml_control_point_importer.h>
#include <Core/kml_placemarks.h>

#include <spdlog/spdlog.h>

std::string KmlControlPointImporter::formatName() const
{
    return "Google Earth";
}

std::vector<std::string> KmlControlPointImporter::extensions() const
{
    return { ".kmz", ".kml" };
}

std::optional<std::vector<ImportedControlPoint>> KmlControlPointImporter::read(const std::filesystem::path& path) const
{
    const auto placemarks = kml::load_point_placemarks(path);
    if (!placemarks)
    {
        spdlog::error("Can't read KML/KMZ file '{}'", path.string());
        return std::nullopt;
    }
    std::vector<ImportedControlPoint> points;
    for (const auto& p : *placemarks)
        points.push_back(ImportedControlPoint{ p.name, p.latitude_deg, p.longitude_deg, p.altitude_m });
    return points;
}
