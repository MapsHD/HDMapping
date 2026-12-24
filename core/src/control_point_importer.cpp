#include <Core/control_point_importer.h>
#include <Core/kml_control_point_importer.h>

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cctype>

std::optional<ProjectedControlPoints> ControlPointImporter::load(
    const std::filesystem::path& path, GNSS& gnss, const Eigen::Vector3d& offset) const
{
    auto points = read(path);
    if (!points)
        return std::nullopt;
    if (points->empty())
    {
        spdlog::warn("No points in '{}'", path.string());
        return std::nullopt;
    }
    if (std::all_of(
            points->begin(),
            points->end(),
            [](const ImportedControlPoint& p)
            {
                return p.ellipsoid_height_m == 0.0;
            }))
        spdlog::warn("Every height in '{}' is 0: the file may have no heights (e.g. Google Earth). Set Z by hand", path.string());

    if (gnss.WGS84ReferenceLatitude == 0.0 && gnss.WGS84ReferenceLongitude == 0.0)
    {
        gnss.WGS84ReferenceLatitude = points->front().latitude_deg;
        gnss.WGS84ReferenceLongitude = points->front().longitude_deg;
        gnss.setWGS84ReferenceFromFirstPose = false;
        spdlog::info(
            "No WGS84 reference yet: set it from point '{}' (lat {:.8f}, lon {:.8f})",
            points->front().name,
            gnss.WGS84ReferenceLatitude,
            gnss.WGS84ReferenceLongitude);
    }

    std::vector<Eigen::Vector3d> lla;
    for (const auto& p : *points)
        lla.emplace_back(p.latitude_deg, p.longitude_deg, p.ellipsoid_height_m);
    const auto enu = gnss.project_lla_using_proj(lla);
    if (enu.size() != lla.size())
    {
        spdlog::error("Can't project the points of '{}' to the session frame (PROJ failed)", path.string());
        return std::nullopt;
    }

    ProjectedControlPoints result;
    result.points = std::move(*points);
    for (const auto& e : enu)
        result.positions.push_back(e - offset);
    return result;
}

const std::vector<std::unique_ptr<ControlPointImporter>>& controlPointImporters()
{
    static const std::vector<std::unique_ptr<ControlPointImporter>> importers = []
    {
        std::vector<std::unique_ptr<ControlPointImporter>> list;
        list.push_back(std::make_unique<KmlControlPointImporter>());
        return list;
    }();
    return importers;
}

const ControlPointImporter* findControlPointImporter(const std::filesystem::path& path)
{
    std::string ext = path.extension().string();
    std::transform(
        ext.begin(),
        ext.end(),
        ext.begin(),
        [](unsigned char c)
        {
            return static_cast<char>(std::tolower(c));
        });
    for (const auto& importer : controlPointImporters())
    {
        const auto extensions = importer->extensions();
        if (std::find(extensions.begin(), extensions.end(), ext) != extensions.end())
            return importer.get();
    }
    return nullptr;
}

std::vector<std::string> controlPointFileFilter()
{
    std::vector<std::string> per_format;
    std::string all_patterns;
    for (const auto& importer : controlPointImporters())
    {
        std::string patterns;
        for (const auto& ext : importer->extensions())
            patterns += (patterns.empty() ? "*" : " *") + ext;
        per_format.push_back(importer->formatName() + " (" + patterns + ")");
        per_format.push_back(patterns);
        all_patterns += (all_patterns.empty() ? "" : " ") + patterns;
    }
    std::vector<std::string> filter{ "GCP/CP files (" + all_patterns + ")", all_patterns };
    if (controlPointImporters().size() > 1)
        filter.insert(filter.end(), per_format.begin(), per_format.end());
    filter.push_back("All files");
    filter.push_back("*");
    return filter;
}

std::optional<ProjectedControlPoints> loadProjectedControlPoints(
    const std::filesystem::path& path, GNSS& gnss, const Eigen::Vector3d& offset)
{
    const ControlPointImporter* importer = findControlPointImporter(path);
    if (!importer)
    {
        spdlog::error("No GCP/CP importer for '{}'", path.string());
        return std::nullopt;
    }
    return importer->load(path, gnss, offset);
}
