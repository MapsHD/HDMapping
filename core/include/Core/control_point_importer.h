#pragma once

#include <Core/gnss.h>

#include <Eigen/Core>

#include <filesystem>
#include <memory>
#include <optional>
#include <string>
#include <vector>

//! A named WGS84 point read from a GCP/CP file, e.g. surveyed with RTK.
struct ImportedControlPoint
{
    std::string name;
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    double ellipsoid_height_m = 0.0; //!< Height above the WGS84 ellipsoid
};

//! Points of a GCP/CP file and their positions in the topocentric (ENU) frame of a GNSS.
struct ProjectedControlPoints
{
    std::vector<ImportedControlPoint> points;
    std::vector<Eigen::Vector3d> positions; //!< East, north and up [m] of each point, minus the offset
};

//! Reads GCPs/CPs from one file format. A format derives from it, implements read() and is added to
//! controlPointImporters(); steps 2 and 3 then accept its files.
class ControlPointImporter
{
public:
    virtual ~ControlPointImporter() = default;

    //! Format name for messages and file dialogs, e.g. "Google Earth".
    virtual std::string formatName() const = 0;
    //! Lower-case file extensions with the dot, e.g. ".kmz".
    virtual std::vector<std::string> extensions() const = 0;
    //! Reads the named points of `path`. Returns std::nullopt, after logging why, if the file can't be read.
    virtual std::optional<std::vector<ImportedControlPoint>> read(const std::filesystem::path& path) const = 0;

    //! Reads `path` and projects its points with `gnss`. The first source to set the WGS84 reference keeps it: if
    //! `gnss` has none yet, the first point becomes it and a later GNSS load keeps it. Returns std::nullopt, after
    //! logging why, if the file can't be read, holds no point or PROJ fails.
    std::optional<ProjectedControlPoints> load(
        const std::filesystem::path& path, GNSS& gnss, const Eigen::Vector3d& offset = Eigen::Vector3d::Zero()) const;
};

//! Every supported GCP/CP file format.
const std::vector<std::unique_ptr<ControlPointImporter>>& controlPointImporters();

//! The importer for the extension of `path` (case ignored), or nullptr if no format reads it.
const ControlPointImporter* findControlPointImporter(const std::filesystem::path& path);

//! File dialog filter with every supported format, then each format, then all files.
std::vector<std::string> controlPointFileFilter();

//! findControlPointImporter() and ControlPointImporter::load(); logs and returns std::nullopt for an unsupported file.
std::optional<ProjectedControlPoints> loadProjectedControlPoints(
    const std::filesystem::path& path, GNSS& gnss, const Eigen::Vector3d& offset = Eigen::Vector3d::Zero());
