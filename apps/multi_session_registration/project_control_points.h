#pragma once

#include "session_store.h"

#include <Eigen/Core>

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

//! Origin of the project's local ENU frame in WGS84, on the ellipsoid (height 0), as in step 2's KMZ import. The ground
//! truth session and every GCP and CP of the project are expressed in this frame. Unset until the first KMZ/KML import
//! (its first placemark) or until typed by hand.
struct Georeference
{
    bool is_set = false;
    double latitude_deg = 0.0;
    double longitude_deg = 0.0;
    //! Geoid grid (GNSS::get_available_geoids()) that heights are exported above in a CRS; empty for the ellipsoid.
    std::string geoid;

    //! WGS84 (latitude [deg], longitude [deg], ellipsoid height [m]) of an ENU point; none if unset or PROJ fails.
    std::optional<Eigen::Vector3d> toWgs84(const Eigen::Vector3d& enu) const;
    //! toWgs84() of many points at once; empty if unset or PROJ fails.
    std::vector<Eigen::Vector3d> toWgs84(const std::vector<Eigen::Vector3d>& enu) const;
};

//! Trajectory node `node` of scan `scan` of session `session`.
struct NodeLink
{
    SessionID session = InvalidSessionID;
    int scan = -1;
    int node = -1;

    bool operator==(const NodeLink& other) const = default;
};

//! Point `local` in the frame of scan `scan` of session `session`.
struct PointLink
{
    SessionID session = InvalidSessionID;
    int scan = -1;
    Eigen::Vector3d local = Eigen::Vector3d::Zero();

    bool operator==(const PointLink& other) const = default;
};

//! Ground control point of the project: a surveyed ground position the operator stood on, possibly several times. Each
//! link is a trajectory node recorded there; the lidar is lidar_height_above_ground above the point.
struct ProjectGcp
{
    std::string name;
    Eigen::Vector3d position = Eigen::Vector3d::Zero(); //!< Ground position in the project's ENU frame [m]
    Eigen::Vector3d sigma{ 0.1, 0.1, 0.1 }; //!< Standard deviation of position [m]
    double lidar_height_above_ground = 0.15;
    std::vector<NodeLink> links;
};

//! Control point of the project: a surveyed position seen in the point clouds, possibly in several scans. Each link is
//! the point picked in one scan.
struct ProjectCp
{
    std::string name;
    Eigen::Vector3d position = Eigen::Vector3d::Zero(); //!< Target position in the project's ENU frame [m]
    Eigen::Vector3d sigma{ 0.1, 0.1, 0.1 }; //!< Standard deviation of position [m]
    bool is_z_0 = false; //!< Constrain only the height, to 0 (as step 2's "is_z_0")
    std::vector<PointLink> links;
};

//! Difference between where a link is now and where its GCP or CP says it should be.
struct LinkResidual
{
    bool is_gcp = true;
    size_t point = 0; //!< Index into gcps or cps
    size_t link = 0; //!< Index into the point's links
    Eigen::Vector3d delta = Eigen::Vector3d::Zero(); //!< Link position minus target [m]; z only for an is_z_0 CP
    //! True if a component of delta is more than 3 sigma.
    bool is_outlier = false;
};

//! The project's georeference, GCPs and CPs. Saved in the project file (.mjp).
class ProjectControlPoints
{
public:
    Georeference georeference;
    std::vector<ProjectGcp> gcps;
    std::vector<ProjectCp> cps;

    bool empty() const
    {
        return gcps.empty() && cps.empty();
    }

    //! Adds the points of a GCP/CP file as unlinked GCPs (`as_gcp`) or CPs, with sigma `sigma_xy` on every axis. Sets the
    //! georeference from the first placemark if unset. Names already in that list are skipped. Returns the number added, or
    //! none if the file can't be read or projected.
    std::optional<int> importKml(const std::filesystem::path& path, bool as_gcp, double sigma_xy, double lidar_height_above_ground);

    //! Drops the links to session `id`, e.g. when it is removed from the project.
    void removeLinksTo(SessionID id);

    //! Residuals of the links to loaded sessions, in the order of gcps then cps.
    std::vector<LinkResidual> residuals(const SessionStore& sessions) const;
    //! RMS of the residual norms of the links of GCP (`is_gcp`) or CP `point`; -1 if it has no links to loaded sessions.
    static double rmsResidual(const std::vector<LinkResidual>& residuals, bool is_gcp, size_t point);

    //! Writes every GCP and CP with ENU and WGS84 coordinates and the RMS residual of its links (CSV). False if the file
    //! can't be written.
    bool exportCsv(const std::filesystem::path& path, const SessionStore& sessions) const;
};

//! World position of a link; none if its session is not loaded or the scan or node does not exist.
std::optional<Eigen::Vector3d> linkWorld(const NodeLink& link, const SessionStore& sessions);
std::optional<Eigen::Vector3d> linkWorld(const PointLink& link, const SessionStore& sessions);

//! Name for a new point: `prefix` followed by the first number not yet used by a GCP or CP.
std::string uniquePointName(const ProjectControlPoints& points, const std::string& prefix);
