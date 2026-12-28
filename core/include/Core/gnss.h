#pragma once

#include <Core/gnss_filter.h>
#include <Core/point_clouds.h>

#include <optional>
#include <set>
#include <string>
#include <vector>
namespace CRTs
{
    // List of supported CRTs:

    constexpr const char* PUWG92_ID = "PUWG92";
    constexpr const char* UTM_AUTO_ID = "UTM_AUTO";
    constexpr const char* WEBMERC_ID = "WebMercator";
    const std::set<std::string> SupportedCRTs{ PUWG92_ID, UTM_AUTO_ID, WEBMERC_ID };
} // namespace CRTs

class GNSS
{
public:
    struct GlobalPose
    {
        double timestamp = 0;
        double lat = 0; // WGS-84 Ellipsoid
        double lon = 0; // WGS-84 Ellipsoid
        double h_wgs84 = 0; // height above WGS-84 ellipsoid
        double undulation = 0;
        double alt = 0;
        double hdop = 0;
        double satelites_tracked = 0;
        double height = 0;
        double age = 0;
        double time = 0;
        double fix_quality = 0;
        double enu_x = 0; // ENU
        double enu_y = 0; // ENU
        double enu_z = 0; // ENU
        double dist_xy_along = 0;
        //! From the GSA sentence of the same epoch; empty if the log has none.
        std::optional<double> vdop;
        std::optional<double> pdop;
    };

    GNSS()
    {
        ;
    };
    ~GNSS()
    {
        ;
    };

    //! \brief Get available geoid models: the WGS84 ellipsoid and the *.gtx / *.tif grids in the working directory, its
    //! proj, share/proj and data/proj subfolders and the folder in HD_MAPPING_ASSETS
    //! \return vector of geoid model names (full paths of the grids)
    static std::vector<std::string> get_available_geoids();
    //! File name of `geoid` (one of get_available_geoids()) to store in a session or project, so it works on another
    //! machine; empty for the ellipsoid.
    static std::string geoid_file_name(const std::string& geoid);
    //! The get_available_geoids() entry with file name `file_name`; empty, after a warning, if this machine lacks it.
    static std::string find_geoid(const std::string& file_name);

    //! \brief Load GNSS data from file and converts to PUWG92
    //! \param input_file_names - vector of file names
    //! \param localize - if true, the data is moved to the first point
    bool load_data_from_gnss_and_convert_to_92(
        const std::vector<std::string>& input_file_names, Eigen::Vector3d& out_offset, bool localize = false);

    //! Load data from timestamped NMEA files (timestamp + NMEA sentence)
    //! \param input_file_names - vector of file names
    bool load_raw_data_from_nmea(const std::vector<std::string>& input_file_names);

    //! \brief Load *.GNSS files data from file without projection
    //! \param input_file_names - vector of file names
    //! \ return true if the data was loaded successfully, false otherwise
    bool load_raw_data_from_gnss(const std::vector<std::string>& input_file_names);

    //! Project the loaded GNSS data to Mercator projection using the WGS84 reference point
    bool project_to_mercator_projection();

    //! Project loaded WGS84 data to topocentric coordinates using the WGS84 reference point
    //! \see https://proj.org/en/stable/operations/conversions/topocentric.html
    bool project_using_proj();

    //! Project WGS84 points (latitude [deg], longitude [deg], ellipsoid height [m]) to the topocentric frame of
    //! project_using_proj(), with the same reference point. Returns an empty vector if PROJ fails.
    std::vector<Eigen::Vector3d> project_lla_using_proj(const std::vector<Eigen::Vector3d>& lla_points) const;

    //! Ellipsoid height of the topocentric origin that project_using_proj() uses.
    double topocentric_reference_height() const;

    //! Unproject points from the topocentric frame of project_lla_using_proj() to WGS84 (latitude [deg], longitude [deg],
    //! ellipsoid height [m]), with the same reference point. Returns an empty vector if PROJ fails.
    std::vector<Eigen::Vector3d> unproject_using_proj(const std::vector<Eigen::Vector3d>& pointcloud) const;

    double getGeoidSeparation(double lat_deg, double lon_deg, const std::string& geoidFile);

    //! Converts coordinate system
    //! \param llaPointcloud - pointcloud converted to LLA (WGS84)
    //! \targetCRT - target coordinate system e.g. PUWG92 or UTM
    //! \geoid - name of geoid/ellipsoid, empty for WG84 e
    std::vector<Eigen::Vector3d> CRTConvert(
        const std::vector<Eigen::Vector3d>& llaPointcloud, const std::string targetCRT, const std::string geoid);

    //! EPSG code of `targetCRT` (one of CRTs::SupportedCRTs) at WGS84 `lat_deg`, `lon_deg` (UTM_AUTO picks the zone
    //! there); 0 if unsupported.
    static int crtEpsgCode(const std::string& targetCRT, double lat_deg, double lon_deg);

    bool save_to_laz(const std::string& output_file_names, double offset_x, double offset_y, double offset_alt);

    std::vector<GlobalPose> gnss_poses;
    //! Which gnss_poses GNSS fusion uses.
    GnssFilter filter;
    //! True if `pose` passes `filter`.
    bool accepts(const GlobalPose& pose) const;
    struct FilterCounts
    {
        size_t accepted = 0;
        size_t without_vdop = 0;
        size_t with_hdop = 0;
        size_t invalid_dop = 0;
    };
    //! How many gnss_poses pass `filter`, have no VDOP, have an HDOP (an empty GGA field gives 0) and lack a valid
    //! HDOP or VDOP (GnssFilter::has_valid_dop()).
    FilterCounts count_filtered() const;
    //! GNSS fusion pairs a GNSS pose with a trajectory node or scan at most this far apart in time.
    static constexpr double max_time_difference_ns = 1e8; // 0.1 s
    //! Index of the local_trajectory node of `pc` that Pose Graph SLAM pairs with gnss_poses[index_gnss_pose]; empty if
    //! that pose fails `filter` or no node is within max_time_difference_ns of it.
    std::optional<size_t> matching_trajectory_node(const PointCloud& pc, size_t index_gnss_pose) const;
    // double offset_x = 0;
    // double offset_y = 0;
    // double offset_alt = 0;
    bool show_correspondences = false;

    double WGS84ReferenceLatitude = 0;
    double WGS84ReferenceLongitude = 0;
    double geoidSeparation = 0; //! Distance from WGS84 elipsoid to geoid at reference
    //! Geoid grid (get_available_geoids()) that heights are exported above in a CRS; empty for the ellipsoid.
    std::string geoid;
    bool setWGS84ReferenceFromFirstPose = true;
};
