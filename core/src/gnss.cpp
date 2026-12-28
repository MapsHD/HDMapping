#include <pch/pch.h>

#include <Core/gnss.h>
#include <Core/nmea.h>

#include <WGS84toCartesian/WGS84toCartesian.hpp>
#include <wgs84_do_puwg92/wgs84_do_puwg92.h>

#include <cstdlib>
#include <laszip/laszip_api.h>
#include <proj.h>
#include <spdlog/spdlog.h>
const std::string Elipsooid = "WGS84Ellipsoid";

// path to find
const std::vector<std::string> PathCandidate{
    std::filesystem::current_path().string(),
    std::filesystem::current_path().string() + "/proj",
    std::filesystem::current_path().string() + "/share/proj",
    std::filesystem::current_path().string() + "/data/proj",
    "/usr/local/share/proj",
    "/usr/share/proj",
    "C:/HDMapping",
};

std::vector<std::string> GNSS::get_available_geoids()
{
    std::set<std::string> unique;
    unique.insert(Elipsooid);

    // Respect HD_MAPPING_PROJ environment variable if set. It can point to a directory
    // containing geoid grid files (*.gtx, *.tif). If present, search it first.
    std::vector<std::string> paths = PathCandidate;
    const char* env_proj = std::getenv("HD_MAPPING_ASSETS");
    if (env_proj && std::string(env_proj).size() > 0)
    {
        // insert at front so user-specified path is searched first
        paths.insert(paths.begin(), std::string(env_proj));
        std::cout << "HD_MAPPING_ASSETS set: " << env_proj << std::endl;
    }

    for (const auto& path : paths)
    {
        std::filesystem::path proj_path(path);
        std::error_code ec;
        if (std::filesystem::exists(proj_path, ec) && !ec)
        {
            std::filesystem::directory_iterator dir_it(proj_path, ec);
            if (ec)
            {
                std::cerr << "cannot open directory " << proj_path << ": " << ec.message() << std::endl;
                continue;
            }
            for (; dir_it != std::filesystem::directory_iterator(); dir_it.increment(ec))
            {
                if (ec)
                {
                    std::cerr << "error iterating directory " << proj_path << ": " << ec.message() << std::endl;
                    break;
                }
                const auto& entry = *dir_it;
                // .gtx, or GeoTIFF as PROJ's CDN (cdn.proj.org) distributes grids.
                const auto ext = entry.path().extension();
                if (entry.is_regular_file(ec) && !ec && (ext == ".gtx" || ext == ".tif"))
                {
                    std::cout << "found geoid model: " << entry.path().string() << std::endl;
                    unique.insert(entry.path().string());
                }
            }
        }
    }

    return std::vector<std::string>(unique.begin(), unique.end());
}

#include <spdlog/spdlog.h>

inline void split(std::string& str, char delim, std::vector<std::string>& out)
{
    size_t start;
    size_t end = 0;

    while ((start = str.find_first_not_of(delim, end)) != std::string::npos)
    {
        end = str.find(delim, start);
        out.push_back(str.substr(start, end - start));
    }
}

bool GNSS::load_data_from_gnss_and_convert_to_92(
    const std::vector<std::string>& input_file_names, Eigen::Vector3d& out_offset, bool localize)
{
    // 54651848940 5156.43798828125 2009.1610107421875 122.1999969482421875 1.25 8 35.799999237060546875 nan 14:51:42 1
    // timestamp lat lon alt hdop satelites_tracked height age time fix_quality

    out_offset.x() = 0;
    out_offset.y() = 0;
    out_offset.z() = 0;

    gnss_poses.clear();

    std::cout << "loading GNSS data from following files:" << std::endl;
    for (const auto& fn : input_file_names)
    {
        std::cout << fn << std::endl;
    }

    for (const auto& fn : input_file_names)
    {
        std::ifstream infile(fn);
        if (!infile.good())
        {
            std::cout << "problem with file: '" << fn << "'" << std::endl;
            return false;
        }
        std::string s;

        while (!infile.eof())
        {
            getline(infile, s);
            std::vector<std::string> strs;
            split(s, ' ', strs);

            if (strs.size() >= 10)
            {
                GlobalPose gp;
                std::istringstream(strs[0]) >> gp.timestamp;
                std::istringstream(strs[1]) >> gp.lat;
                std::istringstream(strs[2]) >> gp.lon;
                std::istringstream(strs[3]) >> gp.alt;
                std::istringstream(strs[4]) >> gp.hdop;
                std::istringstream(strs[5]) >> gp.satelites_tracked;
                std::istringstream(strs[6]) >> gp.height;
                std::istringstream(strs[7]) >> gp.age;
                std::istringstream(strs[8]) >> gp.time;
                std::istringstream(strs[9]) >> gp.fix_quality;

                double L = gp.lon;
                double B = gp.lat;

                wgs84_do_puwg92(B, L, &gp.enu_y, &gp.enu_x);
                gp.enu_z = gp.alt;
                if (Eigen::Vector3d(gp.enu_y, gp.enu_x, gp.alt).norm() > 0)
                {
                    gnss_poses.push_back(gp);
                }
            }
        }

        infile.close();
    }

    std::sort(
        gnss_poses.begin(),
        gnss_poses.end(),
        [](GNSS::GlobalPose& a, GNSS::GlobalPose& b)
        {
            return (a.timestamp < b.timestamp);
        });

    auto firstGNSSIt = std::find_if(
        gnss_poses.begin(),
        gnss_poses.end(),
        [](const GNSS::GlobalPose& gp)
        {
            return gp.enu_x != 0 && gp.enu_y != 0 && gp.enu_z != 0;
        });
    if (firstGNSSIt == gnss_poses.end())
    {
        std::cout << "no valid GNSS data" << std::endl;
        return false;
    }

    auto firstGNSS = *firstGNSSIt;
    std::cout << std::setprecision(20);

    std::cout << std::setprecision(20);
    std::cout << "firstGNSS: " << firstGNSS.lat << " " << firstGNSS.lon << " " << firstGNSS.alt << std::endl;
    std::cout << "firstGNSS: " << firstGNSS.enu_x << " " << firstGNSS.enu_y << " " << firstGNSS.enu_z << std::endl;

    WGS84ReferenceLatitude = firstGNSS.lat;
    WGS84ReferenceLongitude = firstGNSS.lon;

    out_offset.x() = firstGNSS.enu_x;
    out_offset.y() = firstGNSS.enu_y;
    out_offset.z() = firstGNSS.enu_z;

    if (localize)
    {
        for (auto& pose : gnss_poses)
        {
            pose.enu_x = pose.enu_x - firstGNSS.enu_x;
            pose.enu_y = pose.enu_y - firstGNSS.enu_y;
            pose.enu_z = pose.enu_z - firstGNSS.enu_z;
            // std::cout << "pose.x: " << pose.x << " pose.y: " << pose.y << " pose.alt: " << pose.alt << std::endl;
        }
    }

    std::cout << std::setprecision(20);
    std::cout << "firstGNSS: " << firstGNSS.lat << " " << firstGNSS.lon << " " << firstGNSS.alt << std::endl;
    std::cout << "firstGNSS: " << firstGNSS.enu_x << " " << firstGNSS.enu_y << " " << firstGNSS.enu_z << std::endl;

    return true;
}

bool GNSS::load_raw_data_from_gnss(const std::vector<std::string>& input_file_names)
{
    gnss_poses.clear();

    std::cout << "loading GNSS data from following files:" << std::endl;
    for (const auto& fn : input_file_names)
    {
        std::cout << fn << std::endl;
    }

    for (const auto& fn : input_file_names)
    {
        std::ifstream infile(fn);
        if (!infile.good())
        {
            std::cout << "problem with file: '" << fn << "'" << std::endl;
            return false;
        }
        std::string s;
        while (!infile.eof())
        {
            getline(infile, s);
            std::vector<std::string> strs;
            split(s, ' ', strs);

            if (strs.size() >= 10)
            {
                GlobalPose gp;
                std::istringstream(strs[0]) >> gp.timestamp;
                std::istringstream(strs[1]) >> gp.lat;
                std::istringstream(strs[2]) >> gp.lon;
                std::istringstream(strs[3]) >> gp.alt;
                std::istringstream(strs[4]) >> gp.hdop;
                std::istringstream(strs[5]) >> gp.satelites_tracked;
                std::istringstream(strs[6]) >> gp.undulation;
                std::istringstream(strs[7]) >> gp.age;
                std::istringstream(strs[8]) >> gp.time;
                std::istringstream(strs[9]) >> gp.fix_quality;
                if (std::isfinite(gp.lat) && std::isfinite(gp.lon) && std::isfinite(gp.alt) && gp.lat != 0.0 && gp.lon != 0.0 &&
                    std::isfinite(gp.undulation))
                {
                    gp.h_wgs84 = gp.alt + gp.undulation;
                    gnss_poses.push_back(gp);
                }
            }
        }
        infile.close();
    }

    std::sort(
        gnss_poses.begin(),
        gnss_poses.end(),
        [](GNSS::GlobalPose& a, GNSS::GlobalPose& b)
        {
            return (a.timestamp < b.timestamp);
        });
    return true;
}

bool GNSS::project_to_mercator_projection()
{
    std::array<double, 2> WGS84Reference{ 0, 0 };

    if (gnss_poses.size() > 0)
    {
        if (setWGS84ReferenceFromFirstPose)
        {
            WGS84Reference[0] = gnss_poses[0].lat;
            WGS84Reference[1] = gnss_poses[0].lon;
            WGS84ReferenceLatitude = gnss_poses[0].lat;
            WGS84ReferenceLongitude = gnss_poses[0].lon;
        }
        else
        {
            WGS84Reference[0] = WGS84ReferenceLatitude;
            WGS84Reference[1] = WGS84ReferenceLongitude;
        }
    }
    for (int i = 0; i < gnss_poses.size(); i++)
    {
        std::array<double, 2> WGS84Position{ gnss_poses[i].lat, gnss_poses[i].lon };
        std::array<double, 2> result{ wgs84::toCartesian(WGS84Reference, WGS84Position) };
        gnss_poses[i].enu_x = result[0];
        gnss_poses[i].enu_y = result[1];
        gnss_poses[i].enu_z = gnss_poses[i].alt;
    }

    return true;
}

double get_ellipsoid_height(const GNSS::GlobalPose& pose)
{
    return pose.h_wgs84;
}

bool GNSS::project_using_proj()
{
    if (gnss_poses.empty())
        return false;

    // -------------------------------------------------
    // Determine reference
    // -------------------------------------------------
    double refLat = 0.0;
    double refLon = 0.0;
    double refAlt = 0.0; // assume 0 if you don't store altitude

    if (setWGS84ReferenceFromFirstPose)
    {
        refLat = gnss_poses.front().lat;
        refLon = gnss_poses.front().lon;
        refAlt = get_ellipsoid_height(gnss_poses.front());

        WGS84ReferenceLatitude = refLat;
        WGS84ReferenceLongitude = refLon;
    }
    else
    {
        refLat = WGS84ReferenceLatitude;
        refLon = WGS84ReferenceLongitude;
        refAlt = 0.0;
    }

    // -------------------------------------------------
    // Create PROJ context + pipeline
    // -------------------------------------------------
    PJ_CONTEXT* ctx = proj_context_create();

    std::string pipeline = "+proj=pipeline "
                           "+step +proj=cart +ellps=WGS84 "
                           "+step +proj=topocentric "
                           "+ellps=WGS84 "
                           "+lat_0=" +
        std::to_string(refLat) + " +lon_0=" + std::to_string(refLon) + " +h_0=" + std::to_string(refAlt);

    PJ* P = proj_create(ctx, pipeline.c_str());
    if (!P)
    {
        proj_context_destroy(ctx);
        return false;
    }

    // -------------------------------------------------
    // Transform all GNSS poses
    // -------------------------------------------------
    for (auto& pose : gnss_poses)
    {
        PJ_COORD geo = proj_coord(
            pose.lon * M_PI / 180.0, // longitude in radians
            pose.lat * M_PI / 180.0, // latitude in radians
            get_ellipsoid_height(pose),
            0);

        PJ_COORD enu = proj_trans(P, PJ_FWD, geo);

        pose.enu_x = enu.xyz.x; // East (meters)
        pose.enu_y = enu.xyz.y; // North (meters)
        pose.enu_z = enu.xyz.z; //
    }

    proj_destroy(P);
    proj_context_destroy(ctx);

    return true;
}

double GNSS::topocentric_reference_height() const
{
    // Same choice as project_using_proj().
    if (setWGS84ReferenceFromFirstPose && !gnss_poses.empty())
        return get_ellipsoid_height(gnss_poses.front());
    return 0.0;
}

std::vector<Eigen::Vector3d> GNSS::project_lla_using_proj(const std::vector<Eigen::Vector3d>& lla_points) const
{
    PJ_CONTEXT* ctx = proj_context_create();

    std::string pipeline = "+proj=pipeline "
                           "+step +proj=cart +ellps=WGS84 "
                           "+step +proj=topocentric "
                           "+ellps=WGS84 "
                           "+lat_0=" +
        std::to_string(WGS84ReferenceLatitude) + " +lon_0=" + std::to_string(WGS84ReferenceLongitude) +
        " +h_0=" + std::to_string(topocentric_reference_height());

    PJ* P = proj_create(ctx, pipeline.c_str());
    if (!P)
    {
        proj_context_destroy(ctx);
        return {};
    }

    std::vector<Eigen::Vector3d> enu_points;
    enu_points.reserve(lla_points.size());
    for (const auto& lla : lla_points)
    {
        PJ_COORD geo = proj_coord(lla.y() * M_PI / 180.0, lla.x() * M_PI / 180.0, lla.z(), 0);
        PJ_COORD enu = proj_trans(P, PJ_FWD, geo);
        enu_points.emplace_back(enu.xyz.x, enu.xyz.y, enu.xyz.z);
    }

    proj_destroy(P);
    proj_context_destroy(ctx);
    return enu_points;
}

double dm_to_dd(const std::string& dm, char direction, bool is_latitude)
{
    if (dm.empty())
        return 0.0;

    size_t deg_len = is_latitude ? 2 : 3;

    double degrees = std::stod(dm.substr(0, deg_len));
    double minutes = std::stod(dm.substr(deg_len));

    double dd = degrees + minutes / 60.0;
    if (direction == 'S' || direction == 'W')
        dd *= -1.0;

    return dd;
}

std::vector<Eigen::Vector3d> GNSS::unproject_using_proj(const std::vector<Eigen::Vector3d>& pointcloud) const
{
    PJ_CONTEXT* ctx = proj_context_create();

    // The inverse of project_lla_using_proj(): same origin height.
    const double alt = topocentric_reference_height();

    std::string pipeline = "+proj=pipeline "
                           "+step +inv +proj=topocentric "
                           "+lat_0=" +
        std::to_string(WGS84ReferenceLatitude) +
        " "
        "+lon_0=" +
        std::to_string(WGS84ReferenceLongitude) +
        " "
        "+h_0=" +
        std::to_string(alt) +
        " "
        "+ellps=WGS84 "
        "+step +inv +proj=cart +ellps=WGS84";
    PJ* P = proj_create(ctx, pipeline.c_str());
    if (!P)
    {
        proj_context_destroy(ctx);
        std::cerr << "Failed to create projection pipeline " << pipeline << std::endl;
        return {};
    }

    std::vector<Eigen::Vector3d> lla_points;
    lla_points.reserve(pointcloud.size());

    for (const auto& p : pointcloud)
    {
        // proj_coord() also sets the time; left uninitialized, it can make proj_trans() fail.
        PJ_COORD c = proj_coord(p.x(), p.y(), p.z(), 0); // East, North, Up

        PJ_COORD r = proj_trans(P, PJ_FWD, c);

        double lon = r.lpzt.lam * 180.0 / M_PI;
        double lat = r.lpzt.phi * 180.0 / M_PI;
        double h_msl = r.lpzt.z;

        lla_points.emplace_back(lat, lon, h_msl);
    }

    proj_destroy(P);
    proj_context_destroy(ctx);

    return lla_points;
}

bool GNSS::load_raw_data_from_nmea(const std::vector<std::string>& input_file_names)
{
    gnss_poses.clear();

    std::cout << "loading NMEA data from following files:" << std::endl;
    for (const auto& fn : input_file_names)
    {
        std::cout << fn << std::endl;
    }
    std::optional<hd_mapping::nmea::GNGGAData> lastGGAData;
    std::optional<hd_mapping::nmea::GNRMCData> lastRMCData;
    // The GSA sentences of an epoch follow its GGA with the same lidar timestamp; the first one gives the DOPs.
    bool waiting_for_gsa = false;
    for (const auto& fn : input_file_names)
    {
        std::ifstream infile(fn);
        if (!infile.good())
        {
            std::cout << "problem with file: '" << fn << "'" << std::endl;
            return false;
        }
        std::string line;
        while (!infile.eof())
        {
            getline(infile, line);
            using namespace hd_mapping::nmea;

            auto [timestampLidar, timestampUnix, nmeaSentence] = BreakLineFromNMEAFile(line);
            if (!validateNMEAChecksum(nmeaSentence))
            {
                std::cout << "Invalid NMEA checksum in line: " << line << std::endl;
                continue;
            }

            const auto gga = parseGNGGA(nmeaSentence);
            const auto rmc = parseGNRMC(nmeaSentence);
            if (rmc.has_value())
            {
                lastRMCData = rmc;
            }
            if (gga.has_value())
            {
                lastGGAData = gga;
            }
            if (const auto gsa = parseGSA(nmeaSentence);
                gsa && waiting_for_gsa && !gnss_poses.empty() && gnss_poses.back().timestamp == timestampLidar)
            {
                gnss_poses.back().vdop = gsa->vdop;
                gnss_poses.back().pdop = gsa->pdop;
                waiting_for_gsa = false;
            }
            if (gga.has_value())
            {
                waiting_for_gsa = false;
                GlobalPose gp;
                gp.timestamp = timestampLidar;
                gp.lat = gga->latitude;
                gp.lon = gga->longitude;
                gp.alt = gga->altitude;
                gp.hdop = gga->hdop;
                gp.height = gga->altitude;
                gp.age = gga->age_of_data;
                gp.time = 0; // todo convert to seconds from string
                gp.fix_quality = gga->fix_quality;
                gp.satelites_tracked = gga->satellites_tracked;
                gp.undulation = gga->undulation;

                // register if there  is not nans
                if (gp.lat == gp.lat && gp.lon == gp.lon && gp.alt == gp.alt && gp.undulation == gp.undulation)
                {
                    gp.h_wgs84 = gp.alt + gp.undulation;
                    gnss_poses.push_back(gp);
                    waiting_for_gsa = true;
                }
            }
        }
        infile.close();
    }

    std::cout << "loaded " << gnss_poses.size() << " gps poses" << std::endl;

    std::sort(
        gnss_poses.begin(),
        gnss_poses.end(),
        [](GNSS::GlobalPose& a, GNSS::GlobalPose& b)
        {
            return (a.timestamp < b.timestamp);
        });

    return true;
}

bool GNSS::accepts(const GlobalPose& pose) const
{
    return filter.accepts(static_cast<int>(pose.fix_quality), pose.hdop, pose.vdop);
}

GNSS::FilterCounts GNSS::count_filtered() const
{
    FilterCounts counts;
    for (const auto& pose : gnss_poses)
    {
        if (accepts(pose))
            counts.accepted++;
        if (!pose.vdop)
            counts.without_vdop++;
        if (pose.hdop > 0)
            counts.with_hdop++;
        if (!GnssFilter::has_valid_dop(pose.hdop, pose.vdop))
            counts.invalid_dop++;
    }
    return counts;
}

std::optional<size_t> GNSS::matching_trajectory_node(const PointCloud& pc, size_t index_gnss_pose) const
{
    const GlobalPose& pose = gnss_poses[index_gnss_pose];
    if (!accepts(pose))
        return std::nullopt;
    const auto it = std::lower_bound(
        pc.local_trajectory.begin(),
        pc.local_trajectory.end(),
        pose.timestamp,
        [](const PointCloud::LocalTrajectoryNode& lhs, const double& time) -> bool
        {
            return lhs.timestamps.first < time;
        });
    const size_t index = it - pc.local_trajectory.begin();
    if (index > 0 && index < pc.local_trajectory.size() &&
        fabs(pose.timestamp - pc.local_trajectory[index].timestamps.first) < max_time_difference_ns)
        return index;
    return std::nullopt;
}

std::vector<Eigen::Vector3d> GNSS::CRTConvert(
    const std::vector<Eigen::Vector3d>& llaPointcloud, const std::string targetCRT, const std::string geoid)
{
    std::vector<Eigen::Vector3d> result;
    result.reserve(llaPointcloud.size());

    if (llaPointcloud.empty())
        return result;
    if (!CRTs::SupportedCRTs.contains(targetCRT))
    {
        std::cerr << "Unsuported CRT " << targetCRT << std::endl;
        return result;
    }

    const std::string target = "EPSG:" + std::to_string(crtEpsgCode(targetCRT, llaPointcloud[0].x(), llaPointcloud[0].y()));

    std::cout << "target CRT " << target << std::endl;

    PJ_CONTEXT* ctx = proj_context_create();
    PJ* P_geoid = nullptr;

    if (!(geoid.empty() || geoid == Elipsooid))
    {
        std::string pipeline = "+proj=pipeline "
                               "+step +proj=unitconvert +xy_in=deg +xy_out=rad "
                               "+step +proj=vgridshift +grids=" +
            geoid +
            " "
            "+step +proj=unitconvert +xy_in=rad +xy_out=deg";

        P_geoid = proj_create(ctx, pipeline.c_str());

        if (!P_geoid)
        {
            std::cerr << "Failed to create geoid transformation " << pipeline << "\n";
            proj_context_destroy(ctx);
            return result;
        }
    }

    // ---------------------------
    // CRS transform (LLA to target)
    // ---------------------------
    PJ* P_crs = proj_create_crs_to_crs(
        ctx,
        "EPSG:4979", // WGS84 3D
        target.c_str(),
        nullptr);

    if (!P_crs)
    {
        std::cerr << "Failed to create CRS transformation\n";
        if (P_geoid)
            proj_destroy(P_geoid);
        proj_context_destroy(ctx);
        return result;
    }

    // Normalizing returns a new object: free the original.
    PJ* P_normalized = proj_normalize_for_visualization(ctx, P_crs);
    proj_destroy(P_crs);
    P_crs = P_normalized;
    if (!P_crs)
    {
        std::cerr << "Failed to normalize CRS transformation for visualization\n";
        if (P_geoid)
            proj_destroy(P_geoid);
        proj_context_destroy(ctx);
        return {};
    }

    // ---------------------------
    // Transform loop
    // ---------------------------
    for (const auto& p : llaPointcloud)
    {
        double lat = p.x();
        double lon = p.y();
        double h = p.z();

        // Geoid correction (if requested)
        if (P_geoid)
        {
            PJ_COORD c_geo = proj_coord(lon, lat, h, 0);
            PJ_COORD r_geo = proj_trans(P_geoid, PJ_FWD, c_geo);

            lon = r_geo.lpzt.lam;
            lat = r_geo.lpzt.phi;
            h = r_geo.lpzt.z;
        }

        // CRS conversion
        PJ_COORD c = proj_coord(lon, lat, h, 0);
        PJ_COORD r = proj_trans(P_crs, PJ_FWD, c);

        result.emplace_back(
            r.xy.x, // Easting / X
            r.xy.y, // Northing / Y
            r.xyz.z // height (after geoid if applied)
        );
    }

    // ---------------------------
    // Cleanup
    // ---------------------------
    proj_destroy(P_crs);
    if (P_geoid)
        proj_destroy(P_geoid);
    proj_context_destroy(ctx);

    return result;
}

std::string GNSS::geoid_file_name(const std::string& geoid)
{
    if (geoid.empty() || geoid == Elipsooid)
        return "";
    return std::filesystem::path(geoid).filename().string();
}

std::string GNSS::find_geoid(const std::string& file_name)
{
    if (file_name.empty())
        return "";
    for (const auto& geoid : get_available_geoids())
        if (geoid_file_name(geoid) == file_name)
            return geoid;
    spdlog::warn(
        "Geoid grid '{}' not found (searched the working directory and HD_MAPPING_ASSETS): heights stay above the ellipsoid", file_name);
    return "";
}

int GNSS::crtEpsgCode(const std::string& targetCRT, double lat_deg, double lon_deg)
{
    if (targetCRT == CRTs::PUWG92_ID)
        return 2180;
    if (targetCRT == CRTs::WEBMERC_ID)
        return 3857;
    if (targetCRT == CRTs::UTM_AUTO_ID)
    {
        // WGS 84 / UTM zone N: 326NN in the north, 327NN in the south.
        const int zone = int(std::floor((lon_deg + 180.0) / 6.0)) + 1;
        return (lat_deg >= 0.0 ? 32600 : 32700) + zone;
    }
    return 0;
}

double GNSS::getGeoidSeparation(double lat_deg, double lon_deg, const std::string& geoidFile)
{
    PJ_CONTEXT* ctx = proj_context_create();

    std::string pipeline = "+proj=pipeline "
                           "+step +proj=unitconvert +xy_in=deg +xy_out=rad "
                           "+step +proj=vgridshift +grids=" +
        geoidFile +
        " "
        "+step +proj=unitconvert +xy_in=rad +xy_out=deg";

    PJ* P = proj_create(ctx, pipeline.c_str());
    if (!P)
    {
        proj_context_destroy(ctx);
        return 0.0;
    }

    PJ_COORD c = proj_coord(lon_deg, lat_deg, 0.0, 0);
    PJ_COORD r = proj_trans(P, PJ_FWD, c);

    proj_destroy(P);
    proj_context_destroy(ctx);

    return -r.lpzt.z;
}

bool GNSS::save_to_laz(const std::string& output_file_names, double offset_x, double offset_y, double offset_alt)
{
    constexpr float scale = 0.0001f; // one tenth of milimeter
    // find max
    Eigen::Vector3d max(
        std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest(), std::numeric_limits<double>::lowest());
    Eigen::Vector3d min(std::numeric_limits<double>::max(), std::numeric_limits<double>::max(), std::numeric_limits<double>::max());

    for (int i = 0; i < gnss_poses.size(); i++)
    {
        max.x() = std::max(max.x(), gnss_poses[i].enu_x);
        max.y() = std::max(max.y(), gnss_poses[i].enu_y);
        max.z() = std::max(max.z(), gnss_poses[i].enu_z);

        min.x() = std::min(min.x(), gnss_poses[i].enu_x);
        min.y() = std::min(min.y(), gnss_poses[i].enu_y);
        min.z() = std::min(min.z(), gnss_poses[i].enu_z);
    }

    // create the writer
    laszip_POINTER laszip_writer;
    if (laszip_create(&laszip_writer))
    {
        spdlog::error("DLL ERROR: creating laszip writer");
        return false;
    }

    laszip_header* header;

    if (laszip_get_header_pointer(laszip_writer, &header))
    {
        spdlog::error("DLL ERROR: getting header pointer from laszip writer");
        return false;
    }

    header->file_source_ID = 4711;
    header->global_encoding = (1 << 0); // see LAS specification for details
    header->version_major = 1;
    header->version_minor = 2;
    //    header->file_creation_day = 120;
    //    header->file_creation_year = 2013;
    header->point_data_format = 1;
    header->point_data_record_length = 0;
    header->number_of_point_records = gnss_poses.size();
    header->number_of_points_by_return[0] = gnss_poses.size();
    header->number_of_points_by_return[1] = 0;
    header->point_data_record_length = 28;
    header->x_scale_factor = scale;
    header->y_scale_factor = scale;
    header->z_scale_factor = scale;

    header->max_x = max.x();
    header->min_x = min.x();
    header->max_y = max.y();
    header->min_y = min.y();
    header->max_z = max.z();
    header->min_z = min.z();

    header->x_offset = offset_x;
    header->y_offset = offset_y;
    header->z_offset = offset_alt;

    laszip_BOOL compress = (strstr(output_file_names.c_str(), ".laz") != 0);

    if (laszip_open_writer(laszip_writer, output_file_names.c_str(), compress))
    {
        spdlog::error("DLL ERROR: opening laszip writer for '{}'", output_file_names);
        return false;
    }

    spdlog::info("writing file '{}' {}compressed\n", output_file_names, (compress ? "" : "un"));

    laszip_point* point;
    if (laszip_get_point_pointer(laszip_writer, &point))
    {
        spdlog::error("DLL ERROR: getting point pointer from laszip writer");
        return false;
    }

    laszip_I64 p_count = 0;
    laszip_F64 coordinates[3];

    for (int i = 0; i < gnss_poses.size(); i++)
    {
        point->intensity = 0;

        const auto& p = gnss_poses[i];
        p_count++;
        coordinates[0] = p.enu_x;
        coordinates[1] = p.enu_y;
        coordinates[2] = p.enu_z;
        if (laszip_set_coordinates(laszip_writer, coordinates))
        {
            spdlog::error("DLL ERROR: setting coordinates for point {}", p_count);
            return false;
        }

        if (laszip_write_point(laszip_writer))
        {
            spdlog::error("DLL ERROR: writing point {}", p_count);
            return false;
        }
    }

    if (laszip_get_point_count(laszip_writer, &p_count))
    {
        spdlog::error("DLL ERROR: getting point count");
        return false;
    }

    spdlog::info("successfully written {} points", p_count);

    if (laszip_close_writer(laszip_writer))
    {
        spdlog::error("DLL ERROR: closing laszip writer");
        return false;
    }

    if (laszip_destroy(laszip_writer))
    {
        spdlog::error("DLL ERROR: destroying laszip writer");
        return false;
    }

    std::cout << "exportLaz DONE" << std::endl;
    return true;
}
