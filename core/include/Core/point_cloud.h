#pragma once

#include <Eigen/Eigen>

#include <algorithm>
#include <array>
#include <cstdint>
#include <string>
#include <type_traits>
#include <vector>

#include <Core/structures.h>
#include <Core/trajectory_metadata.h>

class PointCloud
{
public:
    struct GridParameters
    {
        double bounding_box_min_X = 0.0;
        double bounding_box_min_Y = 0.0;
        double bounding_box_min_Z = 0.0;
        double bounding_box_max_X = 0.0;
        double bounding_box_max_Y = 0.0;
        double bounding_box_max_Z = 0.0;
        double bounding_box_extension = 1.0;
        int number_of_buckets_X = 0;
        int number_of_buckets_Y = 0;
        int number_of_buckets_Z = 0;
        uint64_t number_of_buckets = 0;
        double resolution_X = 2.0;
        double resolution_Y = 2.0;
        double resolution_Z = 2.0;
    };

    struct PointBucketIndexPair
    {
        int index_of_point = 0;
        uint64_t index_of_bucket = 0;
        // int index_pose;
    };

    struct Bucket
    {
        uint64_t index_begin = 0;
        uint64_t index_end = 0;
        uint64_t number_of_points = 0;
    };

    struct Job
    {
        uint64_t index_begin_inclusive = 0;
        uint64_t index_end_exclusive = 0;
    };

    struct NearestNeighbour
    {
        int index_source = 0;
        int index_target = 0;
        bool found = false;
    };

    struct LocalTrajectoryNode
    {
        std::pair<double, double> timestamps; // <lidar_timestamp, unix_timestamp>
        Eigen::Affine3d m_pose;
        Eigen::Vector3d imu_om_fi_ka;
        Eigen::Vector3d imu_diff_angle_om_fi_ka_deg;
    };

    PointCloud()
    {
        m_pose = Eigen::Affine3d::Identity();
        pose.px = pose.py = pose.pz = pose.om = pose.fi = pose.ka = 0.0;
        gui_translation[0] = gui_translation[1] = gui_translation[2] = 0.0f;
        gui_rotation[0] = gui_rotation[1] = gui_rotation[2] = 0.0;

        render_color[0] = (float(rand() % 255)) / 255.0f;
        render_color[1] = (float(rand() % 255)) / 255.0f;
        render_color[2] = (float(rand() % 255)) / 255.0f;

        visible = true;
        gizmo = false;
    }

    GridParameters rgd_params;
    std::vector<PointBucketIndexPair> index_pairs;
    std::vector<Bucket> buckets;
    std::string file_name;
    // True when file_name does not exist on disk yet (e.g. scan imported from E57);
    // "Save session as" in step 2 exports the cloud as .laz next to the session.
    bool laz_in_memory_only = false;
    // Provenance for scans imported from an E57 file (see openE57 in step 2).
    // Not serialized to session JSON; used by "Update e57 poses" to write the
    // refined m_pose back into the originating Data3D block.
    std::string e57_source_path;
    int e57_scan_index = -1;
    std::vector<Eigen::Vector3d> points_local;
    std::vector<Eigen::Vector3d> normal_vectors_local;
    std::vector<std::array<uint8_t, 3>> colors; //!< 8-bit RGB per point; empty when the source has no colour
    //! Set by load_pc when the LAS point format has no RGB (colors stays empty). Step 2 "Save session as e57" then
    //! writes black colours for the cloud, as it did when such points were stored as black.
    bool las_without_rgb = false;
    //! True when every point has a colour and not all of them are black (LAS files often have an RGB field left empty).
    bool has_colors() const
    {
        return colors.size() == points_local.size() &&
            std::any_of(
                   colors.begin(),
                   colors.end(),
                   [](const std::array<uint8_t, 3>& c)
                   {
                       return c[0] || c[1] || c[2];
                   });
    }
    std::vector<int> points_type;
    std::vector<unsigned short> intensities;
    std::vector<double> timestamps;
    Eigen::Affine3d m_pose_temp;
    Eigen::Affine3d m_pose;
    Eigen::Affine3d m_initial_pose;
    Eigen::Matrix<double, 6, 6, Eigen::RowMajor> covariance_matrix_tait_bryan;
    Eigen::Matrix<double, 6, 6, Eigen::RowMajor> information_matrix_tait_bryan;
    int number_points_vertical = 0;
    int number_points_horizontal = 0;
    int point_size = 1;
    int line_width = 1;
    // std::vector<GeoPoint> available_geo_points;
    bool choosing_geo = false;
    std::vector<LocalTrajectoryNode> local_trajectory;
    TrajectoryMetadata trajectory_metadata; //!< LiDAR constraints of local_trajectory; empty for older sessions
    bool show_local_trajectory = false;
    bool show_color = true;
    bool fuse_inclination_from_IMU = false;

    bool show_IMU = false;
    bool show_pose = false;

    TaitBryanPose pose;
    float gui_translation[3];
    float gui_rotation[3];
    float render_color[3];
    float traj_color[3];
    bool visible;
    // bool visible_imu_diff = false;
    bool gizmo;
    int num_threads = 16;
    // bool fixed = false;
    // double search_radious = 2.0;
    bool fixed_x = false;
    bool fixed_y = false;
    bool fixed_z = false;
    bool fixed_om = false;
    bool fixed_fi = false;
    bool fixed_ka = false;

    bool load(const std::string& file_name);
    bool load_pc(const std::string& input_file_name, bool load_cache_mode);
    void update_from_gui();
    bool save_as_global(const std::string& file_name);
    // rgd
    bool build_rgd();
    void grid_calculate_params(std::vector<Eigen::Vector3d>& points, GridParameters& params);
    void reindex(std::vector<PointBucketIndexPair>& ip, std::vector<Eigen::Vector3d>& points, GridParameters rgd_params);
    std::vector<PointCloud::Job> get_jobs(uint64_t size, int num_threads);
    void cout_rgd();
    std::vector<std::pair<int, int>> nns(PointCloud& pc_target, double search_radious);
    void clean();
    void compute_normal_vectors(double search_radious);
    void decimate(double bucket_x, double bucket_y, double bucket_z);
    void shift_to_center();
};

// A user-declared destructor (even "= default") removes the implicit move operations, so every std::move and every
// std::vector<PointCloud> reallocation would copy all points.
static_assert(std::is_nothrow_move_constructible_v<PointCloud>, "PointCloud must stay cheaply movable");
