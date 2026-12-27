// clang-format off
#include <GL/glew.h>
#include <GL/freeglut.h>
// clang-format on

#include <glm/glm.hpp>
#include <glm/gtc/matrix_transform.hpp>

#include <imgui.h>
#include <imgui_impl_glut.h>
#include <imgui_impl_opengl2.h>
#include <imgui_internal.h>

#include <ImGuizmo.h>

#include <Eigen/Eigen>

#include <HDMapping/HDMAPPING_ConfigureInfo.hpp>

#include <Core/pfd_wrapper.hpp>
#include <Core/session.h>
#include <Core/transformations.h>

#include <filesystem>
#include <fstream>
#include <iostream>

#include "local_shape_features.h"
#include "surface.h"

const uint32_t window_width = 800;
const uint32_t window_height = 600;
double camera_ortho_xy_view_zoom = 10;
double camera_ortho_xy_view_shift_x = 0.0;
double camera_ortho_xy_view_shift_y = 0.0;
double camera_mode_ortho_z_center_h = 0.0;
double camera_ortho_xy_view_rotation_angle_deg = 0;
bool is_ortho = false;
bool show_axes = true;
static ImVec4 clear_color = ImVec4(0.45f, 0.55f, 0.60f, 1.00f);
Eigen::Vector3f rotation_center = Eigen::Vector3f::Zero();
float translate_x, translate_y = 0.0;
float translate_z = -50.0;
float rotate_x = 0.0, rotate_y = 0.0;
int mouse_old_x, mouse_old_y;
int mouse_buttons = 0;
bool gui_mouse_down{ false };
float mouse_sensitivity = 1.0;

float m_ortho_projection[] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };

float m_ortho_gizmo_view[] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };

bool is_decimate = true;
double bucket_x = 0.05;
double bucket_y = 0.05;
double bucket_z = 0.05;
bool calculate_offset = false;
Session session;
int viewer_decmiate_point_cloud = 100;
std::vector<int> lowest_points_indexes;
std::vector<LocalShapeFeatures::PointWithLocalShapeFeatures> points_with_lsf;
bool show_normal_vectors = false;
bool show_poles = false;
double local_shape_feature_radious = 0.2;
double verticality_threshold = 0.7;
double cylindrical_likeness_threshold = 0.5;

Surface surface;
double distance_to_ground_threshold_bottom = 0.2;
double distance_to_ground_threshold_up = 0.5;

std::vector<Eigen::Vector3d> poles;

namespace fs = std::filesystem;

std::vector<int> get_lowest_points_indexes(const std::vector<Eigen::Vector3d>& pc, Eigen::Vector2d bucket_dim_xy);

struct ComputePolesParams
{
    Eigen::Vector2d bucket_dim_xy = { 0.2, 0.2 };
    double distance_to_ground_threshold_bottom = 0.2;
    double distance_to_ground_threshold_up = 0.5;
    double local_shape_feature_radious = 0.2;
    double verticality_threshold = 0.7;
    double cylindrical_likeness_threshold = 0.5;
    double max_x = 5.0;
    double min_x = -15.0;
    double fabs_y = 3.0;
    double lowest_points_filter_resolution = 0.3;
    double surface_resolution = 1.0;
    double lowest_points_resolution = 0.2;
};

std::vector<Eigen::Vector3d> get_poles(std::vector<Eigen::Vector3d> _point_cloud, ComputePolesParams _params, Surface _surface)
{
    std::vector<Eigen::Vector3d> _poles;

    auto _lowest_points_indexes =
        get_lowest_points_indexes(_point_cloud, Eigen::Vector2d(_params.lowest_points_resolution, _params.lowest_points_resolution));

    _lowest_points_indexes = _surface.get_filtered_indexes(
        _point_cloud, _lowest_points_indexes, { _params.lowest_points_filter_resolution, _params.lowest_points_filter_resolution });

    std::vector<Eigen::Vector3d> _lowest_points;
    for (int i = 0; i < _lowest_points_indexes.size(); i++)
    {
        _lowest_points.push_back(_point_cloud[_lowest_points_indexes[i]]);
    }

    _surface.generate_initial_surface(_lowest_points);

    {
        std::vector<Eigen::Vector3d> _lowest_points;
        for (int i = 0; i < _lowest_points_indexes.size(); i++)
        {
            _lowest_points.push_back(_point_cloud[_lowest_points_indexes[i]]);
        }
        _surface.align_surface_to_ground_points(_lowest_points);
    }

    std::vector<Eigen::Vector3d> _points_without_surface = _surface.get_points_without_surface(
        _point_cloud,
        _params.distance_to_ground_threshold_bottom,
        _params.distance_to_ground_threshold_up,
        Eigen::Vector2d(_params.surface_resolution, _params.surface_resolution));

    std::vector<LocalShapeFeatures::PointWithLocalShapeFeatures> _points_with_lsf;
    _points_with_lsf.clear();
    LocalShapeFeatures::Params params;

    params.search_radious =
        Eigen::Vector3d(_params.local_shape_feature_radious, _params.local_shape_feature_radious, _params.local_shape_feature_radious);
    params.radious = _params.local_shape_feature_radious;

    for (int i = 0; i < _points_without_surface.size(); i++)
    {
        LocalShapeFeatures::PointWithLocalShapeFeatures point;
        point.coordinates_global = _points_without_surface[i];
        _points_with_lsf.push_back(point);
    }

    LocalShapeFeatures lsf;
    lsf.calculate_local_shape_features(_points_with_lsf, params);

    for (int i = 0; i < _points_with_lsf.size(); i++)
    {
        const auto& p = _points_with_lsf[i];
        if (p.valid && p.coordinates_global.x() < _params.max_x && p.coordinates_global.x() > _params.min_x &&
            fabs(p.coordinates_global.y()) < _params.fabs_y)
        {
            if (p.verticality > _params.verticality_threshold && p.cylindrical_likeness > _params.cylindrical_likeness_threshold)
            {
                _poles.push_back(_points_with_lsf[i].coordinates_global);
            }
        }
    }

    return _poles;
}

std::vector<int> get_lowest_points_indexes(const std::vector<Eigen::Vector3d>& pc, Eigen::Vector2d bucket_dim_xy)
{
    std::vector<int> indexes;

    std::vector<std::tuple<uint64_t, uint32_t, double>> indexes_tuple;

    for (size_t i = 0; i < pc.size(); i++)
    {
        uint64_t index = get_rgd_index_2d(pc[i], bucket_dim_xy);
        indexes_tuple.emplace_back(index, i, pc[i].z());
    }

    std::sort(
        indexes_tuple.begin(),
        indexes_tuple.end(),
        [](const std::tuple<uint64_t, uint32_t, double>& a, const std::tuple<uint64_t, uint32_t, double>& b)
        {
            return (std::get<0>(a) == std::get<0>(b)) ? (std::get<2>(a) < std::get<2>(b)) : (std::get<0>(a) < std::get<0>(b));
        });

    for (int i = 0; i < indexes_tuple.size(); i++)
    {
        if (i == 0)
        {
            indexes.push_back(std::get<1>(indexes_tuple[i]));
        }
        else
        {
            if (std::get<0>(indexes_tuple[i - 1]) != std::get<0>(indexes_tuple[i]))
            {
                indexes.push_back(std::get<1>(indexes_tuple[i]));
            }
        }
    }
    return indexes;
}

void reshape(int w, int h)
{
    glViewport(0, 0, (GLsizei)w, (GLsizei)h);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    if (!is_ortho)
    {
        gluPerspective(60.0, (GLfloat)w / (GLfloat)h, 0.01, 10000.0);
    }
    else
    {
        ImGuiIO& io = ImGui::GetIO();
        float ratio = float(io.DisplaySize.x) / float(io.DisplaySize.y);

        glOrtho(
            -camera_ortho_xy_view_zoom,
            camera_ortho_xy_view_zoom,
            -camera_ortho_xy_view_zoom / ratio,
            camera_ortho_xy_view_zoom / ratio,
            -100000,
            100000);
        // glOrtho(-translate_z, translate_z, -translate_z * (float)h / float(w),
        // translate_z * float(h) / float(w), -10000, 10000);
    }
    glMatrixMode(GL_MODELVIEW);
    glLoadIdentity();
}

void motion(int x, int y)
{
    ImGuiIO& io = ImGui::GetIO();
    io.MousePos = ImVec2((float)x, (float)y);

    if (!io.WantCaptureMouse)
    {
        float dx, dy;
        dx = (float)(x - mouse_old_x);
        dy = (float)(y - mouse_old_y);

        if (is_ortho)
        {
            if (mouse_buttons & 1)
            {
                float ratio = float(io.DisplaySize.x) / float(io.DisplaySize.y);
                Eigen::Vector3d v(
                    dx * (camera_ortho_xy_view_zoom / (GLsizei)io.DisplaySize.x * 2),
                    dy * (camera_ortho_xy_view_zoom / (GLsizei)io.DisplaySize.y * 2 / ratio),
                    0);
                TaitBryanPose pose_tb;
                pose_tb.px = 0.0;
                pose_tb.py = 0.0;
                pose_tb.pz = 0.0;
                pose_tb.om = 0.0;
                pose_tb.fi = 0.0;
                pose_tb.ka = camera_ortho_xy_view_rotation_angle_deg * M_PI / 180.0;
                auto m = affine_matrix_from_pose_tait_bryan(pose_tb);
                Eigen::Vector3d v_t = m * v;
                camera_ortho_xy_view_shift_x += v_t.x();
                camera_ortho_xy_view_shift_y += v_t.y();
            }
        }
        else
        {
            gui_mouse_down = mouse_buttons > 0;
            if (mouse_buttons & 1)
            {
                rotate_x += dy * 0.2f; // * mouse_sensitivity;
                rotate_y += dx * 0.2f; // * mouse_sensitivity;
            }
            if (mouse_buttons & 4)
            {
                translate_x += dx * 0.05f * mouse_sensitivity;
                translate_y -= dy * 0.05f * mouse_sensitivity;
            }
        }

        mouse_old_x = x;
        mouse_old_y = y;
    }
    glutPostRedisplay();
}

void project_gui()
{
    if (ImGui::Begin("main gui window"))
    {
        ImGui::Checkbox("is_decimate", &is_decimate);
        if (is_decimate)
        {
            ImGui::InputDouble("bucket_x", &bucket_x);
            ImGui::InputDouble("bucket_y", &bucket_y);
            ImGui::InputDouble("bucket_z", &bucket_z);
        }
        ImGui::Checkbox("calculate_offset", &calculate_offset);

        ImGui::InputDouble("lowest_points_resolution", &surface.lowest_points_resolution);
        ImGui::InputDouble("lowest_points_filter_resolution", &surface.lowest_points_filter_resolution);
        ImGui::InputDouble("z_sigma_threshold", &surface.z_sigma_threshold);

        ImGui::InputDouble("surface_resolution", &surface.surface_resolution);

        ImGui::InputInt("viewer_decmiate_point_cloud", &viewer_decmiate_point_cloud);
        if (viewer_decmiate_point_cloud < 1)
        {
            viewer_decmiate_point_cloud = 1;
        }

        if (ImGui::Button("Load *.laz file"))
        {
            std::vector<std::string> input_file_names;
            input_file_names = mandeye::fd::OpenFileDialog("Load laz files", {}, false);

            if (input_file_names.size() == 1)
            {
                for (size_t i = 0; i < input_file_names.size(); i++)
                {
                    std::cout << input_file_names[i] << std::endl;
                }

                session.working_directory = fs::path(input_file_names[0]).parent_path().string();

                if (!session.point_clouds_container.load_whu_tls(
                        input_file_names, is_decimate, bucket_x, bucket_y, bucket_z, calculate_offset, session.load_cache_mode))
                {
                    std::cout << "check input files laz/las" << std::endl;
                }
                else
                {
                    std::cout << "loaded: " << session.point_clouds_container.point_clouds.size() << " point_clouds" << std::endl;
                }
            }
            else
            {
                std::cout << "please mark only 1 file" << std::endl;
            }
        }

        if (ImGui::Button("Load pose and trasform point_cloud via its inverse"))
        {
            /*std::string statusMsg;

            // Pick the most recent pose_*.txt in the cwd; fall back to any .txt.
            namespace fs = std::filesystem;
            fs::path chosen;
            fs::file_time_type chosen_time{};
            std::error_code ec;
            for (const auto& entry : fs::directory_iterator(fs::current_path(), ec))
            {
                if (!entry.is_regular_file())
                    continue;
                const auto fname = entry.path().filename().string();
                auto ext = entry.path().extension().string();
                std::transform(
                    ext.begin(),
                    ext.end(),
                    ext.begin(),
                    [](unsigned char c)
                    {
                        return std::tolower(c);
                    });
                if (ext != ".txt")
                    continue;
                if (fname.rfind("pose_", 0) != 0)
                    continue;
                auto t = entry.last_write_time(ec);
                if (chosen.empty() || t > chosen_time)
                {
                    chosen = entry.path();
                    chosen_time = t;
                }
            }*/
            std::string statusMsg;
            fs::path chosen;

            std::vector<std::string> input_file_names;
            input_file_names = mandeye::fd::OpenFileDialog("Load pose file", {}, false);

            if (input_file_names.size() == 1)
            {
                chosen = fs::path(input_file_names[0]);
            }

            if (chosen.empty())
            {
                statusMsg = "Load pose: no pose_*.txt found in " + fs::current_path().string();
            }
            else
            {
                std::string filename = chosen.string();
                std::ifstream ifs(filename);
                if (!ifs)
                {
                    statusMsg = "Load pose: cannot open " + filename;
                }
                else
                {
                    // Parse the 4x4 row-major matrix written by the Save button.
                    // Skip comment lines starting with '#'.
                    Eigen::Matrix4d M = Eigen::Matrix4d::Identity();
                    int row = 0;
                    std::string line;
                    bool ok = false;
                    while (row < 4 && std::getline(ifs, line))
                    {
                        // Strip leading whitespace.
                        size_t p = line.find_first_not_of(" \t\r\n");
                        if (p == std::string::npos)
                            continue;
                        if (line[p] == '#')
                            continue;
                        std::istringstream iss(line.substr(p));
                        double a, b, c, d;
                        if (!(iss >> a >> b >> c >> d))
                            continue;
                        M(row, 0) = a;
                        M(row, 1) = b;
                        M(row, 2) = c;
                        M(row, 3) = d;
                        ++row;
                    }
                    ok = (row == 4);
                    if (!ok)
                    {
                        statusMsg = "Load pose: failed to parse 4x4 matrix from " + filename;
                    }
                    else
                    {
                        Eigen::Affine3d loaded;
                        loaded.matrix() = M;
                        // std::lock_guard<std::mutex> lock(cloudMutex);
                        // latestPose = loaded;
                        // statusMsg = "Loaded pose from " + filename;

                        for (int i = 0; i < session.point_clouds_container.point_clouds.size(); i++)
                        {
                            for (int j = 0; j < session.point_clouds_container.point_clouds[i].points_local.size(); j++)
                            {
                                session.point_clouds_container.point_clouds[i].points_local[j] =
                                    loaded.inverse() * session.point_clouds_container.point_clouds[i].points_local[j];
                            }
                        }
                    }
                }
            }
        }

        if (ImGui::Button("get indexes lowest points"))
        {
            if (session.point_clouds_container.point_clouds.size() > 0)
            {
                lowest_points_indexes = get_lowest_points_indexes(
                    session.point_clouds_container.point_clouds[0].points_local,
                    Eigen::Vector2d(surface.lowest_points_resolution, surface.lowest_points_resolution));
            }
            else
            {
                std::cout << "point cloud data is empty, please load data" << std::endl;
            }
        }

        if (ImGui::Button("Filter lower points indexes"))
        {
            lowest_points_indexes = surface.get_filtered_indexes(
                session.point_clouds_container.point_clouds[0].points_local,
                lowest_points_indexes,
                { surface.lowest_points_filter_resolution, surface.lowest_points_filter_resolution });
        }

        if (ImGui::Button("generate_ground_mesh"))
        {
            std::vector<Eigen::Vector3d> lowest_points;
            for (int i = 0; i < lowest_points_indexes.size(); i++)
            {
                lowest_points.push_back(session.point_clouds_container.point_clouds[0].points_local[lowest_points_indexes[i]]);
            }

            surface.generate_initial_surface(lowest_points);
        }

        if (ImGui::Button("align surface to ground points"))
        {
            std::vector<Eigen::Vector3d> lowest_points;
            for (int i = 0; i < lowest_points_indexes.size(); i++)
            {
                lowest_points.push_back(session.point_clouds_container.point_clouds[0].points_local[lowest_points_indexes[i]]);
            }
            surface.align_surface_to_ground_points(lowest_points);
        }
        ImGui::SameLine();
        ImGui::Checkbox("robust_kernel", &surface.robust_kernel);

        // ImGui::InputDouble("local_shape_feature_radious", &local_shape_feature_radious);
        ImGui::InputDouble("distance_to_ground_threshold_bottom", &distance_to_ground_threshold_bottom);
        ImGui::InputDouble("distance_to_ground_threshold_up", &distance_to_ground_threshold_up);

        if (ImGui::Button("remove surface points"))
        {
            if (session.point_clouds_container.point_clouds.size() > 0)
            {
                std::vector<Eigen::Vector3d> points_without_surface = surface.get_points_without_surface(
                    session.point_clouds_container.point_clouds[0].points_local,
                    distance_to_ground_threshold_bottom,
                    distance_to_ground_threshold_up,
                    Eigen::Vector2d(surface.surface_resolution, surface.surface_resolution));

                session.point_clouds_container.point_clouds[0].points_local = points_without_surface;
                session.point_clouds_container.point_clouds[0].normal_vectors_local.clear();
                session.point_clouds_container.point_clouds[0].colors.clear();
                session.point_clouds_container.point_clouds[0].points_type.clear();
                session.point_clouds_container.point_clouds[0].intensities.clear();
                session.point_clouds_container.point_clouds[0].timestamps.clear();

                lowest_points_indexes.clear();
                points_with_lsf.clear();

                for (int i = 0; i < session.point_clouds_container.point_clouds[0].points_local.size(); i++)
                {
                    session.point_clouds_container.point_clouds[0].normal_vectors_local.push_back({ 0, 0, 0 });
                    session.point_clouds_container.point_clouds[0].colors.push_back({ 0, 0, 0 });
                    session.point_clouds_container.point_clouds[0].points_type.push_back(0);
                    session.point_clouds_container.point_clouds[0].intensities.push_back(0);
                    session.point_clouds_container.point_clouds[0].timestamps.push_back(0);
                }
            }
        }

        ImGui::InputDouble("local_shape_feature_radious", &local_shape_feature_radious);

        if (ImGui::Button("get local shape features"))
        {
            std::cout << "get local shape features" << std::endl;
            if (session.point_clouds_container.point_clouds.size() > 0)
            {
                // std::vector<LocalShapeFeatures::PointWithLocalShapeFeatures> points_with_lsf;
                points_with_lsf.clear();
                LocalShapeFeatures::Params params;

                params.search_radious =
                    Eigen::Vector3d(local_shape_feature_radious, local_shape_feature_radious, local_shape_feature_radious);
                params.radious = local_shape_feature_radious;

                for (int i = 0; i < session.point_clouds_container.point_clouds[0].points_local.size(); i++)
                {
                    LocalShapeFeatures::PointWithLocalShapeFeatures point;
                    point.coordinates_global = session.point_clouds_container.point_clouds[0].points_local[i];
                    points_with_lsf.push_back(point);
                }

                LocalShapeFeatures lsf;
                lsf.calculate_local_shape_features(points_with_lsf, params);
            }
            else
            {
                std::cout << "please load point cloud" << std::endl;
            }
        }
        if (points_with_lsf.size() > 0)
        {
            if (ImGui::Button("save features"))
            {
                std::string output_file_name = "";
                output_file_name = mandeye::fd::SaveFileDialog("Save local shape features", {}, "");
                std::cout << "file to save: '" << output_file_name << "'" << std::endl;

                if (output_file_name.size() > 0)
                {
                    std::ofstream file;

                    file.open(output_file_name);

                    file << "x,y,z,planarity,cylindrical_likeness,plane_likeness,sphericity,change_of_curvature,omnivariance,verticality"
                         << std::endl;

                    for (const auto& p : points_with_lsf)
                    {
                        file << p.coordinates_global.x() << "," << p.coordinates_global.y() << "," << p.coordinates_global.z() << ","
                             << p.planarity << "," << p.cylindrical_likeness << "," << p.plane_likeness << "," << p.sphericity << ","
                             << p.change_of_curvature << "," << p.omnivariance << "," << p.eigen_entropy << "," << p.verticality
                             << std::endl;
                    }
                    file.close();
                }
            }
            ImGui::Checkbox("show_normal_vectors", &show_normal_vectors);

            ImGui::Checkbox("show poles", &show_poles);
            // ImGui::SameLine();
            ImGui::InputDouble("verticality_threshold", &verticality_threshold);
            ImGui::InputDouble("cylindrical_likeness_threshold", &cylindrical_likeness_threshold);
        }

        if (ImGui::Button("Compute poles"))
        {
            ComputePolesParams params;
            poles = get_poles(session.point_clouds_container.point_clouds[0].points_local, params, surface);
        }

        ImGui::End();
    }
    return;
}

//! Draws every `decimation`-th point of a visible point cloud, and its trajectory.
static void render_point_cloud(const PointCloud& pc, int decimation)
{
    if (!pc.visible)
        return;

    glColor3f(pc.render_color[0], pc.render_color[1], pc.render_color[2]);
    glPointSize(pc.point_size);
    glBegin(GL_POINTS);
    for (size_t i = 0; i < pc.points_local.size(); i += decimation)
    {
        const Eigen::Vector3d p = pc.m_pose * pc.points_local[i];
        glVertex3d(p.x(), p.y(), p.z());
    }
    glEnd();
    glPointSize(1);

    if (pc.line_width > 0)
    {
        glColor3f(pc.traj_color[0], pc.traj_color[1], pc.traj_color[2]);
        glLineWidth(pc.line_width);
        glBegin(GL_LINE_STRIP);
        for (const auto& node : pc.local_trajectory)
        {
            const Eigen::Vector3d p = pc.m_pose * node.m_pose.translation();
            glVertex3f(p.x(), p.y(), p.z());
        }
        glEnd();
        glLineWidth(1);
    }
}

void display()
{
    ImGuiIO& io = ImGui::GetIO();
    glViewport(0, 0, (GLsizei)io.DisplaySize.x, (GLsizei)io.DisplaySize.y);
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    float ratio = float(io.DisplaySize.x) / float(io.DisplaySize.y);

    if (is_ortho)
    {
        glOrtho(
            -camera_ortho_xy_view_zoom,
            camera_ortho_xy_view_zoom,
            -camera_ortho_xy_view_zoom / ratio,
            camera_ortho_xy_view_zoom / ratio,
            -100000,
            100000);

        glm::mat4 proj = glm::orthoLH_ZO<float>(
            -camera_ortho_xy_view_zoom,
            camera_ortho_xy_view_zoom,
            -camera_ortho_xy_view_zoom / ratio,
            camera_ortho_xy_view_zoom / ratio,
            -100,
            100);

        std::copy(&proj[0][0], &proj[3][3], m_ortho_projection);

        Eigen::Vector3d v_eye_t(-camera_ortho_xy_view_shift_x, camera_ortho_xy_view_shift_y, camera_mode_ortho_z_center_h + 10);
        Eigen::Vector3d v_center_t(-camera_ortho_xy_view_shift_x, camera_ortho_xy_view_shift_y, camera_mode_ortho_z_center_h);
        Eigen::Vector3d v(0, 1, 0);

        TaitBryanPose pose_tb;
        pose_tb.px = 0.0;
        pose_tb.py = 0.0;
        pose_tb.pz = 0.0;
        pose_tb.om = 0.0;
        pose_tb.fi = 0.0;
        pose_tb.ka = -camera_ortho_xy_view_rotation_angle_deg * M_PI / 180.0;
        auto m = affine_matrix_from_pose_tait_bryan(pose_tb);

        Eigen::Vector3d v_t = m * v;

        gluLookAt(v_eye_t.x(), v_eye_t.y(), v_eye_t.z(), v_center_t.x(), v_center_t.y(), v_center_t.z(), v_t.x(), v_t.y(), v_t.z());
        glm::mat4 lookat = glm::lookAt(
            glm::vec3(v_eye_t.x(), v_eye_t.y(), v_eye_t.z()),
            glm::vec3(v_center_t.x(), v_center_t.y(), v_center_t.z()),
            glm::vec3(v_t.x(), v_t.y(), v_t.z()));
        std::copy(&lookat[0][0], &lookat[3][3], m_ortho_gizmo_view);
    }

    glClearColor(clear_color.x * clear_color.w, clear_color.y * clear_color.w, clear_color.z * clear_color.w, clear_color.w);
    glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);
    glEnable(GL_DEPTH_TEST);

    if (!is_ortho)
    {
        reshape((GLsizei)io.DisplaySize.x, (GLsizei)io.DisplaySize.y);

        Eigen::Affine3f viewTranslation = Eigen::Affine3f::Identity();
        viewTranslation.translate(rotation_center);
        Eigen::Affine3f viewLocal = Eigen::Affine3f::Identity();
        viewLocal.translate(Eigen::Vector3f(translate_x, translate_y, translate_z));
        viewLocal.rotate(Eigen::AngleAxisf(M_PI * rotate_x / 180.f, Eigen::Vector3f::UnitX()));
        viewLocal.rotate(Eigen::AngleAxisf(M_PI * rotate_y / 180.f, Eigen::Vector3f::UnitZ()));

        Eigen::Affine3f viewTranslation2 = Eigen::Affine3f::Identity();
        viewTranslation2.translate(-rotation_center);

        Eigen::Affine3f result = viewTranslation * viewLocal * viewTranslation2;

        glLoadMatrixf(result.matrix().data());
        /*      glTranslatef(translate_x, translate_y, translate_z);
              glRotatef(rotate_x, 1.0, 0.0, 0.0);
              glRotatef(rotate_y, 0.0, 0.0, 1.0);*/
    }
    else
    {
        glMatrixMode(GL_MODELVIEW);
        glLoadIdentity();
    }

    if (ImGui::GetIO().KeyCtrl)
    {
        glBegin(GL_LINES);
        glColor3f(1.f, 1.f, 1.f);
        glVertex3fv(rotation_center.data());
        glVertex3f(rotation_center.x() + 1.f, rotation_center.y(), rotation_center.z());
        glVertex3fv(rotation_center.data());
        glVertex3f(rotation_center.x() - 1.f, rotation_center.y(), rotation_center.z());
        glVertex3fv(rotation_center.data());
        glVertex3f(rotation_center.x(), rotation_center.y() - 1.f, rotation_center.z());
        glVertex3fv(rotation_center.data());
        glVertex3f(rotation_center.x(), rotation_center.y() + 1.f, rotation_center.z());
        glVertex3fv(rotation_center.data());
        glVertex3f(rotation_center.x(), rotation_center.y(), rotation_center.z() - 1.f);
        glVertex3fv(rotation_center.data());
        glVertex3f(rotation_center.x(), rotation_center.y(), rotation_center.z() + 1.f);
        glEnd();
    }

    if (show_axes)
    {
        glBegin(GL_LINES);
        glColor3f(1.0f, 0.0f, 0.0f);
        glVertex3f(0.0f, 0.0f, 0.0f);
        glVertex3f(100, 0.0f, 0.0f);

        glColor3f(0.0f, 1.0f, 0.0f);
        glVertex3f(0.0f, 0.0f, 0.0f);
        glVertex3f(0.0f, 100, 0.0f);

        glColor3f(0.0f, 0.0f, 1.0f);
        glVertex3f(0.0f, 0.0f, 0.0f);
        glVertex3f(0.0f, 0.0f, 100);
        glEnd();
    }

    for (int i = 0; i < session.point_clouds_container.point_clouds.size(); i++)
    {
        render_point_cloud(session.point_clouds_container.point_clouds[i], viewer_decmiate_point_cloud);
    }

    if (session.point_clouds_container.point_clouds.size() == 1)
    {
        glColor3f(1.0f, 0.0f, 0.0f);
        glPointSize(3);
        glBegin(GL_POINTS);
        for (int i = 0; i < lowest_points_indexes.size(); i++)
        {
            glVertex3f(
                session.point_clouds_container.point_clouds[0].points_local[lowest_points_indexes[i]].x(),
                session.point_clouds_container.point_clouds[0].points_local[lowest_points_indexes[i]].y(),
                session.point_clouds_container.point_clouds[0].points_local[lowest_points_indexes[i]].z());
        }
        glEnd();
        glPointSize(1);
    }

    if (show_normal_vectors)
    {
        glBegin(GL_LINES);

        for (int i = 0; i < points_with_lsf.size(); i += viewer_decmiate_point_cloud)
        {
            const auto& p = points_with_lsf[i];
            if (p.valid)
            {
                glColor3f(fabs(p.normal_vector.x()), fabs(p.normal_vector.y()), fabs(p.normal_vector.z()));
                glVertex3f(p.coordinates_global.x(), p.coordinates_global.y(), p.coordinates_global.z());
                glVertex3f(
                    p.coordinates_global.x() + p.normal_vector.x(),
                    p.coordinates_global.y() + p.normal_vector.y(),
                    p.coordinates_global.z() + p.normal_vector.z());
            }
        }
        glEnd();
    }

    if (show_poles)
    {
        glColor3f(1, 0, 0);
        glPointSize(5);
        glBegin(GL_POINTS);
        for (int i = 0; i < points_with_lsf.size(); i++)
        {
            const auto& p = points_with_lsf[i];
            if (p.valid && p.coordinates_global.x() < 5.0 && p.coordinates_global.x() > -15.0 && fabs(p.coordinates_global.y()) < 3.0)
            {
                if (p.verticality > verticality_threshold && p.cylindrical_likeness > cylindrical_likeness_threshold)
                {
                    glColor3f(1, 0, 0);
                    glVertex3f(p.coordinates_global.x(), p.coordinates_global.y(), p.coordinates_global.z());
                }
            }
        }
        glEnd();
    }

    glColor3f(1, 1, 0);
    glPointSize(5);
    glBegin(GL_POINTS);
    for (int i = 0; i < poles.size(); i++)
    {
        glVertex3f(poles[i].x(), poles[i].y(), poles[i].z());
    }
    glEnd();

    /**/
    //
    /*glColor3f(0, 0, 0);
    glBegin(GL_LINES);
    for (const auto &edge : ground_mesh.edges)
    {
      glVertex3f(ground_mesh.nodes[edge.index_from].pose.position.x(), ground_mesh.nodes[edge.index_from].pose.position.y(),
    ground_mesh.nodes[edge.index_from].pose.position.z()); glVertex3f(ground_mesh.nodes[edge.index_to].pose.position.x(),
    ground_mesh.nodes[edge.index_to].pose.position.y(), ground_mesh.nodes[edge.index_to].pose.position.z());
    }
    glEnd();*/

    //
    surface.render();

    ImGui_ImplOpenGL2_NewFrame();
    ImGui_ImplGLUT_NewFrame();
    ImGui::NewFrame();

    project_gui();

    ImGui::Render();
    ImGui_ImplOpenGL2_RenderDrawData(ImGui::GetDrawData());

    glutSwapBuffers();
    glutPostRedisplay();
}

bool initGL(int* argc, char** argv)
{
    glutInit(argc, argv);
    glutInitDisplayMode(GLUT_RGBA | GLUT_DOUBLE);
    glutInitWindowSize(window_width, window_height);

    glutCreateWindow("precision_forestry_tools " HDMAPPING_CONFIGURE_PROJECT_VERSION);

    glutDisplayFunc(display);
    glutMotionFunc(motion);

    // default initialization
    glClearColor(0.0, 0.0, 0.0, 1.0);
    glEnable(GL_DEPTH_TEST);

    // viewport
    glViewport(0, 0, window_width, window_height);

    // projection
    glMatrixMode(GL_PROJECTION);
    glLoadIdentity();
    gluPerspective(60.0, (GLfloat)window_width / (GLfloat)window_height, 0.01, 10000.0);
    glutReshapeFunc(reshape);
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    (void)io;
    // io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;     // Enable
    // Keyboard Controls

    ImGui::StyleColorsDark();
    ImGui_ImplGLUT_Init();
    ImGui_ImplGLUT_InstallFuncs();
    ImGui_ImplOpenGL2_Init();
    return true;
}

void mouse(int glut_button, int state, int x, int y)
{
    ImGuiIO& io = ImGui::GetIO();
    io.MousePos = ImVec2((float)x, (float)y);
    int button = -1;
    if (glut_button == GLUT_LEFT_BUTTON)
        button = 0;
    if (glut_button == GLUT_RIGHT_BUTTON)
        button = 1;
    if (glut_button == GLUT_MIDDLE_BUTTON)
        button = 2;
    if (button != -1 && state == GLUT_DOWN)
        io.MouseDown[button] = true;
    if (button != -1 && state == GLUT_UP)
        io.MouseDown[button] = false;

    if (!io.WantCaptureMouse)
    {
        if (glut_button == GLUT_MIDDLE_BUTTON && state == GLUT_DOWN && io.KeyCtrl)
        {
        }

        if (state == GLUT_DOWN)
        {
            mouse_buttons |= 1 << glut_button;
        }
        else if (state == GLUT_UP)
        {
            mouse_buttons = 0;
        }
        mouse_old_x = x;
        mouse_old_y = y;
    }
}

void wheel(int button, int dir, int x, int y)
{
    if (dir > 0)
    {
        if (is_ortho)
        {
            camera_ortho_xy_view_zoom -= 0.1f * camera_ortho_xy_view_zoom;

            if (camera_ortho_xy_view_zoom < 0.1)
            {
                camera_ortho_xy_view_zoom = 0.1;
            }
        }
        else
        {
            translate_z -= 0.05f * translate_z;
        }
    }
    else
    {
        if (is_ortho)
        {
            camera_ortho_xy_view_zoom += 0.1 * camera_ortho_xy_view_zoom;
        }
        else
        {
            translate_z += 0.05f * translate_z;
        }
    }

    return;
}

int main(int argc, char* argv[])
{
    initGL(&argc, argv);
    glutDisplayFunc(display);
    glutMouseFunc(mouse);
    glutMotionFunc(motion);
    glutMouseWheelFunc(wheel);
    glutMainLoop();

    ImGui_ImplOpenGL2_Shutdown();
    ImGui_ImplGLUT_Shutdown();

    ImGui::DestroyContext();
    return 0;
}
