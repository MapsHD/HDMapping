#include <pch/pch.h>

#include <Core/control_points.h>

#include <python-scripts/point-to-point-metrics/point_to_point_source_to_target_tait_bryan_wc_jacobian.h>

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cstring>

int ControlPoints::count_linked(const PointClouds& point_clouds_container) const
{
    return static_cast<int>(std::count_if(
        cps.begin(),
        cps.end(),
        [&](const ControlPoint& cp)
        {
            return is_linked(cp, point_clouds_container);
        }));
}

int ControlPoints::add_unlinked(const std::vector<std::string>& names, const std::vector<Eigen::Vector2d>& positions_xy, double sigma_xy)
{
    int added = 0;
    for (size_t k = 0; k < positions_xy.size() && k < names.size(); k++)
    {
        ControlPoint cp{};
        std::strncpy(cp.name, names[k].c_str(), sizeof(cp.name) - 1);
        const bool name_taken = std::any_of(
            cps.begin(),
            cps.end(),
            [&](const ControlPoint& c)
            {
                return std::strcmp(c.name, cp.name) == 0;
            });
        if (name_taken)
        {
            spdlog::info("CP '{}' already exists, skipped", cp.name);
            continue;
        }

        cp.x_target_global = positions_xy[k].x();
        cp.y_target_global = positions_xy[k].y();
        cp.z_target_global = 0.0;
        cp.sigma_x = sigma_xy;
        cp.sigma_y = sigma_xy;
        cp.sigma_z = unknown_height_sigma_z;
        cp.index_to_pose = -1;
        cps.push_back(cp);
        added++;
    }
    return added;
}

#if WITH_GUI == 1
#include <GL/freeglut.h>
#include <imgui.h>
#include <imgui_impl_glut.h>
#include <imgui_impl_opengl2.h>
#include <imgui_internal.h>

static constexpr float ImGuiNumberWidth = 120.0f;
static constexpr const char* xText = "Longitudinal (forward/backward)";
static constexpr const char* yText = "Lateral (left/right)";
static constexpr const char* zText = "Vertical (up/down)";

void ControlPoints::imgui(PointClouds& point_clouds_container, const Eigen::Vector3f& rotation_center)
{
    if (ImGui::Begin("Control Point", &is_imgui))
    {
        ImGui::Checkbox("Draw uncertainty", &draw_uncertainty);
        ImGui::SameLine();
        ImGui::Checkbox("Track pose with camera", &track_pose_with_camera);

        ImGui::Text("Pose index: ");
        ImGui::SameLine();
        ImGui::PushItemWidth(ImGuiNumberWidth);
        ImGui::SliderInt("##lcss", &index_pose, 0, point_clouds_container.point_clouds.size() - 1);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("max %zu", point_clouds_container.point_clouds.size() - 1);
        ImGui::SameLine();
        ImGui::InputInt("##lcsi", &index_pose, 1, 5);
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("max %zu", point_clouds_container.point_clouds.size() - 1);
        if (index_pose < 0)
            index_pose = 0;
        if (index_pose >= point_clouds_container.point_clouds.size() - 1)
            index_pose = point_clouds_container.point_clouds.size() - 1;

        ImGui::Text("To show Control Point (CP) candidate please press 'CTRL'");
        ImGui::Text("To pick point node please press 'CTRL + left/middle mouse'");
        ImGui::Text("At least 3 linked CPs needed!");

        const bool point_picked = index_picked_point != -1;

        if (ImGui::Button("Add unlinked CP"))
        {
            ControlPoint cp{};
            cp.sigma_x = 0.01;
            cp.sigma_y = 0.01;
            cp.sigma_z = 0.01;
            strcpy(cp.name, "default_name");
            cp.index_to_pose = -1;
            cps.push_back(cp);
        }
        if (ImGui::IsItemHovered())
            ImGui::SetTooltip("CP with target coordinates only. Type them, then link it with 'Link to picked point'");

        if (point_picked)
        {
            ImGui::SameLine();
            if (ImGui::Button("Add CP"))
            {
                ControlPoint cp; // = picked_control_point;
                cp.x_source_local = point_clouds_container.point_clouds[index_pose].points_local[index_picked_point].x();
                cp.y_source_local = point_clouds_container.point_clouds[index_pose].points_local[index_picked_point].y();
                cp.z_source_local = point_clouds_container.point_clouds[index_pose].points_local[index_picked_point].z();

                cp.x_target_global = rotation_center.x();
                cp.y_target_global = rotation_center.y();
                cp.z_target_global = rotation_center.z();

                cp.sigma_x = 0.01;
                cp.sigma_y = 0.01;
                cp.sigma_z = 0.01;
                strcpy(cp.name, "default_name");
                cp.index_to_pose = index_pose;

                cps.push_back(cp);

                index_picked_point = -1;
            }
        }

        ImGui::NewLine();
        ImGui::Separator();
        ImGui::NewLine();

        int remove_gcp_index = -1;
        for (int i = 0; i < cps.size(); i++)
        {
            const auto gui_text = (std::string("CP_") + std::to_string(i) + " [" + cps[i].name + "]");
            ImGui::Text("%s", gui_text.c_str());
            ImGui::SameLine();
            if (ImGui::Button(("Remove##" + std::to_string(i)).c_str()))
            {
                remove_gcp_index = i;
            }

            if (is_linked(cps[i], point_clouds_container))
                ImGui::Text("linked to scan [%d]", cps[i].index_to_pose);
            else
                ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.0f, 1.0f), "unlinked");
            if (point_picked)
            {
                ImGui::SameLine();
                if (ImGui::Button(("Link to picked point##" + std::to_string(i)).c_str()))
                {
                    const Eigen::Vector3d& p = point_clouds_container.point_clouds[index_pose].points_local[index_picked_point];
                    cps[i].x_source_local = p.x();
                    cps[i].y_source_local = p.y();
                    cps[i].z_source_local = p.z();
                    cps[i].index_to_pose = index_pose;
                }
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "Use the point picked with CTRL + click in scan [%d] as this CP's source point. Target coordinates are kept",
                        index_pose);
            }
            if (is_linked(cps[i], point_clouds_container))
            {
                ImGui::SameLine();
                if (ImGui::Button(("Set Z from source##" + std::to_string(i)).c_str()))
                {
                    const Eigen::Vector3d source = point_clouds_container.point_clouds[cps[i].index_to_pose].m_pose *
                        Eigen::Vector3d(cps[i].x_source_local, cps[i].y_source_local, cps[i].z_source_local);
                    cps[i].z_target_global = source.z();
                }
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(
                        "Set the target height (Z) to the source point's current height.\n"
                        "For CPs with unknown height, e.g. imported from KMZ/KML. Leaves sigma Z unchanged");
            }

            ImGui::PushItemWidth(ImGuiNumberWidth);

            ImGui::InputText(("CP name##" + std::to_string(i)).c_str(), cps[i].name, IM_ARRAYSIZE(cps[i].name));
            ImGui::SameLine();
            ImGui::Checkbox(("is z_0##" + std::to_string(i)).c_str(), &cps[i].is_z_0);

            if (!cps[i].is_z_0)
            {
                ImGui::Text("sigma [m]:");
                ImGui::InputDouble(("X##" + std::to_string(i)).c_str(), &cps[i].sigma_x, 0.0, 0.0, "%.3f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(xText);
                ImGui::SameLine();
                ImGui::InputDouble(("Y##" + std::to_string(i)).c_str(), &cps[i].sigma_y, 0.0, 0.0, "%.3f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(yText);
                ImGui::SameLine();
                ImGui::InputDouble(("Z##" + std::to_string(i)).c_str(), &cps[i].sigma_z, 0.0, 0.0, "%.3f");
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(zText);

                ImGui::Text("target_global [m]:");
                ImGui::InputDouble(("X##t" + std::to_string(i)).c_str(), &cps[i].x_target_global);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(xText);
                ImGui::SameLine();
                ImGui::InputDouble(("Y##t" + std::to_string(i)).c_str(), &cps[i].y_target_global);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(yText);
                ImGui::SameLine();
                ImGui::InputDouble(("Z##t" + std::to_string(i)).c_str(), &cps[i].z_target_global);
                if (ImGui::IsItemHovered())
                    ImGui::SetTooltip(zText);
            }
            else
                ImGui::InputDouble(("sigma_z##" + std::to_string(i)).c_str(), &cps[i].sigma_z);
            ImGui::PopItemWidth();

            ImGui::NewLine();
        }

        if (remove_gcp_index != -1)
        {
            std::vector<ControlPoint> new_gcps;
            for (int i = 0; i < cps.size(); i++)
            {
                if (i != remove_gcp_index)
                {
                    new_gcps.push_back(cps[i]);
                }
            }
            cps = new_gcps;
        }

        if (count_linked(point_clouds_container) >= 3)
        {
            if (ImGui::Button("Register session to CPs"))
            {
                ////////////////////////////////////
                TaitBryanPose pose_s;
                pose_s.px = 0.0;
                pose_s.py = 0.0;
                pose_s.pz = 0.0;
                pose_s.om = 0.0;
                pose_s.fi = 0.0;
                pose_s.ka = 0.0;

                std::vector<Eigen::Triplet<double>> tripletListA;
                std::vector<Eigen::Triplet<double>> tripletListP;
                std::vector<Eigen::Triplet<double>> tripletListB;

                // GCPs
                for (int i = 0; i < cps.size(); i++)
                {
                    if (!is_linked(cps[i], point_clouds_container))
                        continue;
                    if (!cps[i].is_z_0)
                    {
                        Eigen::Vector3d p_s(cps[i].x_source_local, cps[i].y_source_local, cps[i].z_source_local);
                        p_s = point_clouds_container.point_clouds[cps[i].index_to_pose].m_pose * p_s;

                        Eigen::Matrix<double, 3, 6, Eigen::RowMajor> jacobian;

                        point_to_point_source_to_target_tait_bryan_wc_jacobian(
                            jacobian, pose_s.px, pose_s.py, pose_s.pz, pose_s.om, pose_s.fi, pose_s.ka, p_s.x(), p_s.y(), p_s.z());

                        double delta_x;
                        double delta_y;
                        double delta_z;
                        Eigen::Vector3d p_t(cps[i].x_target_global, cps[i].y_target_global, cps[i].z_target_global);
                        point_to_point_source_to_target_tait_bryan_wc(
                            delta_x,
                            delta_y,
                            delta_z,
                            pose_s.px,
                            pose_s.py,
                            pose_s.pz,
                            pose_s.om,
                            pose_s.fi,
                            pose_s.ka,
                            p_s.x(),
                            p_s.y(),
                            p_s.z(),
                            p_t.x(),
                            p_t.y(),
                            p_t.z());

                        int ir = tripletListB.size();
                        int ic = 0;

                        for (int row = 0; row < 3; row++)
                        {
                            for (int col = 0; col < 6; col++)
                            {
                                if (jacobian(row, col) != 0.0)
                                {
                                    tripletListA.emplace_back(ir + row, ic + col, -jacobian(row, col));
                                }
                            }
                        }
                        tripletListP.emplace_back(ir + 0, ir + 0, 1.0 / (cps[i].sigma_x * cps[i].sigma_x));
                        tripletListP.emplace_back(ir + 1, ir + 1, 1.0 / (cps[i].sigma_y * cps[i].sigma_y));
                        tripletListP.emplace_back(ir + 2, ir + 2, 1.0 / (cps[i].sigma_z * cps[i].sigma_z));

                        tripletListB.emplace_back(ir, 0, delta_x);
                        tripletListB.emplace_back(ir + 1, 0, delta_y);
                        tripletListB.emplace_back(ir + 2, 0, delta_z);

                        std::cout << "cps: delta_x " << delta_x << " delta_y " << delta_y << " delta_z " << delta_z << std::endl;
                    }
                    else
                    {
                        Eigen::Vector3d p_s(cps[i].x_source_local, cps[i].y_source_local, cps[i].z_source_local);
                        p_s = point_clouds_container.point_clouds[cps[i].index_to_pose].m_pose * p_s;

                        Eigen::Matrix<double, 3, 6, Eigen::RowMajor> jacobian;

                        point_to_point_source_to_target_tait_bryan_wc_jacobian(
                            jacobian, pose_s.px, pose_s.py, pose_s.pz, pose_s.om, pose_s.fi, pose_s.ka, p_s.x(), p_s.y(), p_s.z());

                        double delta_x;
                        double delta_y;
                        double delta_z;
                        Eigen::Vector3d p_t(cps[i].x_target_global, cps[i].y_target_global, 0.0);
                        point_to_point_source_to_target_tait_bryan_wc(
                            delta_x,
                            delta_y,
                            delta_z,
                            pose_s.px,
                            pose_s.py,
                            pose_s.pz,
                            pose_s.om,
                            pose_s.fi,
                            pose_s.ka,
                            p_s.x(),
                            p_s.y(),
                            p_s.z(),
                            p_t.x(),
                            p_t.y(),
                            p_t.z());

                        int ir = tripletListB.size();
                        int ic = 0;

                        for (int row = 0; row < 3; row++)
                        {
                            for (int col = 0; col < 6; col++)
                            {
                                if (jacobian(row, col) != 0.0)
                                {
                                    tripletListA.emplace_back(ir + row, ic + col, -jacobian(row, col));
                                }
                            }
                        }
                        tripletListP.emplace_back(ir + 0, ir + 0, 0.000001);
                        tripletListP.emplace_back(ir + 1, ir + 1, 0.000001);
                        tripletListP.emplace_back(ir + 2, ir + 2, 1.0 / (cps[i].sigma_z * cps[i].sigma_z));

                        tripletListB.emplace_back(ir, 0, delta_x);
                        tripletListB.emplace_back(ir + 1, 0, delta_y);
                        tripletListB.emplace_back(ir + 2, 0, delta_z);

                        std::cout << "cps: delta_z " << delta_z << std::endl;
                    }
                }

                Eigen::SparseMatrix<double> matA(tripletListB.size(), 6);
                Eigen::SparseMatrix<double> matP(tripletListB.size(), tripletListB.size());
                Eigen::SparseMatrix<double> matB(tripletListB.size(), 1);

                matA.setFromTriplets(tripletListA.begin(), tripletListA.end());
                matP.setFromTriplets(tripletListP.begin(), tripletListP.end());
                matB.setFromTriplets(tripletListB.begin(), tripletListB.end());

                Eigen::SparseMatrix<double> AtPA(6, 6);
                Eigen::SparseMatrix<double> AtPB(6, 1);

                {
                    Eigen::SparseMatrix<double> AtP = matA.transpose() * matP;
                    AtPA = (AtP)*matA;
                    AtPB = (AtP)*matB;
                }

                tripletListA.clear();
                tripletListP.clear();
                tripletListB.clear();

                std::cout << "AtPA.size: " << AtPA.size() << std::endl;
                std::cout << "AtPB.size: " << AtPB.size() << std::endl;

                std::cout << "start solving AtPA=AtPB" << std::endl;
                Eigen::SimplicialCholesky<Eigen::SparseMatrix<double>> solver(AtPA);

                std::cout << "x = solver.solve(AtPB)" << std::endl;
                Eigen::SparseMatrix<double> x = solver.solve(AtPB);

                std::vector<double> h_x;

                for (int k = 0; k < x.outerSize(); ++k)
                {
                    for (Eigen::SparseMatrix<double>::InnerIterator it(x, k); it; ++it)
                    {
                        h_x.push_back(it.value());
                    }
                }

                std::cout << "h_x.size(): " << h_x.size() << std::endl;

                if (h_x.size() == 6)
                {
                    std::cout << "AtPA=AtPB SOLVED" << std::endl;
                    pose_s.px = h_x[0];
                    pose_s.py = h_x[1];
                    pose_s.pz = h_x[2];
                    pose_s.om = h_x[3];
                    pose_s.fi = h_x[4];
                    pose_s.ka = h_x[5];

                    auto m_pose = affine_matrix_from_pose_tait_bryan(pose_s);

                    for (size_t i = 0; i < point_clouds_container.point_clouds.size(); i++)
                    {
                        point_clouds_container.point_clouds[i].m_pose = m_pose * point_clouds_container.point_clouds[i].m_pose;
                        point_clouds_container.point_clouds[i].pose =
                            pose_tait_bryan_from_affine_matrix(point_clouds_container.point_clouds[i].m_pose);
                        point_clouds_container.point_clouds[i].gui_translation[0] = point_clouds_container.point_clouds[i].pose.px;
                        point_clouds_container.point_clouds[i].gui_translation[1] = point_clouds_container.point_clouds[i].pose.py;
                        point_clouds_container.point_clouds[i].gui_translation[2] = point_clouds_container.point_clouds[i].pose.pz;
                        point_clouds_container.point_clouds[i].gui_rotation[0] = rad2deg(point_clouds_container.point_clouds[i].pose.om);
                        point_clouds_container.point_clouds[i].gui_rotation[1] = rad2deg(point_clouds_container.point_clouds[i].pose.fi);
                        point_clouds_container.point_clouds[i].gui_rotation[2] = rad2deg(point_clouds_container.point_clouds[i].pose.ka);
                    }
                }
                else
                {
                    std::cout << "AtPA=AtPB FAILED" << std::endl;
                }
            }
            if (ImGui::IsItemHovered())
                ImGui::SetTooltip("trajectory is rigid");
        }
        ImGui::End();
    }
    return;
}

void ControlPoints::render(const PointClouds& point_clouds_container, bool show_pc)
{
    if (show_pc)
    {
        if (index_pose < point_clouds_container.point_clouds.size() && point_clouds_container.point_clouds.size() > 0)
        {
            glColor3f(1.0, 0.0, 0.0);
            glPointSize(1.0);
            glBegin(GL_POINTS);
            for (int i = 0; i < point_clouds_container.point_clouds[index_pose].points_local.size(); i++)
            {
                glColor3f(
                    point_clouds_container.point_clouds[index_pose].intensities[i],
                    0.0,
                    1 - point_clouds_container.point_clouds[index_pose].intensities[i]);
                auto p = point_clouds_container.point_clouds[index_pose].m_pose *
                    point_clouds_container.point_clouds[index_pose].points_local[i];
                glVertex3f(p.x(), p.y(), p.z());
            }
            glEnd();

            glColor3f(0.0, 1.0, 0.0);
            glLineWidth(2.0);
            glBegin(GL_LINE_STRIP);
            for (int i = 0; i < point_clouds_container.point_clouds[index_pose].local_trajectory.size(); i++)
            {
                auto pose = point_clouds_container.point_clouds[index_pose].m_pose *
                    point_clouds_container.point_clouds[index_pose].local_trajectory[i].m_pose;
                glVertex3f(pose(0, 3), pose(1, 3), pose(2, 3));
            }

            glEnd();
            glLineWidth(1.0);
        }
    }

    for (int i = 0; i < cps.size(); i++)
    {
        const bool linked = is_linked(cps[i], point_clouds_container);
        Eigen::Vector3d p(cps[i].x_source_local, cps[i].y_source_local, cps[i].z_source_local);
        Eigen::Vector3d c = linked ? point_clouds_container.point_clouds[cps[i].index_to_pose].m_pose * p : Eigen::Vector3d::Zero();

        Eigen::Vector3d g(cps[i].x_target_global, cps[i].y_target_global, cps[i].z_target_global);

        glColor3f(0.7f, 0.3f, 0.5f);
        glBegin(GL_LINES);
        glVertex3f(g.x() - 0.05, g.y(), g.z());
        glVertex3f(g.x() + 0.05, g.y(), g.z());

        glVertex3f(g.x(), g.y() - 0.05, g.z());
        glVertex3f(g.x(), g.y() + 0.05, g.z());

        glVertex3f(g.x() - 0.01, g.y(), g.z());
        glVertex3f(g.x() + 0.01, g.y(), g.z());

        glVertex3f(g.x(), g.y() - 0.01, g.z());
        glVertex3f(g.x(), g.y() + 0.01, g.z());

        glVertex3f(g.x(), g.y(), g.z());
        glVertex3f(g.x(), g.y(), g.z());
        glEnd();

        if (linked)
        {
            glColor3f(0.0f, 0.3f, 0.6f);
            glBegin(GL_LINES);
            glVertex3f(c.x(), c.y(), c.z());
            glVertex3f(cps[i].x_target_global, cps[i].y_target_global, cps[i].z_target_global);
            glEnd();
        }

        if (draw_uncertainty)
        {
            Eigen::Matrix3d covar;
            if (cps[i].is_z_0)
            {
                covar(0, 0) = 0.01 * 0.01;
                covar(0, 1) = 0;
                covar(0, 2) = 0;

                covar(1, 0) = 0;
                covar(1, 1) = 0.01 * 0.01;
                covar(1, 2) = 0;

                covar(2, 0) = 0;
                covar(2, 1) = 0;
                covar(2, 2) = cps[i].sigma_z * cps[i].sigma_z;
            }
            else
            {
                covar(0, 0) = cps[i].sigma_x * cps[i].sigma_x;
                covar(0, 1) = 0;
                covar(0, 2) = 0;

                covar(1, 0) = 0;
                covar(1, 1) = cps[i].sigma_y * cps[i].sigma_y;
                covar(1, 2) = 0;

                covar(2, 0) = 0;
                covar(2, 1) = 0;
                covar(2, 2) = cps[i].sigma_z * cps[i].sigma_z;
            }
            Eigen::Vector3d gcp(cps[i].x_target_global, cps[i].y_target_global, cps[i].z_target_global);
            draw_ellipse(covar, gcp, Eigen::Vector3f(0.5, 0.5, 0.5), 1.0f);
        }

        glColor3f(0, 0, 0);
        glRasterPos3f(cps[i].x_target_global, cps[i].y_target_global, cps[i].z_target_global + 0.1);
        glutBitmapString(GLUT_BITMAP_TIMES_ROMAN_24, (const unsigned char*)cps[i].name);

        glRasterPos3f(cps[i].x_target_global, cps[i].y_target_global, cps[i].z_target_global);
        glutBitmapString(GLUT_BITMAP_TIMES_ROMAN_10, (const unsigned char*)(("CP_" + std::to_string(i)).c_str()));

        if (linked)
        {
            glColor3f(0.7f, 0.3f, 0.5f);
            glRasterPos3f(c.x(), c.y(), c.z());
            glutBitmapString(
                GLUT_BITMAP_TIMES_ROMAN_10, (const unsigned char*)(("CP_" + std::to_string(i) + ": initial location").c_str()));
        }
    }

    return;
}

void ControlPoints::draw_ellipse(const Eigen::Matrix3d& covar, const Eigen::Vector3d& mean, const Eigen::Vector3f& color, float nstd)
{
    Eigen::LLT<Eigen::Matrix<double, 3, 3>> cholSolver(covar);
    Eigen::Matrix3d transform = cholSolver.matrixL();

    const double pi = 3.141592;
    const double di = 0.02;
    const double dj = 0.04;
    const double du = di * 2 * pi;
    const double dv = dj * pi;
    glColor3f(color.x(), color.y(), color.z());

    for (double i = 0; i < 1.0; i += di) // horizonal
    {
        for (double j = 0; j < 1.0; j += dj) // vertical
        {
            double u = i * 2 * pi; // 0     to  2pi
            double v = (j - 0.5) * pi; //-pi/2 to pi/2

            const Eigen::Vector3d pp0(cos(v) * cos(u), cos(v) * sin(u), sin(v));
            const Eigen::Vector3d pp1(cos(v) * cos(u + du), cos(v) * sin(u + du), sin(v));
            const Eigen::Vector3d pp2(cos(v + dv) * cos(u + du), cos(v + dv) * sin(u + du), sin(v + dv));
            const Eigen::Vector3d pp3(cos(v + dv) * cos(u), cos(v + dv) * sin(u), sin(v + dv));
            Eigen::Vector3d tp0 = transform * (nstd * pp0) + mean;
            Eigen::Vector3d tp1 = transform * (nstd * pp1) + mean;
            Eigen::Vector3d tp2 = transform * (nstd * pp2) + mean;
            Eigen::Vector3d tp3 = transform * (nstd * pp3) + mean;

            glBegin(GL_LINE_LOOP);
            glVertex3dv(tp0.data());
            glVertex3dv(tp1.data());
            glVertex3dv(tp2.data());
            glVertex3dv(tp3.data());
            glEnd();
        }
    }
}
#endif