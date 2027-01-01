#include "lidar_hessian.h"

#include <Core/transformations.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>

namespace
{
    constexpr double weak_eigenvalue_ratio = 0.05; // to the largest eigenvalue
    constexpr double weak_normal_share = 0.05; // of all normals; 1/3 when they are spread evenly
    constexpr double strong_coupling = 0.8; // correlation of two parameters
    constexpr double near_axis = 0.9; // cosine of the angle between a direction and a map axis

    std::string percent(double ratio)
    {
        char text[32];
        std::snprintf(text, sizeof(text), "%.1f %%", 100.0 * ratio);
        return text;
    }

    std::string direction_name(const DirectionalBalance& balance, int axis)
    {
        const Eigen::Vector3d direction = balance.directions.col(axis);
        if (direction[axis] >= near_axis)
            return std::string(1, "xyz"[axis]);
        char text[64];
        std::snprintf(text, sizeof(text), "(%.2f, %.2f, %.2f)", direction.x(), direction.y(), direction.z());
        return text;
    }

    //! Directions with an eigenvalue below the limit, e.g. "x (1.2 %) and y (3.0 %)". Empty if there are none.
    std::string weak_directions(const DirectionalBalance& balance, double reference, double limit)
    {
        std::string result;
        for (int axis = 0; axis < 3; ++axis)
        {
            const double ratio = std::max(balance.eigenvalues[axis], 0.0) / reference;
            if (ratio < limit)
                result += (result.empty() ? "" : " and ") + direction_name(balance, axis) + " (" + percent(ratio) + ")";
        }
        return result;
    }

    LidarHessianNote block_note(const std::string& name, const std::string& preposition, const DirectionalBalance& balance)
    {
        const double largest = balance.eigenvalues.maxCoeff();
        if (largest <= 0.0)
            return { name + ": no LiDAR constraints.", true };
        const std::string weak = weak_directions(balance, largest, weak_eigenvalue_ratio);
        if (!weak.empty())
            return { name + ": weak " + preposition + " " + weak + " of the strongest direction.", true };
        int weakest = 0;
        balance.eigenvalues.minCoeff(&weakest);
        return { name + ": no weak direction. The weakest is " + direction_name(balance, weakest) + ", " +
                     percent(balance.eigenvalues[weakest] / largest) + " of the strongest.",
                 false };
    }

    LidarHessianNote coupling_note(const Eigen::Matrix<double, 6, 6>& hessian)
    {
        static const char* const names[] = { "x", "y", "z", "rot x", "rot y", "rot z" };
        double largest = 0.0;
        int first = 0, second = 0;
        for (int row = 0; row < 6; ++row)
        {
            for (int col = 0; col < row; ++col)
            {
                const double scale = hessian(row, row) * hessian(col, col);
                const double correlation = scale > 0.0 ? std::abs(hessian(row, col)) / std::sqrt(scale) : 0.0;
                if (correlation > largest)
                {
                    largest = correlation;
                    first = col;
                    second = row;
                }
            }
        }
        const std::string pair = std::string(names[first]) + " and " + names[second] + " (" + percent(largest) + ")";
        if (largest > strong_coupling)
            return { "Hessian table: " + pair + " are strongly coupled, so an error in one can be hidden by the other.", true };
        if (largest > 0.0)
            return { "Hessian table: no strong coupling. The largest is " + pair + ".", false };
        return { "Hessian table: no coupling between parameters.", false };
    }
} // namespace

void LidarHessian::add_normal(const Eigen::Vector3d& normal)
{
    if (normal.squaredNorm() == 0.0) // a bucket with too few points has no normal
        return;
    normals += normal * normal.transpose();
    ++num_normals;
}

LidarHessian rotate_lidar_hessian(const LidarHessian& lidar_hessian, const Eigen::Matrix3d& rotation)
{
    Eigen::Matrix<double, 6, 6> both = Eigen::Matrix<double, 6, 6>::Zero(); // translations and rotations turn alike
    both.topLeftCorner<3, 3>() = rotation;
    both.bottomRightCorner<3, 3>() = rotation;

    LidarHessian result = lidar_hessian;
    result.hessian = both * lidar_hessian.hessian * both.transpose();
    result.normals = rotation * lidar_hessian.normals * rotation.transpose();
    result.node_rotation = rotation * lidar_hessian.node_rotation;
    return result;
}

DirectionalBalance directional_balance(const Eigen::Matrix3d& information)
{
    DirectionalBalance result;
    const double trace = information.trace();
    if (!information.allFinite() || trace <= 0.0)
        return result;

    const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(information);
    const Eigen::Matrix3d& vectors = solver.eigenvectors();

    // the one-to-one assignment of eigenvectors to axes that aligns them best
    std::array<int, 3> order = { 0, 1, 2 };
    std::array<int, 3> best = order;
    double best_alignment = -1.0;
    do
    {
        double alignment = 0.0;
        for (int axis = 0; axis < 3; ++axis)
            alignment += vectors(axis, order[axis]) * vectors(axis, order[axis]);
        if (alignment > best_alignment)
        {
            best_alignment = alignment;
            best = order;
        }
    } while (std::next_permutation(order.begin(), order.end()));

    for (int axis = 0; axis < 3; ++axis)
    {
        result.eigenvalues[axis] = solver.eigenvalues()[best[axis]];
        result.directions.col(axis) = vectors.col(best[axis]) * (vectors(axis, best[axis]) < 0.0 ? -1.0 : 1.0);
    }
    result.balance = std::clamp(3.0 * solver.eigenvalues()[0] / trace, 0.0, 1.0);
    return result;
}

Eigen::Vector3d inverse_eigenvalue_radii(const DirectionalBalance& balance, double size)
{
    constexpr double max_elongation = 20.0; // an unconstrained direction would be infinitely long
    const double largest = balance.eigenvalues.maxCoeff();
    if (largest <= 0.0)
        return Eigen::Vector3d::Zero();
    const Eigen::Vector3d ratios = (balance.eigenvalues / largest).cwiseMax(1.0 / max_elongation);
    return size * ratios.cwiseInverse();
}

Eigen::Matrix<double, 6, 6> sum_lidar_hessian(const std::vector<PointToPointSums>& pose_sums, const std::vector<Eigen::Affine3d>& poses)
{
    Eigen::Matrix<double, 6, 6> result = Eigen::Matrix<double, 6, 6>::Zero();
    for (size_t p = 0; p < std::min(pose_sums.size(), poses.size()); ++p)
    {
        const PoseTerms terms(pose_tait_bryan_from_affine_matrix(poses[p]));
        if (std::abs(terms.cos_fi) < 1e-6)
            continue;

        Eigen::Matrix<double, 6, 6> tait_bryan;
        size_t k = 0;
        for (int row = 0; row < 6; ++row)
            for (int col = 0; col <= row; ++col)
                tait_bryan(row, col) = tait_bryan(col, row) = pose_sums[p].values[k++];

        // columns: map axes of the rotations by om, fi and ka, for R = Rx(om) * Ry(fi) * Rz(ka)
        Eigen::Matrix3d axes;
        axes << 1.0, 0.0, terms.sin_fi, //
            0.0, terms.cos_om, -terms.sin_om * terms.cos_fi, //
            0.0, terms.sin_om, terms.cos_om * terms.cos_fi;

        Eigen::Matrix<double, 6, 6> to_tait_bryan = Eigen::Matrix<double, 6, 6>::Identity();
        to_tait_bryan.block<3, 3>(3, 3) = axes.inverse();
        result += to_tait_bryan.transpose() * tait_bryan * to_tait_bryan;
    }
    return result;
}

Eigen::Matrix<double, 6, 6> scale_hessian_for_colors(const Eigen::Matrix<double, 6, 6>& hessian)
{
    const double translation = hessian.diagonal().head<3>().maxCoeff();
    const double rotation = hessian.diagonal().tail<3>().maxCoeff();
    if (!hessian.allFinite() || translation <= 0.0 || rotation <= 0.0)
        return Eigen::Matrix<double, 6, 6>::Zero();

    Eigen::Matrix<double, 6, 1> scale;
    scale << Eigen::Vector3d::Constant(1.0 / std::sqrt(translation)), Eigen::Vector3d::Constant(1.0 / std::sqrt(rotation));
    return scale.asDiagonal() * hessian * scale.asDiagonal();
}

std::vector<LidarHessianNote> interpret_lidar_hessian(const LidarHessian& lidar_hessian)
{
    const DirectionalBalance translation = directional_balance(lidar_hessian.hessian.topLeftCorner<3, 3>());
    const DirectionalBalance rotation = directional_balance(lidar_hessian.hessian.bottomRightCorner<3, 3>());
    const DirectionalBalance normals = directional_balance(lidar_hessian.normals);

    std::vector<LidarHessianNote> notes;
    notes.push_back(block_note("Translation", "along", translation));
    notes.push_back(block_note("Rotation", "about", rotation));

    const double normals_trace = lidar_hessian.normals.trace();
    if (normals_trace <= 0.0)
        notes.push_back({ "Normals table: no matched normals.", true });
    else if (const std::string weak = weak_directions(normals, normals_trace, weak_normal_share); !weak.empty())
        notes.push_back({ "Normals table: few surfaces face " + weak + " of all normals.", true });
    else
        notes.push_back({ "Normals table: surfaces face all three directions.", false });

    notes.push_back(coupling_note(lidar_hessian.hessian));

    const bool translation_weak = notes[0].warning;
    const bool rotation_weak = notes[1].warning;
    const bool normals_weak = notes[2].warning;
    if (translation_weak && normals_weak)
        notes.push_back({ "Summary: weak geometry. The position can drift in the weak direction; the motion model holds it there.", true });
    else if (translation_weak)
        notes.push_back({ "Summary: surfaces are varied, but the weighted points hold the position weakly in one direction.", true });
    else if (normals_weak)
        notes.push_back(
            { "Summary: the position relies on few surfaces in one direction. They may be noise raised by the weighting.", true });
    else if (rotation_weak)
        notes.push_back({ "Summary: position well held, orientation relies more on the motion model.", true });
    else if (notes[3].warning)
        notes.push_back({ "Summary: no weak direction on its own, but two parameters are hard to tell apart.", true });
    else
        notes.push_back({ "Summary: LiDAR constrains position and orientation in all directions.", false });
    return notes;
}
