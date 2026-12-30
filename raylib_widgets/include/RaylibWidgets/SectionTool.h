#pragma once

#include <Eigen/Geometry>

namespace raylib_widgets
{
    struct OrbitCamera;

    //! Section view shared by the point cloud viewers: the "Section view" window, 3D plane preview and gizmo.
    //! Two planes cut the point clouds; only the points between them stay visible. The app passes clipPlanes()
    //! to its ScanRenderer(s) and skips the clipped points when picking.
    class SectionTool
    {
    public:
        static constexpr int kPlaneCount = 2;

        //! Window visibility; bind it to a menu item.
        bool open = false;

        //! Draws the window while `open`. The first time, places the planes around `center`.
        void gui(const Eigen::Vector3d& center);
        //! Draws the shown planes and the gizmo of the selected plane while `open`. Call inside the ImGui frame, with the
        //! 3D projection and modelview still set. Without `gizmo_enabled` the gizmo is drawn disabled (grey) and
        //! ignores the mouse, e.g. while a left click picks points.
        void draw3D(const OrbitCamera& camera, bool gizmo_enabled = true);
        //! Writes the active planes as (normal, d): a point p is kept when normal.dot(p) + d >= 0. Returns their
        //! number, 0 while the window is closed or the section is disabled.
        int clipPlanes(Eigen::Vector4d out[kPlaneCount]) const;
        //! True if `p` is on the kept side of each of the `count` planes.
        static bool keeps(const Eigen::Vector4d* planes, int count, const Eigen::Vector3d& p);
        //! True while the window is open and a plane, or both planes together, has the gizmo.
        bool gizmoActive() const;

    private:
        static constexpr int kGizmoNone = -1;
        static constexpr int kGizmoSlab = kPlaneCount; //!< both planes together

        struct Plane
        {
            bool used = true; //!< cuts the points
            bool show = true; //!< drawn in 3D; a hidden plane still cuts
            bool flip = false;
            Eigen::Affine3d local_pose = Eigen::Affine3d::Identity(); //!< relative to slab_pose_
        };

        Eigen::Affine3d planeWorldPose(int i) const
        {
            return slab_pose_ * planes_[i].local_pose;
        }

        bool enabled_ = true;
        bool initialized_ = false;
        Eigen::Affine3d slab_pose_ = Eigen::Affine3d::Identity(); //!< moves both planes together
        Plane planes_[kPlaneCount];
        int gizmo_plane_ = kGizmoNone; //!< kGizmoNone, a plane index or kGizmoSlab
        float display_half_size_ = 10.0f;
    };
} // namespace raylib_widgets
