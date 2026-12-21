#pragma once

#include "raylib.h"

#include <Eigen/Core>

#include <functional>
#include <string>
#include <string_view>
#include <vector>

namespace raylib_widgets
{
    //! Finds the front-most point within `radius` of a pick ray. Feed every candidate point to test().
    class RayPointPicker
    {
    public:
        //! @param ortho with an orthographic camera, points behind the ray origin are kept.
        RayPointPicker(const Eigen::Vector3d& origin, const Eigen::Vector3d& direction, double radius, bool ortho);

        //! Returns true if `p` became the front-most point so far.
        bool test(const Eigen::Vector3d& p);
        bool found() const
        {
            return found_;
        }
        const Eigen::Vector3d& point() const
        {
            return point_;
        }

    private:
        Eigen::Vector3d origin_;
        Eigen::Vector3d direction_;
        double radius_sq_;
        bool ortho_;
        double best_depth_;
        bool found_ = false;
        Eigen::Vector3d point_ = Eigen::Vector3d::Zero();
    };

    //! Point-to-point distance measurement shared by the point cloud viewers: the "Measure distance" window,
    //! click handling, 3D preview and labels. The app supplies the picking of a point under the cursor.
    class MeasureTool
    {
    public:
        //! Picks a world point under screen position (x, y); returns false if there is none.
        using PickFn = std::function<bool(int x, int y, Eigen::Vector3d& out)>;

        struct Measurement
        {
            Eigen::Vector3d a; //!< First picked point, world coordinates.
            Eigen::Vector3d b; //!< Second picked point, world coordinates.
        };

        struct Label
        {
            Eigen::Vector3d position; //!< Anchor in world coordinates (the measurement's midpoint).
            std::string text; //!< Measurement number and 3D distance, e.g. "#1: 2.345 m".
            Color color; //!< Yellow for the selected measurement, magenta otherwise.
        };

        //! Window visibility; bind it to a menu item or shortcut.
        bool open = false;
        //! Max distance between the click ray and the picked point.
        float pick_radius_m = 0.05f;

        //! Draws the window while `open`; once closed, turns picking off. A non-empty `note` is shown in orange.
        void gui(std::string_view note = {});
        //! True while left clicks in the 3D view should place points.
        bool isPicking() const
        {
            return open && picking_;
        }
        //! Turns picking off (e.g. when another tool takes the left click); resets the cursor if it was on.
        void stopPicking();
        //! Removes all measurements and an unfinished first point ("Clear all"), e.g. when the measured clouds moved.
        void clear();
        //! Left button press (down) or release in the 3D view. A release close to the press picks a point.
        void onLeftButton(bool down, int x, int y, const PickFn& pick);
        //! Draws the measurements in the current 3D mode; does nothing while the window is closed.
        void draw3D() const;
        //! Distance labels at the measurement midpoints, in world coordinates; empty while the window is closed.
        std::vector<Label> labels() const;

    private:
        bool picking_ = false;
        std::vector<Measurement> measurements_;
        bool has_pending_ = false;
        Eigen::Vector3d pending_ = Eigen::Vector3d::Zero();
        int selected_ = -1;
        int max_click_drag_px_ = 3;
        bool press_pending_ = false;
        int press_x_ = 0;
        int press_y_ = 0;
    };
} // namespace raylib_widgets
