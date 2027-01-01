#pragma once

// TODO(mwlasiuk) : do this at the end (print -> spdlog) as it is .h and not cpp + hpp and that breaks some subprojects ...

#include <Core/cloud_rgb.h>
#include <Core/session.h>

#include <algorithm>
#include <array>
#include <filesystem>
#include <iostream>
#include <iterator>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Eigen>
#include <laszip/laszip_api.h>

namespace fs = std::filesystem;

class LazWriter
{
public:
    LazWriter() = default;
    ~LazWriter()
    {
        if (writer_)
            close();
    }

    LazWriter(const LazWriter&) = delete;
    LazWriter& operator=(const LazWriter&) = delete;

    //! with_rgb writes LAS point format 3 (format 1 + rgb) instead of format 1. A non-zero `epsg` writes that projected
    //! CRS to the header (GeoTIFF keys), so GIS tools such as QGIS place the points without asking.
    bool open(const std::string& filename, double offset_x, double offset_y, double offset_z, bool with_rgb = false, int epsg = 0)
    {
        constexpr double scale = 0.0001;

        if (laszip_create(&writer_))
        {
            fprintf(stderr, "DLL ERROR: creating laszip writer\n");
            return false;
        }

        laszip_header* header;
        if (laszip_get_header_pointer(writer_, &header))
        {
            fprintf(stderr, "DLL ERROR: getting header pointer from laszip writer\n");
            return false;
        }

        header->file_source_ID = 4711;
        header->global_encoding = (1 << 0);
        header->version_major = 1;
        header->version_minor = 2;
        header->point_data_format = with_rgb ? 3 : 1;
        header->point_data_record_length = with_rgb ? 34 : 28;
        header->number_of_point_records = 0;
        header->number_of_points_by_return[0] = 0;
        header->number_of_points_by_return[1] = 0;
        header->x_scale_factor = scale;
        header->y_scale_factor = scale;
        header->z_scale_factor = scale;
        header->x_offset = offset_x;
        header->y_offset = offset_y;
        header->z_offset = offset_z;

        if (epsg > 0)
        {
            // GTModelType = projected, GTRasterType = pixel is area, ProjectedCSType = epsg. LASzip adds the directory header.
            const laszip_geokey_struct keys[] = {
                { 1024, 0, 1, 1 },
                { 1025, 0, 1, 1 },
                { 3072, 0, 1, static_cast<laszip_U16>(epsg) },
            };
            if (laszip_set_geokeys(writer_, 3, keys))
            {
                fprintf(stderr, "DLL ERROR: setting geokeys (EPSG:%d)\n", epsg);
                return false;
            }
        }

        laszip_BOOL compress = (strstr(filename.c_str(), ".laz") != 0);
        if (laszip_open_writer(writer_, filename.c_str(), compress))
        {
            fprintf(stderr, "DLL ERROR: opening laszip writer for '%s'\n", filename.c_str());
            return false;
        }

        // fprintf(stderr, "writing %scompressed file '%s'\n", (compress ? "" : "un"), filename.c_str());

        if (laszip_get_point_pointer(writer_, &point_))
        {
            fprintf(stderr, "DLL ERROR: getting point pointer from laszip writer\n");
            return false;
        }

        return true;
    }

    bool writePoint(
        const Eigen::Vector3d& position,
        unsigned short intensity,
        double timestamp,
        double offset_x,
        double offset_y,
        double offset_z,
        unsigned short point_source_id = 0,
        const uint8_t* rgb = nullptr)
    {
        point_->intensity = intensity;
        if (rgb)
        {
            // 8-bit -> 16-bit LAS convention (value * 256), matching the readers' value / 256
            point_->rgb[0] = static_cast<laszip_U16>(rgb[0]) << 8;
            point_->rgb[1] = static_cast<laszip_U16>(rgb[1]) << 8;
            point_->rgb[2] = static_cast<laszip_U16>(rgb[2]) << 8;
        }
        point_->return_number = 1;
        point_->number_of_returns = 1;
        point_->gps_time = timestamp * 1e9;
        point_->point_source_ID = point_source_id;

        laszip_F64 coordinates[3];
        coordinates[0] = position.x() + offset_x;
        coordinates[1] = position.y() + offset_y;
        coordinates[2] = position.z() + offset_z;

        if (laszip_set_coordinates(writer_, coordinates))
        {
            fprintf(stderr, "DLL ERROR: setting coordinates\n");
            return false;
        }

        if (laszip_write_point(writer_))
        {
            fprintf(stderr, "DLL ERROR: writing point\n");
            return false;
        }

        if (laszip_update_inventory(writer_))
        {
            fprintf(stderr, "DLL ERROR: updating inventory\n");
            return false;
        }

        return true;
    }

    //! Finishes the file. False if LASzip reports an error, e.g. because the disk is full (not for .las).
    bool close()
    {
        if (!writer_)
            return true;

        // LASzip crashes if a writer that failed to close is closed again, so the destructor must not see it.
        const laszip_POINTER writer = std::exchange(writer_, nullptr);
        point_ = nullptr;

        laszip_I64 p_count = 0;
        bool ok = true;
        if (laszip_get_point_count(writer, &p_count))
        {
            fprintf(stderr, "DLL ERROR: getting point count\n");
            ok = false;
        }

        if (laszip_close_writer(writer))
        {
            fprintf(stderr, "DLL ERROR: closing laszip writer\n");
            ok = false;
        }

        if (laszip_destroy(writer))
        {
            fprintf(stderr, "DLL ERROR: destroying laszip writer\n");
            ok = false;
        }

        if (ok)
            fprintf(stderr, "successfully written %lld points\n", p_count);
        return ok;
    }

private:
    laszip_POINTER writer_ = nullptr;
    laszip_point* point_ = nullptr;
};

inline bool exportLaz(
    const std::string& filename,
    const std::vector<Eigen::Vector3d>& pointcloud,
    const std::vector<unsigned short>& intensity,
    const std::vector<double>& timestamps,
    double offset_x = 0.0,
    double offset_y = 0.0,
    double offset_alt = 0.0,
    const std::vector<unsigned short>* point_source_ids = nullptr,
    const std::vector<std::array<uint8_t, 3>>* colors = nullptr,
    int epsg = 0)
{
    const bool with_rgb = colors && colors->size() == pointcloud.size() && !colors->empty();

    LazWriter writer;
    if (!writer.open(filename, offset_x, offset_y, offset_alt, with_rgb, epsg))
        return false;

    for (size_t i = 0; i < pointcloud.size(); i++)
    {
        const unsigned short psid = (point_source_ids && i < point_source_ids->size()) ? (*point_source_ids)[i] : 0;
        const uint8_t* rgb = with_rgb ? (*colors)[i].data() : nullptr;
        if (!writer.writePoint(pointcloud[i], intensity[i], timestamps[i], offset_x, offset_y, offset_alt, psid, rgb))
            return false;
    }

    return writer.close();
}

//! copy_rgb: copy the points' colours; otherwise they are written black if the input point format has RGB.
inline void save_processed_pc(
    const fs::path& file_path_in,
    const fs::path& file_path_put,
    const Eigen::Affine3d& m_pose,
    const Eigen::Vector3d& offset,
    bool override_compressed = false,
    unsigned short point_source_id = 0,
    bool copy_rgb = false)
{
    std::cout << "processing: " << file_path_in << std::endl;

    laszip_POINTER laszip_reader;
    if (laszip_create(&laszip_reader))
    {
        fprintf(stderr, "DLL ERROR: creating laszip reader\n");
        std::abort();
    }

    laszip_POINTER laszip_writer;
    if (laszip_create(&laszip_writer))
    {
        fprintf(stderr, "DLL ERROR: creating laszip reader\n");
        std::abort();
    }

    const std::string file_name_in = file_path_in.string();
    const std::string file_name_out = file_path_put.string();

    laszip_BOOL is_compressed = 0;
    if (laszip_open_reader(laszip_reader, file_name_in.c_str(), &is_compressed))
    {
        fprintf(stderr, "DLL ERROR: opening laszip reader for '%s'\n", file_name_in.c_str());
        std::abort();
    }
    std::cout << "compressed : " << is_compressed << std::endl;

    laszip_header* header;

    if (laszip_get_header_pointer(laszip_reader, &header))
    {
        fprintf(stderr, "DLL ERROR: getting header pointer from laszip reader\n");
        std::abort();
    }

    std::cout << "header min before:" << std::endl;
    std::cout << header->min_x << " " << header->min_y << " " << header->min_z << std::endl;

    std::cout << "header max before:" << std::endl;
    std::cout << header->max_x << " " << header->max_y << " " << header->max_z << std::endl;

    std::cout << "header before:" << std::endl;
    std::cout << header->x_offset << " " << header->y_offset << " " << header->z_offset << std::endl;

    header->x_offset = offset.x();
    header->y_offset = offset.y();
    header->z_offset = offset.z();

    if (laszip_set_header(laszip_writer, header))
    {
        fprintf(stderr, "DLL ERROR: setting header pointer from laszip reader\n");
        std::abort();
    }

    fprintf(stderr, "file '%s' contains %u points\n", file_name_in.c_str(), header->number_of_point_records);

    if (override_compressed)
    {
        is_compressed = 0;
        std::cout << "compressed : " << is_compressed << std::endl;
    }

    if (laszip_open_writer(laszip_writer, file_name_out.c_str(), is_compressed))
    {
        fprintf(stderr, "DLL ERROR: opening laszip writer for '%s'\n", file_name_out.c_str());
        return;
    }

    laszip_point* input_point;
    if (laszip_get_point_pointer(laszip_reader, &input_point))
    {
        fprintf(stderr, "DLL ERROR: getting point pointer from laszip reader\n");
        std::abort();
    }

    laszip_point* output_point;
    if (laszip_get_point_pointer(laszip_writer, &output_point))
    {
        fprintf(stderr, "DLL ERROR: getting point pointer from laszip reader\n");
        std::abort();
    }

    for (uint32_t i = 0; i < header->number_of_point_records; i++)
    {
        if (laszip_read_point(laszip_reader))
        {
            fprintf(stderr, "DLL ERROR: reading point %u\n", i);
            std::abort();
        }

        laszip_F64 input_coordinates[3];
        if (laszip_get_coordinates(laszip_reader, input_coordinates))
        {
            fprintf(stderr, "DLL ERROR: laszip_set_coordinates %u\n", i);
            std::abort();
        }

        Eigen::Vector3d pg = Eigen::Vector3d(input_coordinates[0], input_coordinates[1], input_coordinates[2]);
        pg = m_pose * pg;
        // adjustPoint(input_coordinates, m_pose);
        laszip_F64 output_coordinates[3];
        output_coordinates[0] = pg.x();
        output_coordinates[1] = pg.y();
        output_coordinates[2] = pg.z();

        if (laszip_set_coordinates(laszip_writer, output_coordinates))
        // if (laszip_set_coordinates(laszip_writer, input_coordinates))
        {
            fprintf(stderr, "DLL ERROR: laszip_set_coordinates %u\n", i);
            std::abort();
        }
        output_point->intensity = input_point->intensity;
        output_point->classification = input_point->classification;
        output_point->num_extra_bytes = input_point->num_extra_bytes;
        output_point->gps_time = input_point->gps_time;
        output_point->point_source_ID = point_source_id;
        if (copy_rgb)
            std::copy(std::begin(input_point->rgb), std::end(input_point->rgb), output_point->rgb);
        memcpy(output_point->extra_bytes, input_point->extra_bytes, output_point->num_extra_bytes);

        if (laszip_write_point(laszip_writer))
        {
            fprintf(stderr, "DLL ERROR: writing point %u\n", i);
            return;
        }

        if (laszip_update_inventory(laszip_writer))
        {
            fprintf(stderr, "DLL ERROR: updating inventory for point %u\n", i);
            return;
        }
    }

    // close the reader
    if (laszip_close_reader(laszip_reader))
    {
        fprintf(stderr, "DLL ERROR: closing laszip reader\n");
        return;
    }

    // destroy the reader

    if (laszip_destroy(laszip_reader))
    {
        fprintf(stderr, "DLL ERROR: destroying laszip reader\n");
        return;
    }

    laszip_I64 p_count{ 0 };
    if (laszip_get_point_count(laszip_writer, &p_count))
    {
        fprintf(stderr, "DLL ERROR: getting point count\n");
        return;
    }

    fprintf(stderr, "successfully written %lld points\n", p_count);

    // close the writer

    if (laszip_close_writer(laszip_writer))
    {
        fprintf(stderr, "DLL ERROR: closing laszip writer\n");
        return;
    }

    // destroy the writer

    // ToDo --> solve it
    if (laszip_destroy(laszip_writer))
    {
        fprintf(stderr, "DLL ERROR: destroying laszip writer\n");
        return;
    }

    std::cout << "saving to " << file_path_put << std::endl;
}

inline void points_to_vector(
    const std::vector<Point3Di> points,
    std::vector<Eigen::Affine3d>& trajectory,
    double threshold_output_filter,
    std::vector<int>* index_poses,
    std::vector<Eigen::Vector3d>& pointcloud,
    std::vector<unsigned short>& intensity,
    std::vector<double>& timestamps,
    bool use_first_pose,
    bool save_index_pose,
    std::vector<std::array<uint8_t, 3>>* colors = nullptr)
{
    Eigen::Affine3d m_pose = trajectory[0].inverse();
    for (const auto& org_p : points)
    {
        Point3Di p = org_p;
        if (p.point.norm() > threshold_output_filter)
        {
            if (use_first_pose)
            {
                p.point = m_pose * (trajectory[org_p.index_pose] * org_p.point);
            }
            else
            {
                p.point = trajectory[org_p.index_pose] * org_p.point;
            }
            pointcloud.push_back(p.point);
            intensity.push_back(p.intensity);
            timestamps.push_back(p.timestamp);
            if (colors)
            {
                colors->push_back({ p.rgb[0], p.rgb[1], p.rgb[2] });
            }
            if (save_index_pose)
            {
                if (index_poses)
                {
                    index_poses->push_back(org_p.index_pose);
                }
            }
        }
    }
}

//! Writes the points of `session` that fall inside the active xz/yz/xy intersection slab(s) (within
//! `intersection_width` of the respective plane) to one laz file. Shared by step 2 (one session,
//! picked via a file dialog) and step 3 (one call per session, auto-named -- see
//! export_intersection_all_sessions() in multi_session_registration.cpp).
//! with_rgb: write RGB if a visible scan has colours; scans without colours get grey from their intensity.
inline void save_intersection(
    const Session& session,
    const std::string& output_las_name,
    bool xz_intersection,
    bool yz_intersection,
    bool xy_intersection,
    double intersection_width,
    bool with_rgb = false)
{
    std::vector<Eigen::Vector3d> pointcloud;
    std::vector<unsigned short> intensity;
    std::vector<double> timestamps;
    std::vector<std::array<uint8_t, 3>> colors;
    with_rgb = with_rgb && any_visible_colors(session.point_clouds_container.point_clouds);

    for (auto& p : session.point_clouds_container.point_clouds)
    {
        if (!p.visible)
            continue;

        const CloudRgb rgb(p);
        for (size_t i = 0; i < p.points_local.size(); i++)
        {
            Eigen::Vector3d vp = p.m_pose * p.points_local[i];

            bool is_inside = false;
            if (xz_intersection && fabs(vp.y()) < intersection_width)
                is_inside = true;
            if (yz_intersection && fabs(vp.x()) < intersection_width)
                is_inside = true;
            if (xy_intersection && fabs(vp.z()) < intersection_width)
                is_inside = true;

            if (is_inside)
            {
                pointcloud.push_back(vp);
                intensity.push_back(i < p.intensities.size() ? p.intensities[i] : 0);
                timestamps.push_back(i < p.timestamps.size() ? p.timestamps[i] : 0.0);
                if (with_rgb)
                    colors.push_back(rgb.at(i));
            }
        }
    }

    if (!exportLaz(
            output_las_name,
            pointcloud,
            intensity,
            timestamps,
            session.point_clouds_container.offset.x(),
            session.point_clouds_container.offset.y(),
            session.point_clouds_container.offset.z(),
            nullptr,
            &colors))
    {
        std::cerr << "problem with saving file: " << output_las_name << std::endl;
    }
}

//! with_rgb: write RGB if a visible scan has colours; scans without colours get grey from their intensity.
inline bool save_all_to_las(const Session& session, std::string output_las_name, bool as_local, bool skip_ts_0, bool with_rgb = false)
{
    Eigen::Affine3d first_pose = Eigen::Affine3d::Identity();
    bool found_first_pose = false;

    const auto& offset = session.point_clouds_container.offset;
    const auto& clouds = session.point_clouds_container.point_clouds;

    if (clouds.size() > 65535)
    {
        std::cerr << "warning: more than 65535 scans, point_source_ID capped at 65535\n";
    }

    with_rgb = with_rgb && any_visible_colors(clouds);

    LazWriter writer;
    if (!writer.open(output_las_name, offset.x(), offset.y(), offset.z(), with_rgb))
    {
        std::cout << "problem with saving file: " << output_las_name << std::endl;
        return false;
    }

    for (size_t scan_idx = 0; scan_idx < clouds.size(); ++scan_idx)
    {
        const auto& p = clouds[scan_idx];
        if (p.visible)
        {
            if (!found_first_pose)
            {
                found_first_pose = true;
                first_pose = p.m_pose;
            }

            const unsigned short psid = static_cast<unsigned short>(std::min<size_t>(scan_idx, 65535));
            const CloudRgb rgb(p);

            for (size_t i = 0; i < p.points_local.size(); ++i)
            {
                if (skip_ts_0)
                {
                    if (i >= p.timestamps.size() || p.timestamps[i] == 0.0)
                        continue;
                }

                Eigen::Vector3d vp = p.m_pose * p.points_local[i];
                if (as_local)
                    vp = first_pose * vp;

                unsigned short inten = (i < p.intensities.size()) ? p.intensities[i] : 0;
                double ts = (i < p.timestamps.size()) ? p.timestamps[i] : 0.0;

                std::array<uint8_t, 3> color{};
                if (with_rgb)
                    color = rgb.at(i);

                if (!writer.writePoint(vp, inten, ts, offset.x(), offset.y(), offset.z(), psid, with_rgb ? color.data() : nullptr))
                {
                    return false;
                }
            }
        }
    }

    return writer.close();
}

//! Writes the visible scans of all visible sessions, in global coordinates (pose * point + session offset), to one
//! las/laz file. point_source_ID holds the session index, so the merged cloud can be split per session again.
//! with_rgb: write RGB if a visible scan has colours; scans without colours get grey from their intensity.
inline bool save_all_sessions_to_las(const std::vector<Session>& sessions, const std::string& output_las_name, bool with_rgb = false)
{
    // The first visible session's offset is the file offset; other sessions are shifted to it.
    const auto first_visible = std::find_if(
        sessions.begin(),
        sessions.end(),
        [](const Session& s)
        {
            return s.visible;
        });
    if (first_visible == sessions.end())
    {
        std::cerr << "no visible session to save" << std::endl;
        return false;
    }
    const Eigen::Vector3d file_offset = first_visible->point_clouds_container.offset;

    if (sessions.size() > 65535)
    {
        std::cerr << "warning: more than 65535 sessions, point_source_ID capped at 65535\n";
    }

    with_rgb = with_rgb &&
        std::any_of(
                   sessions.begin(),
                   sessions.end(),
                   [](const Session& s)
                   {
                       return s.visible && any_visible_colors(s.point_clouds_container.point_clouds);
                   });

    LazWriter writer;
    if (!writer.open(output_las_name, file_offset.x(), file_offset.y(), file_offset.z(), with_rgb))
    {
        std::cerr << "problem with saving file: " << output_las_name << std::endl;
        return false;
    }

    for (size_t session_idx = 0; session_idx < sessions.size(); ++session_idx)
    {
        const Session& session = sessions[session_idx];
        if (!session.visible)
            continue;

        const Eigen::Vector3d shift = session.point_clouds_container.offset - file_offset;
        const unsigned short psid = static_cast<unsigned short>(std::min<size_t>(session_idx, 65535));

        for (const auto& p : session.point_clouds_container.point_clouds)
        {
            if (!p.visible)
                continue;

            const CloudRgb rgb(p);
            for (size_t i = 0; i < p.points_local.size(); ++i)
            {
                const Eigen::Vector3d vp = p.m_pose * p.points_local[i] + shift;
                const unsigned short inten = (i < p.intensities.size()) ? p.intensities[i] : 0;
                const double ts = (i < p.timestamps.size()) ? p.timestamps[i] : 0.0;

                std::array<uint8_t, 3> color{};
                if (with_rgb)
                    color = rgb.at(i);

                if (!writer.writePoint(
                        vp, inten, ts, file_offset.x(), file_offset.y(), file_offset.z(), psid, with_rgb ? color.data() : nullptr))
                {
                    return false;
                }
            }
        }
    }

    return writer.close();
}
