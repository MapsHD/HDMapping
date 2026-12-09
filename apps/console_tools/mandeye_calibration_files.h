#pragma once

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <string>
#include <vector>

//! Finds the calibration file and the .sn file of a mandeye recording directory, as lidar_odometry.cpp's load_data()
//! does: a recording carries one calibration file (calibration.json/.mjc, skipping camera-calibration jsons named
//! status*/cam0*/cam1*) and one .sn file describing every chunk. Leaves an output empty when there is no such file.
inline void find_calibration_files(const std::filesystem::path& dir, std::string& calibration_file, std::string& sn_file)
{
    namespace fs = std::filesystem;
    const auto to_lower = [](std::string s)
    {
        std::transform(
            s.begin(),
            s.end(),
            s.begin(),
            [](unsigned char c)
            {
                return std::tolower(c);
            });
        return s;
    };

    std::vector<std::string> jsons, mjcs, sns;
    for (const auto& entry : fs::directory_iterator(dir))
    {
        if (!entry.is_regular_file())
            continue;
        const std::string ext = to_lower(entry.path().extension().string());
        if (ext == ".json")
        {
            const std::string stem = to_lower(entry.path().stem().string());
            if (stem.starts_with("status") || stem.starts_with("cam0") || stem.starts_with("cam1"))
                continue;
            jsons.push_back(entry.path().string());
        }
        else if (ext == ".mjc")
            mjcs.push_back(entry.path().string());
        else if (ext == ".sn")
            sns.push_back(entry.path().string());
    }
    std::sort(jsons.begin(), jsons.end());
    std::sort(mjcs.begin(), mjcs.end());
    std::sort(sns.begin(), sns.end());

    if (!jsons.empty())
        calibration_file = jsons.front();
    else if (!mjcs.empty())
        calibration_file = mjcs.front();

    if (!sns.empty())
        sn_file = sns.front();
}
