#pragma once

#include <string>
#include <vector>

namespace mandeye::fd
{
    namespace internal
    {
        static std::string lastLocationHint = "."; //"C:\\";
    }

    const std::vector<std::string> LAS_LAZ_filter = { "LASzip file (*.laz)", "*.laz", "LAS file (*.las)", "*.las", "All files", "*" };
    const std::vector<std::string> LazFilter = { "LAS/LAZ files (*.laz)", "*.las *.laz" };
    const std::vector<std::string> E57_filter = { "E57 point cloud (*.e57)", "*.e57", "All files", "*" };
    const std::vector<std::string> ImageFilter = {
        "Image files (*.bmp, *.jpg, *.jpeg, *.png)", "*.bmp *.jpg *.jpeg *.png", "All files", "*"
    };

    const std::vector<std::string> Calibration_filter = {
        "Mandeye JSON Calibration (*.mjc)", "*.mjc", "Generic JSON (*.json)", "*.json", "All files", "*"
    };
    const std::vector<std::string> Session_filter = {
        "Mandeye JSON Session (*.mjs)", "*.mjs", "Generic JSON (*.json)", "*.json", "All files", "*"
    };
    const std::vector<std::string> Project_filter = {
        "Mandeye JSON Project (*.mjp)", "*.mjp", "Generic JSON (*.json)", "*.json", "All files", "*"
    };

    const std::vector<std::string> IniPoses_filter = {
        "Mandeye REG Initial poses (*.mri)", "*.mri", "Generic REG initial poses (*.reg)", "*.reg"
    };
    const std::vector<std::string> Poses_filter = { "Mandeye REG Poses (*.mrp)", "*.mrp", "Generic REG poses (*.reg)", "*.reg" };

    const std::vector<std::string> Resso_filter = { "RESSO (*.reg)", "*.reg", "All files", "*" };
    const std::vector<std::string> Dxf_filter = { "DXF file (*.dxf)", "*.dxf" };
    const std::vector<std::string> Csv_filter = { "CSV file (*.csv)", "*.csv" };
    const std::vector<std::string> Toml_filter = { "TOML file (*.toml)", "*.toml", "All files", "*" };
    const std::vector<std::string> All_Filter = {
        "All supported files (*.bmp, *.csv, *.dxf, *.jpg, *.jpeg, *.json, *.las, *.laz, *.mjc, *.png, *.sn)",
        "*.bmp *.csv *.dxf *.jpg *.jpeg *.json *.las *.laz *.mjc *.png *.sn",
        "All files",
        "*"
    };

    const std::vector<std::string> json_filter = { "Calibration file (*.json)", "*.json", "All files", "*" };
    const std::vector<std::string> sn_filter = { "SN file (*.sn)", "*.sn", "All files", "*" };
    const std::vector<std::string> IntrinsicsFilter = {
        "Camera intrinsics (*.json, *.yml, *.yaml)", "*.json *.yml *.yaml", "All files", "*"
    };

    const std::vector<std::string> Nmea_filter = { "NMEA file (*.nmea)", "*.nmea", "All files", "*" };
    const std::vector<std::string> Gnss_filter = { "GNSS file (*.gnss)", "*.gnss", "All files", "*" };
    const std::vector<std::string> Kml_filter = { "Google Earth file (*.kmz, *.kml)", "*.kmz *.kml", "All files", "*" };
    const std::vector<std::string> Tum_filter = { "TUM trajectory file (*.tum, *.txt)", "*.tum *.txt", "All files", "*" };

    std::string OpenFileDialogOneFile(const std::string& title, const std::vector<std::string>& filter);
    std::vector<std::string> OpenFileDialog(const std::string& title, const std::vector<std::string>& filter, bool multiselect);
    std::string SaveFileDialog(
        const std::string& title,
        const std::vector<std::string>& filter,
        const std::string& defaultExtension = "",
        const std::string& defaultFileName = "");
    std::string SelectFolder(const std::string& title);
    void SetLastLocationHint(const std::string& locationHint);
    //! Folder the next file dialog opens in.
    std::string GetLastLocationHint();

    void OutOfMemMessage();
} // namespace mandeye::fd
