#pragma once

#include <filesystem>
#include <optional>
#include <string>
#include <vector>

//! Reads point placemarks from Google Earth KML and KMZ (zipped KML) files.
namespace kml
{
    //! A named KML point in WGS84.
    struct PointPlacemark
    {
        std::string name;
        std::string remarks; //!< "Remarks" field that SW Maps writes to the description; empty if absent.
        double latitude_deg = 0.0;
        double longitude_deg = 0.0;
        double altitude_m = 0.0; //!< As written in the file: an RTK app writes the ellipsoid height, Google Earth 0.
    };

    //! Returns every Placemark with a Point geometry in the KML document text. Other geometries are skipped.
    std::vector<PointPlacemark> parse_point_placemarks(const std::string& kml_text);

    //! Returns the main KML document stored in a KMZ archive: doc.kml, else the first .kml entry.
    std::optional<std::string> extract_kml_from_kmz(const std::vector<unsigned char>& kmz_bytes);

    //! Loads point placemarks from a .kml or .kmz file. Returns std::nullopt if the file can't be read.
    std::optional<std::vector<PointPlacemark>> load_point_placemarks(const std::filesystem::path& path);
} // namespace kml
