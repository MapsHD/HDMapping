#include "App.h"
#include "imgui.h"
#include "raymath.h"
#include "rlImGui.h"
#include <CalibCore/CameraCalibrationSolver.h>
#include <CalibCore/Session.h>
#include <HDMapping/HDMAPPING_ConfigureInfo.hpp>
#include <RaylibWidgets/CompassRuler.h>
#include <RaylibWidgets/PlatformKeys.h>
#include <RaylibWidgets/PointPicking.h>
#include <RaylibWidgets/WindowFit.h>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <nlohmann/json.hpp>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <regex>
#include <vector>

// ── AppState::rebuildImageTexture ─────────────────────────────────────────────
void AppState::rebuildImageTexture()
{
    if (originalImage.empty())
        return;

    cv::Mat display = originalImage;
    imageRectified = false;

    // initUndistortRectifyMap assumes OpenCV's rational pinhole model --
    // running it for Mei would silently mis-warp the image rather than
    // undistort it, and rectifying a fisheye onto a pinhole plane would crop
    // away the wide field of view it exists for. Both are shown raw instead,
    // with the projection overlay and GPU shaders applying their distortion
    // directly to the raw image (see Renderer.cpp/RendererShaders.h).
    if (intrinsicsLoaded && intrinsics.model == CameraModel::Pinhole)
    {
        // cv::Matx rather than the Mat_ comma initializer, which OpenCV 5 rejects for float values.
        cv::Mat K(cv::Matx33d(intrinsics.fx, 0, intrinsics.cx, 0, intrinsics.fy, intrinsics.cy, 0, 0, 1));
        // OpenCV distCoeffs order: k1 k2 p1 p2 k3 k4 k5 k6 (rational model)
        cv::Mat D(
            cv::Matx<double, 1, 8>(
                intrinsics.k1, intrinsics.k2, intrinsics.p1, intrinsics.p2, intrinsics.k3, intrinsics.k4, intrinsics.k5, intrinsics.k6));

        cv::Mat map1, map2;
        cv::initUndistortRectifyMap(K, D, cv::Mat(), K, originalImage.size(), CV_16SC2, map1, map2);
        cv::Mat rectified;
        cv::remap(originalImage, rectified, map1, map2, cv::INTER_LINEAR);
        display = rectified;
        imageRectified = true;
    }

    if (imageLoaded)
        UnloadTexture(imageTexture);
    Image rimg = {};
    rimg.data = display.data;
    rimg.width = display.cols;
    rimg.height = display.rows;
    rimg.mipmaps = 1;
    rimg.format = PIXELFORMAT_UNCOMPRESSED_R8G8B8;
    imageTexture = LoadTextureFromImage(rimg); // copies pixels to GPU
    imageLoaded = true;
}

// ── AppState::autoScaleIntrinsicsToImage ──────────────────────────────────────
std::string AppState::autoScaleIntrinsicsToImage()
{
    if (!intrinsicsLoaded || intrinsicsW <= 0 || imageW <= 0)
        return "";
    if (intrinsicsW == imageW && intrinsicsH == imageH)
        return "";

    // calib::scaleIntrinsics takes a single factor, so the width ratio is it;
    // sy exists only to detect and warn about a real aspect-ratio change.
    float sx = static_cast<float>(imageW) / static_cast<float>(intrinsicsW);
    float sy = static_cast<float>(imageH) / static_cast<float>(intrinsicsH);
    intrinsics = calib::scaleIntrinsics(intrinsics, sx);
    intrinsicsW = imageW;
    intrinsicsH = imageH;

    char buf[192];
    std::snprintf(buf, sizeof(buf), "intrinsics auto-scaled %.4fx to match the %dx%d image", static_cast<double>(sx), imageW, imageH);
    std::string note = buf;
    if (std::fabs(sx - sy) > 0.01f * sx)
        note += " (WARNING: aspect ratio differs from the calibration -- scaled by width only, results may be off)";
    return note;
}

// ── AppState correspondence picking ───────────────────────────────────────────
void AppState::setPendingImagePoint(float u, float v)
{
    pendingPair.u = u;
    pendingPair.v = v;
    pendingHasImage = true;

    if (pendingHasCloud)
    {
        pairs.push_back(pendingPair);
        pendingPair = CorrespondencePair{};
        pendingHasImage = pendingHasCloud = false;
        statusMsg = "Pair " + std::to_string(pairs.size()) + " added";
    }
    else
    {
        statusMsg =
            "Image point set -- Shift+click the matching point in the 3D View, or Shift+" SHORTCUT_ALT "+click it in the Image View";
    }
}

void AppState::setPendingCloudPoint(float px, float py, float pz)
{
    pendingPair.px = px;
    pendingPair.py = py;
    pendingPair.pz = pz;
    pendingHasCloud = true;

    if (pendingHasImage)
    {
        pairs.push_back(pendingPair);
        pendingPair = CorrespondencePair{};
        pendingHasImage = pendingHasCloud = false;
        statusMsg = "Pair " + std::to_string(pairs.size()) + " added";
    }
    else
    {
        statusMsg = "3D point set -- Shift+click the matching pixel in the Image View";
    }
}

void AppState::clearPending()
{
    pendingPair = CorrespondencePair{};
    pendingHasImage = pendingHasCloud = false;
    statusMsg = "Pending pick cleared";
}

Intrinsics AppState::displayIntrinsics() const
{
    Intrinsics K = intrinsics;
    if (imageRectified)
    {
        K.k1 = K.k2 = K.k3 = K.k4 = K.k5 = K.k6 = 0.f;
        K.p1 = K.p2 = 0.f;
    }
    return K;
}

bool AppState::pickLidarPointAtPixel(float u, float v)
{
    if (cloud.empty())
    {
        statusMsg = "No point cloud loaded";
        return false;
    }

    // Same projection, depth range and decimation as the GPU pass that drew
    // the intensity image (Renderer::renderImageOverlay), so the pick is the
    // point under the cursor. Points are square splats, pointSize px wide.
    const Intrinsics K = displayIntrinsics();
    const Eigen::Matrix3f R_wc = omFiKaToMat3(extrinsics.om, extrinsics.fi, extrinsics.ka);
    const Eigen::Vector3f C(extrinsics.tx, extrinsics.ty, extrinsics.tz);
    const float half = std::max(vizParams.pointSize, 1.f) * 0.5f;
    constexpr float kNearbyPx = 8.f;

    long covering = -1, nearby = -1;
    float coveringDepth = std::numeric_limits<float>::max();
    float nearbyDist2 = kNearbyPx * kNearbyPx;
    for (size_t i = 0; i < cloud.points.size(); ++i)
    {
        if (!Renderer::isPointDrawn(i, vizParams.drawDecim))
            continue;
        const auto& p = cloud.points[i];
        float pu, pv, depth;
        if (!projectPoint(p.x, p.y, p.z, K, R_wc, C, pu, pv, depth) || depth < vizParams.depthMin || depth > vizParams.depthMax)
            continue;
        const float du = pu - u, dv = pv - v;
        if (std::fabs(du) <= half && std::fabs(dv) <= half && depth < coveringDepth)
        {
            covering = static_cast<long>(i);
            coveringDepth = depth;
        }
        if (du * du + dv * dv < nearbyDist2)
        {
            nearby = static_cast<long>(i);
            nearbyDist2 = du * du + dv * dv;
        }
    }

    const long hit = covering >= 0 ? covering : nearby;
    if (hit < 0)
    {
        statusMsg = "No LiDAR point at that pixel";
        return false;
    }
    const auto& p = cloud.points[static_cast<size_t>(hit)];
    setPendingCloudPoint(p.x, p.y, p.z);
    return true;
}

void AppState::removePair(int index)
{
    if (index < 0 || index >= static_cast<int>(pairs.size()))
        return;
    pairs.erase(pairs.begin() + index);
    if (selectedPairIndex == index)
        selectedPairIndex = -1;
    else if (selectedPairIndex > index)
        selectedPairIndex--;
}

// ── AppState pairs file ───────────────────────────────────────────────────────
void AppState::savePairs(const char* path)
{
    nlohmann::json j;
    // u/v are pixels of the displayed image: rectified or raw, at this size.
    // The paths are a note of what the pairs were picked on; loading ignores them.
    j["image"] = { { "path", imagePath }, { "width", imageW }, { "height", imageH }, { "rectified", imageRectified } };
    j["clouds"] = cloudPaths;
    j["pairs"] = nlohmann::json::array();
    for (const auto& p : pairs)
        j["pairs"].push_back({ { "u", p.u }, { "v", p.v }, { "point", { p.px, p.py, p.pz } } });

    std::ofstream f(path);
    if (!f)
    {
        statusMsg = std::string("Cannot write: ") + path;
        return;
    }
    f << j.dump(2);
    pairsPath = path;
    statusMsg = "Saved " + std::to_string(pairs.size()) + " pairs to " + path;
}

bool AppState::isPairsFile(const char* path)
{
    std::string ext = std::filesystem::path(path).extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
    if (ext != ".json")
        return false;
    std::ifstream f(path);
    const nlohmann::json j = nlohmann::json::parse(f, nullptr, false);
    return j.is_object() && j.contains("pairs") && j["pairs"].is_array();
}

void AppState::loadPairs(const char* path)
{
    std::ifstream f(path);
    if (!f)
    {
        statusMsg = std::string("Cannot open: ") + path;
        return;
    }
    std::vector<CorrespondencePair> loaded;
    int fileW = 0, fileH = 0;
    bool fileRectified = false;
    try
    {
        nlohmann::json j;
        f >> j;
        if (!j.contains("pairs") || !j["pairs"].is_array())
        {
            statusMsg = std::string("No pairs found in: ") + path;
            return;
        }
        const nlohmann::json ji = j.value("image", nlohmann::json::object());
        fileW = ji.value("width", 0);
        fileH = ji.value("height", 0);
        fileRectified = ji.value("rectified", false);
        for (const auto& jp : j["pairs"])
        {
            const auto& pt = jp.at("point");
            CorrespondencePair p;
            p.u = jp.at("u").get<float>();
            p.v = jp.at("v").get<float>();
            p.px = pt.at(0).get<float>();
            p.py = pt.at(1).get<float>();
            p.pz = pt.at(2).get<float>();
            loaded.push_back(p);
        }
    } catch (const nlohmann::json::exception& e)
    {
        statusMsg = std::string("Bad pairs file ") + path + ": " + e.what();
        return;
    }

    std::string notes;
    if (imageLoaded && fileW > 0 && fileH > 0 && (fileW != imageW || fileH != imageH))
    {
        const float sx = static_cast<float>(imageW) / fileW, sy = static_cast<float>(imageH) / fileH;
        for (auto& p : loaded)
        {
            p.u *= sx;
            p.v *= sy;
        }
        notes += "; pixels scaled from " + std::to_string(fileW) + "x" + std::to_string(fileH) + " to the loaded image";
    }
    if (imageLoaded && fileRectified != imageRectified)
        notes += std::string("; WARNING: picked in the ") + (fileRectified ? "rectified" : "raw") + " image, the shown one is " +
            (imageRectified ? "rectified" : "raw");

    pairs = std::move(loaded);
    pairsPath = path;
    selectedPairIndex = -1;
    lastSolveRmsPixels = -1.0;
    statusMsg = "Loaded " + std::to_string(pairs.size()) + " pairs from " + path + notes;
}

calib::ExtrinsicsPriors AppState::defaultPriors()
{
    calib::ExtrinsicsPriors priors;
    for (int i = 0; i < 6; ++i)
        priors[i].sigma = i < 3 ? 0.01 : 0.5;
    return priors;
}

std::string AppState::refinedIntrinsicsLabel() const
{
    if (intrinsics.model != CameraModel::Mei)
        return "";
    std::string label;
    auto add = [&label](bool on, const char* names)
    {
        if (on)
            label += (label.empty() ? "" : ", ") + std::string(names);
    };
    add(refineIntrinsics.focal, "fx, fy");
    add(refineIntrinsics.principalPoint, "cx, cy");
    add(refineIntrinsics.xi, "xi");
    add(refineIntrinsics.distortion, "k1-k3, p1, p2");
    return label;
}

bool AppState::solvePairs()
{
    const std::string refined = refinedIntrinsicsLabel();
    if (pairs.size() < 3)
    {
        statusMsg = "Need at least 3 pairs to solve";
        return false;
    }
    if (lockTranslation && lockRotation && refined.empty())
    {
        statusMsg = "Translation and rotation are both locked -- nothing to solve";
        return false;
    }

    std::vector<calib::PointPixelCorrespondence> corr;
    corr.reserve(pairs.size());
    for (const auto& p : pairs)
    {
        calib::PointPixelCorrespondence c;
        c.p = Eigen::Vector3d(p.px, p.py, p.pz);
        c.u = p.u;
        c.v = p.v;
        corr.push_back(c);
    }

    double rms = -1.0;
    std::string solveErr;
    // Pinhole's observation equations are a plain rectilinear projection, so
    // Mei and Fisheye use the Ceres solver instead, which can also refine Mei
    // intrinsics. See CameraCalibrationSolver.h.
    bool ok = (intrinsics.model == CameraModel::Mei || intrinsics.model == CameraModel::Fisheye)
        ? calib::solveExtrinsicsAndIntrinsicsCeres(
              corr,
              intrinsics,
              extrinsics,
              refined.empty() ? calib::MeiIntrinsicsRefinement{} : refineIntrinsics,
              solveErr,
              &rms,
              lockTranslation,
              lockRotation,
              priors)
        : calib::solveExtrinsicsFromCorrespondences(corr, intrinsics, extrinsics, &rms, lockTranslation, lockRotation, priors);
    if (!ok)
    {
        statusMsg = !solveErr.empty() ? ("Solve failed: " + solveErr) : "Solve failed (degenerate correspondences)";
        return false;
    }

    lastSolveRmsPixels = rms;
    std::string solved;
    if (lockTranslation && lockRotation)
        solved = refined + " (extrinsics locked)";
    else
    {
        if (lockTranslation)
            solved = "rotation (translation locked)";
        else if (lockRotation)
            solved = "translation (rotation locked)";
        else
            solved = "extrinsics";
        if (!refined.empty())
            solved += " + " + refined;
    }
    statusMsg = "Solved " + solved + ": RMS reprojection error " + std::to_string(rms) + " px";
    const int nPriors = static_cast<int>(std::count_if(
        priors.begin(),
        priors.end(),
        [](const auto& p)
        {
            return p.enabled;
        }));
    if (nPriors > 0)
        statusMsg += " (" + std::to_string(nPriors) + (nPriors == 1 ? " prior)" : " priors)");
    if (!imageRectified && intrinsicsLoaded == false)
        statusMsg += " (no intrinsics loaded -- distortion assumed zero)";
    return true;
}

// ── AppState::loadImage ───────────────────────────────────────────────────────
void AppState::loadImage(const char* path)
{
    cv::Mat bgr = cv::imread(path, cv::IMREAD_COLOR);
    if (bgr.empty())
    {
        statusMsg = std::string("Failed to load image: ") + path;
        return;
    }
    cv::cvtColor(bgr, originalImage, cv::COLOR_BGR2RGB);
    imageW = originalImage.cols;
    imageH = originalImage.rows;
    imagePath = path;
    // Intrinsics may already be loaded for a different resolution (e.g. a
    // calibration taken at full res, then a downscaled image loaded here).
    std::string scaleNote = autoScaleIntrinsicsToImage();
    rebuildImageTexture();
    renderer.init(imageW, imageH);
    statusMsg = imageRectified ? "Image loaded and rectified" : "Image loaded (raw)";
    if (!scaleNote.empty())
        statusMsg += "; " + scaleNote;
}

// ── AppState::loadImageClosestToCloudTime ─────────────────────────────────────
void AppState::loadImageClosestToCloudTime(const char* dir, CloudTimeRef ref)
{
    int64_t t0 = std::numeric_limits<int64_t>::max(), t1 = std::numeric_limits<int64_t>::min();
    for (const auto& p : cloud.points)
        if (p.ts_ns != 0)
        {
            t0 = std::min(t0, p.ts_ns);
            t1 = std::max(t1, p.ts_ns);
        }
    if (t0 > t1)
    {
        statusMsg = std::string("No point times in the loaded clouds, so no image picked from ") + dir;
        return;
    }
    const bool first = ref == CloudTimeRef::First;
    const int64_t target = first ? t0 : t0 + (t1 - t0) / 2;
    const auto image = calib::closestImage(dir, target);
    if (!image)
    {
        statusMsg = std::string("No image with a capture time in ") + dir;
        return;
    }
    loadImage(image->path.c_str());
    if (imagePath != image->path)
        return; // loadImage said why
    char buf[256];
    std::snprintf(
        buf,
        sizeof(buf),
        "%s is %+.3f s from the %s of the clouds' %.1f s; ",
        std::filesystem::path(image->path).filename().string().c_str(),
        static_cast<double>(image->tsNs - target) * 1e-9,
        first ? "first point" : "middle",
        static_cast<double>(t1 - t0) * 1e-9);
    statusMsg = buf + statusMsg;
}

// ── AppState::focusOnSensors ──────────────────────────────────────────────────
void AppState::focusOnSensors()
{
    // LiDAR origin and optical centre in raylib coords (x, z, -y).
    const Vector3 lidar = { 0.f, 0.f, 0.f };
    const Vector3 camera = { extrinsics.tx, extrinsics.tz, -extrinsics.ty };
    // Holds both bodies: the X5 reaches ~0.1 m from its optical centre.
    const float radius = 0.5f * Vector3Distance(lidar, camera) + 0.1f;
    orbit.target = Vector3Scale(Vector3Add(lidar, camera), 0.5f);
    // Fits that sphere in OrbitCamera's 45 deg vertical FOV, no closer than its 0.5 m wheel-zoom limit.
    orbit.distance = std::max(0.5f, radius / std::sin(22.5f * DEG2RAD));
}

// ── AppState::loadCloud ───────────────────────────────────────────────────────
static void centerOrbitOnCloud(AppState& s)
{
    s.orbit.target = { (s.cloud.minX + s.cloud.maxX) * 0.5f, (s.cloud.minZ + s.cloud.maxZ) * 0.5f, -(s.cloud.minY + s.cloud.maxY) * 0.5f };
    float span = std::max({ s.cloud.maxX - s.cloud.minX, s.cloud.maxY - s.cloud.minY, s.cloud.maxZ - s.cloud.minZ });
    s.orbit.distance = span * 0.8f;
}

// Keeps AppState::cloudPointsRaylib (used by 3D point picking) 1:1 in sync
// with AppState::cloud.points -- same LiDAR (x,y,z) -> raylib (x,z,-y)
// convention as Renderer::uploadCloud.
static void rebuildCloudPointsRaylib(AppState& s)
{
    s.cloudPointsRaylib.clear();
    s.cloudPointsRaylib.reserve(s.cloud.points.size());
    for (const auto& p : s.cloud.points)
        s.cloudPointsRaylib.push_back(Vector3{ p.x, p.z, -p.y });
}

void AppState::loadCloud(const char* path)
{
    if (!cloud.load(path))
    {
        statusMsg = std::string("Failed to load cloud: ") + path;
        return;
    }
    cloudPaths = { path };
    renderer.uploadCloud(cloud);
    rebuildCloudPointsRaylib(*this);
    centerOrbitOnCloud(*this);
    statusMsg = "";
    // load status sidecar
    lidarId = GetLidarSerial(path);
}

void AppState::addCloud(const char* path, const Eigen::Affine3f* T)
{
    PointCloud extra;
    if (!extra.load(path))
    {
        statusMsg = std::string("Failed to load: ") + path;
        return;
    }
    if (T)
    {
        for (auto& p : extra.points)
        {
            const Eigen::Vector3f q = *T * Eigen::Vector3f(p.x, p.y, p.z);
            p.x = q.x();
            p.y = q.y();
            p.z = q.z();
        }
        extra.minX = extra.minY = extra.minZ = std::numeric_limits<float>::max();
        extra.maxX = extra.maxY = extra.maxZ = std::numeric_limits<float>::lowest();
        for (const auto& p : extra.points)
        {
            extra.minX = std::min(extra.minX, p.x);
            extra.maxX = std::max(extra.maxX, p.x);
            extra.minY = std::min(extra.minY, p.y);
            extra.maxY = std::max(extra.maxY, p.y);
            extra.minZ = std::min(extra.minZ, p.z);
            extra.maxZ = std::max(extra.maxZ, p.z);
        }
    }
    // merge bounding box
    if (cloud.empty())
    {
        cloud = std::move(extra);
    }
    else
    {
        cloud.points.insert(cloud.points.end(), extra.points.begin(), extra.points.end());
        cloud.minX = std::min(cloud.minX, extra.minX);
        cloud.maxX = std::max(cloud.maxX, extra.maxX);
        cloud.minY = std::min(cloud.minY, extra.minY);
        cloud.maxY = std::max(cloud.maxY, extra.maxY);
        cloud.minZ = std::min(cloud.minZ, extra.minZ);
        cloud.maxZ = std::max(cloud.maxZ, extra.maxZ);
    }
    cloudPaths.push_back(path);
    renderer.uploadCloud(cloud);
    rebuildCloudPointsRaylib(*this);
    centerOrbitOnCloud(*this);
    statusMsg = "";
}

// ── OpenCV YAML intrinsics parser ─────────────────────────────────────────────
// Handles both styles produced by OpenCV/ROS calibration tools:
//   data: [a, b, c]        (flow, may span lines until ']')
//   data:                  (block)
//   - a
//   - b
// Distortion order is OpenCV distCoeffs: k1 k2 p1 p2 k3 [k4 k5 k6 ...], or
// k1 k2 k3 k4 when `distortion_model:` is equidistant/fisheye. Only that key
// selects the fisheye model: four coefficients alone are also a valid pinhole
// k1 k2 p1 p2.
static void extractNumbers(const std::string& s, std::vector<double>& out)
{
    const char* p = s.c_str();
    while (*p)
    {
        if ((*p >= '0' && *p <= '9') || *p == '-' || *p == '+' || *p == '.')
        {
            char* end = nullptr;
            double v = std::strtod(p, &end);
            if (end != p)
            {
                out.push_back(v);
                p = end;
                continue;
            }
        }
        ++p;
    }
}

static bool parseOpenCVYaml(const char* path, Intrinsics& K, int& imgW, int& imgH, std::string& err)
{
    std::ifstream f(path);
    if (!f)
    {
        err = "cannot open file";
        return false;
    }

    std::vector<double> camMat, dist;
    std::string distortionModel; // lower-cased, quotes stripped
    std::vector<double>* active = nullptr; // section whose data we collect
    std::vector<double>* collecting = nullptr;
    bool inFlow = false;

    std::string line;
    while (std::getline(f, line))
    {
        std::string trimmed = line;
        trimmed.erase(0, trimmed.find_first_not_of(" \t"));

        if (inFlow)
        {
            extractNumbers(trimmed, *collecting);
            if (trimmed.find(']') != std::string::npos)
            {
                inFlow = false;
                collecting = nullptr;
            }
            continue;
        }

        bool topLevel = !line.empty() && line[0] != ' ' && line[0] != '\t' && line[0] != '-';
        if (topLevel)
        {
            collecting = nullptr;
            if (trimmed.rfind("camera_matrix:", 0) == 0)
                active = &camMat;
            else if (trimmed.rfind("distortion_coefficients:", 0) == 0)
                active = &dist;
            else
            {
                active = nullptr;
                if (trimmed.rfind("image_width:", 0) == 0 || trimmed.rfind("image_height:", 0) == 0)
                {
                    const auto key = trimmed.substr(0, trimmed.find(':'));
                    if (!calib::parseYamlImageDimension(trimmed.substr(key.size() + 1), key == "image_width" ? imgW : imgH))
                    {
                        err = key + " must be a positive integer";
                        return false;
                    }
                }
                else if (trimmed.rfind("distortion_model:", 0) == 0)
                {
                    for (char c : trimmed.substr(17))
                        if (std::isalnum(static_cast<unsigned char>(c)) || c == '_')
                            distortionModel += static_cast<char>(std::tolower(static_cast<unsigned char>(c)));
                }
            }
            continue;
        }

        if (active && trimmed.rfind("data:", 0) == 0)
        {
            auto bracket = trimmed.find('[');
            if (bracket != std::string::npos)
            {
                extractNumbers(trimmed.substr(bracket), *active);
                if (trimmed.find(']') == std::string::npos)
                {
                    collecting = active;
                    inFlow = true;
                }
            }
            else
            {
                collecting = active; // block list follows
            }
            continue;
        }

        if (collecting)
        {
            if (trimmed.rfind("- ", 0) == 0 || trimmed.rfind("-", 0) == 0)
                extractNumbers(trimmed, *collecting);
            else
                collecting = nullptr; // rows:/cols: or another key ends the list
        }
    }

    if (camMat.size() < 9)
    {
        err = "camera_matrix needs 9 values";
        return false;
    }
    const bool fisheye = distortionModel == "equidistant" || distortionModel == "fisheye";
    // Unlike the pinhole list, whose trailing terms may be left off, a
    // fisheye has exactly four -- a missing one defaulting to 0 would
    // reproject wrongly with nothing to show for it.
    if (fisheye && dist.size() != 4)
    {
        err = "distortion_model " + distortionModel + " needs 4 distortion_coefficients (k1 k2 k3 k4), got " + std::to_string(dist.size());
        return false;
    }

    // Row-major 3x3: [fx 0 cx; 0 fy cy; 0 0 1]
    K.fx = static_cast<float>(camMat[0]);
    K.cx = static_cast<float>(camMat[2]);
    K.fy = static_cast<float>(camMat[4]);
    K.cy = static_cast<float>(camMat[5]);

    if (fisheye)
    {
        K.model = CameraModel::Fisheye;
        K.k1 = static_cast<float>(dist[0]);
        K.k2 = static_cast<float>(dist[1]);
        K.k3 = static_cast<float>(dist[2]);
        K.k4 = static_cast<float>(dist[3]);
        K.k5 = K.k6 = K.p1 = K.p2 = 0.f;
        return true;
    }

    K.model = CameraModel::Pinhole;
    auto d = [&](size_t i)
    {
        return i < dist.size() ? static_cast<float>(dist[i]) : 0.f;
    };
    K.k1 = d(0);
    K.k2 = d(1);
    K.p1 = d(2);
    K.p2 = d(3);
    K.k3 = d(4);
    K.k4 = d(5);
    K.k5 = d(6);
    K.k6 = d(7);
    return true;
}

// The flat camera_info.yaml that insta360-to-images and insta360-test-calib
// write has top-level fx:/fy:/cx:/cy: keys; an OpenCV/ROS YAML keeps them in
// a camera_matrix: block instead. Peeked at as text so each goes to the
// parser that understands it.
static bool yamlIsFlatCameraInfo(const char* path)
{
    std::ifstream f(path);
    std::string line;
    while (std::getline(f, line))
        if (line.rfind("fx:", 0) == 0)
            return true;
    return false;
}

// ── AppState::loadIntrinsics ──────────────────────────────────────────────────
void AppState::loadIntrinsics(const char* path)
{
    std::string p = path;
    auto dot = p.rfind('.');
    std::string ext = (dot != std::string::npos) ? p.substr(dot + 1) : "";
    for (auto& c : ext)
        c = static_cast<char>(tolower(c));

    if ((ext == "yml" || ext == "yaml") && yamlIsFlatCameraInfo(path))
    {
        if (!calib::loadCameraInfoYaml(path, intrinsics))
        {
            statusMsg = std::string("camera_info.yaml failed to load (see console): ") + path;
            return;
        }
        intrinsicsW = intrinsics.width;
        intrinsicsH = intrinsics.height;
        intrinsicsLoaded = true;
        calib::loadCameraIdentity(path, cameraId);
        std::string scaleNote = autoScaleIntrinsicsToImage();
        rebuildImageTexture(); // rectifies a pinhole; Mei and Fisheye stay raw
        statusMsg = std::string("Intrinsics loaded (") + modelToString(intrinsics.model) + ")";
        if (imageRectified)
            statusMsg += ", image rectified";
        if (intrinsicsW > 0)
            statusMsg += " (calibration " + std::to_string(intrinsicsW) + "x" + std::to_string(intrinsicsH) + ")";
        if (!scaleNote.empty())
            statusMsg += "; " + scaleNote;
        return;
    }

    if (ext == "yml" || ext == "yaml")
    {
        int imgW = 0, imgH = 0;
        std::string err;
        if (!parseOpenCVYaml(path, intrinsics, imgW, imgH, err))
        {
            statusMsg = std::string("YAML error: ") + err + " (" + path + ")";
            return;
        }
        intrinsics.xi = 0.f; // parseOpenCVYaml set the model: Pinhole or Fisheye
        intrinsicsW = imgW;
        intrinsicsH = imgH;
        intrinsicsLoaded = true;
        calib::loadCameraIdentity(path, cameraId);
        std::string scaleNote = autoScaleIntrinsicsToImage();
        rebuildImageTexture(); // re-rectify with the new (possibly auto-scaled) coefficients
        statusMsg = intrinsics.model == CameraModel::Fisheye ? "Fisheye intrinsics loaded" : "Intrinsics loaded";
        if (imgW > 0)
            statusMsg += " (calibration " + std::to_string(imgW) + "x" + std::to_string(imgH) + ")";
        if (!scaleNote.empty())
            statusMsg += "; " + scaleNote;
        if (imageRectified)
            statusMsg += ", image rectified";
        return;
    }

    std::ifstream f(path);
    if (!f)
    {
        statusMsg = std::string("Cannot open: ") + path;
        return;
    }
    nlohmann::json j;
    f >> j;
    intrinsics.model = modelFromString(j.value("model", std::string("pinhole")));
    intrinsics.fx = j.value("fx", intrinsics.fx);
    intrinsics.fy = j.value("fy", intrinsics.fy);
    intrinsics.cx = j.value("cx", intrinsics.cx);
    intrinsics.cy = j.value("cy", intrinsics.cy);
    intrinsics.xi = j.value("xi", 0.f);
    intrinsics.k1 = j.value("k1", 0.f);
    intrinsics.k2 = j.value("k2", 0.f);
    intrinsics.k3 = j.value("k3", 0.f);
    intrinsics.k4 = j.value("k4", 0.f);
    intrinsics.k5 = j.value("k5", 0.f);
    intrinsics.k6 = j.value("k6", 0.f);
    intrinsics.p1 = j.value("p1", 0.f);
    intrinsics.p2 = j.value("p2", 0.f);
    // No "width"/"height" in the file -- assume it matches whatever image is
    // already loaded (this format historically had no resolution field at
    // all, so anything already loaded is the best guess available).
    intrinsicsW = j.value("width", imageLoaded ? imageW : 0);
    intrinsicsH = j.value("height", imageLoaded ? imageH : 0);
    intrinsicsLoaded = true;
    cameraId.serial = j.value("serial", "unknown");
    cameraId.model = j.value("model", "unknown");
    cameraId.firmware = j.value("firmware", "unknown");
    cameraId.frameId = j.value("frameId", "unknown");
    std::string scaleNote = autoScaleIntrinsicsToImage();
    rebuildImageTexture();
    statusMsg = "Intrinsics loaded.";
    if (!scaleNote.empty())
        statusMsg += " " + scaleNote;
}

// ── AppState::loadCalibration ─────────────────────────────────────────────────
void AppState::loadCalibration(const char* path)
{
    std::ifstream f(path);
    if (!f)
    {
        statusMsg = std::string("Cannot open: ") + path;
        return;
    }
    nlohmann::json j;
    try
    {
        f >> j;
    } catch (...)
    {
        statusMsg = std::string("JSON parse error: ") + path;
        return;
    }

    bool gotIntrinsics = false, gotExtrinsics = false;

    // "camera" identifies the hardware the intrinsics were measured on, so it
    // is replaced exactly when they are: a file carrying new intrinsics but no
    // "camera" block clears the previous serial instead of leaving it attached
    // to a different camera's numbers. A file with only a "camera" block still
    // sets it, so an identity can be attached to extrinsics on their own.
    if (j.contains("intrinsics") || j.contains("camera"))
    {
        cameraId = CameraIdentity{};
        const nlohmann::json jc = j.value("camera", nlohmann::json::object());
        cameraId.serial = jc.value("serial", std::string{});
        cameraId.model = jc.value("model", std::string{});
        cameraId.firmware = jc.value("firmware", std::string{});
        cameraId.frameId = jc.value("frame_id", std::string{});
    }

    if (j.contains("intrinsics"))
    {
        auto& ji = j["intrinsics"];
        intrinsics.model = modelFromString(ji.value("model", std::string("pinhole")));
        intrinsics.fx = ji.value("fx", intrinsics.fx);
        intrinsics.fy = ji.value("fy", intrinsics.fy);
        intrinsics.cx = ji.value("cx", intrinsics.cx);
        intrinsics.cy = ji.value("cy", intrinsics.cy);
        intrinsics.xi = ji.value("xi", 0.f);
        intrinsics.k1 = ji.value("k1", 0.f);
        intrinsics.k2 = ji.value("k2", 0.f);
        intrinsics.k3 = ji.value("k3", 0.f);
        intrinsics.k4 = ji.value("k4", 0.f);
        intrinsics.k5 = ji.value("k5", 0.f);
        intrinsics.k6 = ji.value("k6", 0.f);
        intrinsics.p1 = ji.value("p1", 0.f);
        intrinsics.p2 = ji.value("p2", 0.f);
        intrinsicsW = ji.value("width", imageLoaded ? imageW : 0);
        intrinsicsH = ji.value("height", imageLoaded ? imageH : 0);
        intrinsicsLoaded = true;
        gotIntrinsics = true;
    }

    if (j.contains("extrinsics"))
    {
        auto& je = j["extrinsics"];
        // camera_position_in_world_xyz: [tx, ty, tz]
        if (je.contains("camera_position_in_world_xyz") && je["camera_position_in_world_xyz"].size() >= 3)
        {
            auto& pos = je["camera_position_in_world_xyz"];
            extrinsics.tx = pos[0].get<float>();
            extrinsics.ty = pos[1].get<float>();
            extrinsics.tz = pos[2].get<float>();
        }
        // camera_rotation_matrix_in_world: 3x3 rows of R_wc. The file's only
        // rotation representation (convention-independent, portable) --
        // decomposed into calib::Extrinsics' own om/fi/ka for internal
        // use (UI sliders, solver initial guess).
        if (je.contains("camera_rotation_matrix_in_world") && je["camera_rotation_matrix_in_world"].size() >= 3)
        {
            auto& m = je["camera_rotation_matrix_in_world"];
            Eigen::Matrix3f R;
            for (int r = 0; r < 3; r++)
                for (int c = 0; c < 3; c++)
                    R(r, c) = m[r][c].get<float>();
            calib::omFiKaFromMat3(R, extrinsics.om, extrinsics.fi, extrinsics.ka);
        }
        gotExtrinsics = true;
    }

    if (!gotIntrinsics && !gotExtrinsics)
    {
        statusMsg = std::string("No intrinsics/extrinsics found in: ") + path;
        return;
    }

    std::string scaleNote;
    if (gotIntrinsics)
    {
        scaleNote = autoScaleIntrinsicsToImage();
        rebuildImageTexture();
    }

    statusMsg = "Loaded";
    if (gotIntrinsics)
        statusMsg += " intrinsics";
    if (gotIntrinsics && gotExtrinsics)
        statusMsg += " +";
    if (gotExtrinsics)
        statusMsg += " extrinsics";
    statusMsg += std::string(" from ") + path;
    if (!cameraId.serial.empty())
        statusMsg += " (serial " + cameraId.serial + ")";
    if (!scaleNote.empty())
        statusMsg += "; " + scaleNote;
}

// ── AppState::saveCalibration ─────────────────────────────────────────────────
void AppState::saveCalibration(const char* path)
{
    // World-frame convention: R = R_wc (camera orientation in world, om/fi/ka)
    // C = camera position in world.  T_lidar_to_cam = [R_wc^T | -R_wc^T*C]
    Eigen::Matrix3f R = omFiKaToMat3(extrinsics.om, extrinsics.fi, extrinsics.ka);
    Eigen::Vector3f C(extrinsics.tx, extrinsics.ty, extrinsics.tz);
    Eigen::Vector3f ti = -(R.transpose() * C); // translation of T_lidar_to_camera

    nlohmann::json j;
    // Which camera this calibration was measured on, when a tracked source
    // named it. Omitted entirely when unknown, so an absent block and an empty
    // one mean the same thing on the way back in.

    j["lidar"]["serial"] = lidarId;
    j["camera"]["model"] = cameraId.model;
    j["camera"]["serial"] = cameraId.serial;
    j["camera"]["frame_id"] = cameraId.frameId;

    // width/height record the resolution these intrinsics are valid for (see
    // App.h) so a later load against a different-size image can auto-scale
    // rather than just warn. 0 means unknown.
    j["intrinsics"] = { { "model", modelToString(intrinsics.model) },
                        { "fx", intrinsics.fx },
                        { "fy", intrinsics.fy },
                        { "cx", intrinsics.cx },
                        { "cy", intrinsics.cy },
                        { "xi", intrinsics.xi },
                        { "k1", intrinsics.k1 },
                        { "k2", intrinsics.k2 },
                        { "k3", intrinsics.k3 },
                        { "k4", intrinsics.k4 },
                        { "k5", intrinsics.k5 },
                        { "k6", intrinsics.k6 },
                        { "p1", intrinsics.p1 },
                        { "p2", intrinsics.p2 },
                        { "width", intrinsicsW },
                        { "height", intrinsicsH } };
    // Rotation is stored as a matrix only -- convention-independent (no
    // Euler/Tait-Bryan angle order or units to document/misread) and
    // directly portable to any external tool. camera_rotation_matrix_in_world
    // is the source of truth on load; see AppState::loadCalibration.
    j["extrinsics"]["camera_position_in_world_xyz"] = { C.x(), C.y(), C.z() };
    j["extrinsics"]["camera_rotation_matrix_in_world"] = { { R(0, 0), R(0, 1), R(0, 2) },
                                                           { R(1, 0), R(1, 1), R(1, 2) },
                                                           { R(2, 0), R(2, 1), R(2, 2) } };
    j["extrinsics"]["T_lidar_to_camera_4x4"] = {
        { R(0, 0), R(1, 0), R(2, 0), ti(0) }, { R(0, 1), R(1, 1), R(2, 1), ti(1) }, { R(0, 2), R(1, 2), R(2, 2), ti(2) }, { 0, 0, 0, 1 }
    };

    std::ofstream f(path);
    if (!f)
    {
        statusMsg = std::string("Cannot write: ") + path;
        return;
    }
    f << j.dump(4);
    statusMsg = std::string("Saved to ") + path;
    printf("Calibration saved to %s\n", path);
}

// ── App::run ──────────────────────────────────────────────────────────────────
void App::run()
{
    const int W = 1400, H = 900;
    // MSAA was costing real frame time once the 3D view grew to fill the
    // whole window (was previously confined to half-height) -- point-cloud
    // rendering is fill-rate-bound, and 4x MSAA multiplies per-pixel
    // shading/blending cost across that now-doubled area. Point clouds are
    // rendered as flat-shaded point sprites (no polygon edges to smooth),
    // so the visual benefit was marginal anyway.
    SetConfigFlags(FLAG_WINDOW_RESIZABLE);
    InitWindow(W, H, ("LiDAR-Camera Calibration " HDMAPPING_CONFIGURE_PROJECT_VERSION));
    raylib_widgets::fitWindowToScreen();
    // Below this the 3D/image views and the side panel (340 px wide until
    // resized) start overlapping instead of scrolling.
    SetWindowMinSize(900, 500);
    SetTargetFPS(60);

    rlImGuiSetup(true); // dark theme

    state.renderer.initPointShader();

    // Load files passed as command-line arguments
    if (!pendingImage.empty())
        state.loadImage(pendingImage.c_str());
    for (size_t i = 0; i < pendingClouds.size(); ++i)
        (i == 0 ? state.loadCloud(pendingClouds[i].c_str()) : state.addCloud(pendingClouds[i].c_str()));
    if (!pendingIntrinsics.empty())
        state.loadIntrinsics(pendingIntrinsics.c_str());
    if (!pendingCalibration.empty())
        state.loadCalibration(pendingCalibration.c_str());
    // Last, so its message is the one left in the status line.
    if (!pendingImageDirByTime.empty())
    {
        state.loadImageClosestToCloudTime(pendingImageDirByTime.c_str());
        std::printf("%s\n", state.statusMsg.c_str());
    }
    if (!pendingPairs.empty())
    {
        if (std::filesystem::exists(pendingPairs))
            state.loadPairs(pendingPairs.c_str());
        else
        {
            state.pairsPath = pendingPairs;
            state.statusMsg = "New pairs file " + pendingPairs + ": " SHORTCUT_CTRL "+S saves the picked pairs there";
        }
    }

    while (!WindowShouldClose())
    {
        update();
        draw();
    }

    if (state.imageLoaded)
        UnloadTexture(state.imageTexture);
    state.renderer.shutdown();
    rlImGuiShutdown();
    CloseWindow();
}

// Shift (either side) is the modifier that dedicates the mouse to point
// picking in both the Image View (UI::drawImageView) and the 3D View
// (updateAndDrawPicking3D below) -- mirrors the CTRL-to-pick convention
// core/src/control_points.cpp already uses elsewhere in this codebase.
static bool shiftHeld()
{
    return IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
}

// Alt on top of Shift turns the Image View into the LiDAR intensity image,
// to pick the LiDAR point there instead of the pixel.
static bool altHeld()
{
    return IsKeyDown(KEY_LEFT_ALT) || IsKeyDown(KEY_RIGHT_ALT);
}

// The poses file lidar_odometry_step_1 writes next to its chunks: session_poses.mrp, else the
// folder's only *.mrp; empty when there is none.
static std::filesystem::path posesFileNextTo(const std::filesystem::path& dir)
{
    namespace fs = std::filesystem;
    if (fs::is_regular_file(dir / "session_poses.mrp"))
        return dir / "session_poses.mrp";
    fs::path found;
    int count = 0;
    std::error_code ec;
    for (const auto& e : fs::directory_iterator(dir, ec))
        if (e.is_regular_file() && e.path().extension() == ".mrp")
        {
            found = e.path();
            ++count;
        }
    return count == 1 ? found : fs::path();
}

// The clouds of one drop: the first replaces the loaded cloud (like UI::actionOpenPointCloud), the
// rest merge into it (like UI::actionAddPointCloud). With several clouds and a poses file next to
// the first, each other cloud from its folder that has a pose there is moved into the first
// cloud's frame: inverse(pose of first) * pose of added.
static void loadDroppedClouds(AppState& state, const std::vector<std::string>& paths)
{
    namespace fs = std::filesystem;
    if (paths.empty())
        return;
    const fs::path first(paths.front());
    const fs::path mrp = paths.size() > 1 ? posesFileNextTo(first.parent_path()) : fs::path();
    const std::map<std::string, Eigen::Affine3f> poses = mrp.empty() ? std::map<std::string, Eigen::Affine3f>{} : calib::parseMRP(mrp);
    const auto firstPose = poses.find(first.stem().string());

    state.loadCloud(paths.front().c_str());
    int placed = 0;
    for (size_t i = 1; i < paths.size(); ++i)
    {
        const fs::path p(paths[i]);
        const auto pose = poses.find(p.stem().string());
        if (firstPose != poses.end() && pose != poses.end() && p.parent_path() == first.parent_path())
        {
            const Eigen::Affine3f T = firstPose->second.inverse() * pose->second;
            state.addCloud(paths[i].c_str(), &T);
            ++placed;
        }
        else
            state.addCloud(paths[i].c_str());
    }
    if (!mrp.empty())
        state.statusMsg = "Placed " + std::to_string(placed) + " of " + std::to_string(paths.size() - 1) + " clouds relative to " +
            first.filename().string() + " with " + mrp.filename().string();
}

// Loads one dropped file by extension -- the same extension -> action mapping as main.cpp's
// preloadByExt(), but applied immediately (the window is already running) instead of queued for
// App::run()'s startup pass. Point clouds are collected into `clouds` for loadDroppedClouds().
static void handleDroppedFile(AppState& state, const std::string& path, std::vector<std::string>& clouds)
{
    auto pos = path.rfind('.');
    std::string e = pos == std::string::npos ? "" : path.substr(pos + 1);
    std::transform(e.begin(), e.end(), e.begin(), ::tolower);

    if (e == "jpg" || e == "jpeg" || e == "png" || e == "bmp")
        state.loadImage(path.c_str());
    else if (e == "laz" || e == "las")
        clouds.push_back(path);
    else if (e == "yml" || e == "yaml")
        state.loadIntrinsics(path.c_str());
    else if (e == "json")
        state.loadCalibration(path.c_str());
    else
        state.statusMsg = "Unsupported dropped file: " + path;
}

// ── App::update ───────────────────────────────────────────────────────────────
void App::update()
{
    bool imguiWantMouse = ImGui::GetIO().WantCaptureMouse;
    // Freeze orbiting while Shift is held so LMB is dedicated to picking
    // instead of being ambiguous between "start an orbit drag" and "click
    // to pick".
    bool allowOrbit = !imguiWantMouse && !shiftHeld();
    state.orbit.update(allowOrbit);

    // Drag & drop images (*.jpg/*.jpeg/*.png/*.bmp), point clouds (*.laz/*.las), intrinsics
    // (*.yml/*.yaml), a calibration or saved pairs (*.json) onto the window to load them. A dropped
    // folder of images loads the one taken closest to the first point time of the clouds --
    // raylib's GLFW backend surfaces OS drag & drop the same way on Windows, Linux and macOS,
    // so no platform-specific code is needed here.
    if (IsFileDropped())
    {
        FilePathList dropped = LoadDroppedFiles();
        // Pairs go last, so the image and calibration dropped with them are what
        // loadPairs() rescales to and checks rectification against.
        // Folders go after the clouds dropped with them, whose first point time picks the image.
        std::vector<std::string> pairFiles, imageDirs, clouds;
        for (unsigned int i = 0; i < dropped.count; i++)
        {
            if (std::filesystem::is_directory(dropped.paths[i]))
                imageDirs.push_back(dropped.paths[i]);
            else if (AppState::isPairsFile(dropped.paths[i]))
                pairFiles.push_back(dropped.paths[i]);
            else
                handleDroppedFile(state, dropped.paths[i], clouds);
        }
        loadDroppedClouds(state, clouds);
        for (const std::string& dir : imageDirs)
            state.loadImageClosestToCloudTime(dir.c_str(), AppState::CloudTimeRef::First);
        for (const std::string& path : pairFiles)
            state.loadPairs(path.c_str());
        UnloadDroppedFiles(dropped);
    }
}

// ── 3D point picking + correspondence markers ───────────────────────────────
// Draws small markers for already-picked pairs and, while Shift is held over
// the 3D view, a live "nearest point under cursor" candidate -- the 3D-side
// counterpart to the image view's zoom loupe: a precision aid the user sees
// before committing a click. Must be called inside BeginMode3D/EndMode3D.
//
// The markers are wireframe spheres (not solid ones): a solid marker hides
// the very point it marks, which defeats the purpose when the user is
// aiming at a specific point in the cloud.
//
// Index labels for the markers are 2D text (DrawText), which must NOT be
// called while inside BeginMode3D/EndMode3D -- while a 3D projection matrix
// is active, DrawText's screen-pixel quads would get warped through it
// instead of rendering flat. So this only *collects* (screenPos, label)
// pairs here (GetWorldToScreen just needs the camera, not an active 3D
// pass); the caller draws them with plain DrawText() after EndMode3D().
static void updateAndDrawPicking3D(
    AppState& state, const Camera3D& cam3d, Rectangle viewport3D, std::vector<std::pair<Vector2, int>>& outLabels)
{
    Vector3 camFwd = Vector3Normalize(Vector3Subtract(cam3d.target, cam3d.position));

    for (size_t i = 0; i < state.pairs.size(); i++)
    {
        const auto& p = state.pairs[i];
        Vector3 wp = { p.px, p.pz, -p.py };
        DrawSphereWires(wp, 0.05f, 6, 8, YELLOW);
        DrawLine3D(Vector3{ wp.x - 0.1f, wp.y, wp.z }, Vector3{ wp.x + 0.1f, wp.y, wp.z }, YELLOW);
        DrawLine3D(Vector3{ wp.x, wp.y - 0.1f, wp.z }, Vector3{ wp.x, wp.y + 0.1f, wp.z }, YELLOW);

        if (Vector3DotProduct(Vector3Subtract(wp, cam3d.position), camFwd) > 0.f)
        {
            Vector2 s = GetWorldToScreen(wp, cam3d);
            if (s.x >= viewport3D.x && s.x <= viewport3D.x + viewport3D.width && s.y >= viewport3D.y &&
                s.y <= viewport3D.y + viewport3D.height)
                outLabels.emplace_back(s, (int)i);
        }
    }

    // Large 3-axis cross for the pair selected in the Correspondences
    // panel, so it's easy to spot in the (usually much busier) 3D view;
    // a red one for the pair whose Remove button is hovered.
    auto pairCross = [&state](int index, Color color)
    {
        if (index < 0 || index >= (int)state.pairs.size())
            return;
        const auto& p = state.pairs[index];
        Vector3 wp = { p.px, p.pz, -p.py };
        const float armLen = 0.5f;
        DrawLine3D(Vector3{ wp.x - armLen, wp.y, wp.z }, Vector3{ wp.x + armLen, wp.y, wp.z }, color);
        DrawLine3D(Vector3{ wp.x, wp.y - armLen, wp.z }, Vector3{ wp.x, wp.y + armLen, wp.z }, color);
        DrawLine3D(Vector3{ wp.x, wp.y, wp.z - armLen }, Vector3{ wp.x, wp.y, wp.z + armLen }, color);
    };
    pairCross(state.selectedPairIndex, MAGENTA);
    pairCross(state.hoveredRemoveIndex, RED);
    if (state.hoveredRemoveIndex >= 0 && state.hoveredRemoveIndex < (int)state.pairs.size())
    {
        const auto& p = state.pairs[state.hoveredRemoveIndex];
        DrawSphereWires(Vector3{ p.px, p.pz, -p.py }, 0.12f, 6, 8, RED);
    }

    if (state.pendingHasCloud)
    {
        Vector3 wp = { state.pendingPair.px, state.pendingPair.pz, -state.pendingPair.py };
        DrawSphereWires(wp, 0.07f, 6, 8, ORANGE);
    }

    if (!shiftHeld() || ImGui::GetIO().WantCaptureMouse)
        return;

    Vector2 mouse = GetMousePosition();
    if (mouse.x < viewport3D.x || mouse.x > viewport3D.x + viewport3D.width || mouse.y < viewport3D.y ||
        mouse.y > viewport3D.y + viewport3D.height)
        return;

    // Plain (not viewport-scoped) ray: BeginMode3D derives its projection's
    // aspect ratio from the *full* window framebuffer regardless of the
    // BeginScissorMode() sub-region this 3D view is confined to (see
    // PointPicking.h), so the ray must be built the same way -- matching
    // OrbitCamera::pickGroundPlaneTarget's existing convention.
    Ray ray = GetScreenToWorldRay(mouse, cam3d);

    size_t hitIndex = 0;
    bool hit = raylib_widgets::pickNearestPoint(
        state.cloudPointsRaylib.data(), state.cloudPointsRaylib.size(), ray, cam3d.fovy, (float)GetScreenHeight(), 12.f, hitIndex);
    if (hit)
    {
        const auto& hp = state.cloud.points[hitIndex];
        Vector3 wp = state.cloudPointsRaylib[hitIndex];
        DrawSphereWires(wp, 0.08f, 6, 8, LIME);

        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT))
            state.setPendingCloudPoint(hp.x, hp.y, hp.z);
    }
    else if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT))
    {
        state.statusMsg = "No point found near cursor, try again";
    }
}

// ── App::draw ─────────────────────────────────────────────────────────────────
// The 3D view fills the whole background (no more fixed top/bottom split
// with the image view) -- the image is now a normal floating ImGui window
// (see UI::draw) that the user can move/resize/overlap on top of it, like
// any other panel.
void App::draw()
{
    float menuBarH = ImGui::GetFrameHeight();
    float viewW = (float)GetScreenWidth() - state.panelW;
    float viewH = (float)GetScreenHeight() - menuBarH;

    // ── Image + projection overlay (GPU, into render texture)
    // Shift (picking a pixel) hides the projected points so they don't
    // obscure the pixel the user is aiming for; Shift+Alt (picking a LiDAR
    // point) shows those points alone, as an intensity image.
    if (state.imageLoaded)
        state.renderer.renderImageOverlay(
            state.imageTexture,
            state.imageW,
            state.imageH,
            state.intrinsics,
            state.extrinsics,
            !state.imageRectified,
            state.vizParams,
            !shiftHeld()    ? ImageOverlay::Points
                : altHeld() ? ImageOverlay::LidarIntensity
                            : ImageOverlay::None);

    // ── 3D scene renders as the raylib background, filling the whole view
    BeginDrawing();
    ClearBackground(Color{ 30, 30, 30, 255 });

    // Note: raylib scissor is in screen coords (y-down)
    BeginScissorMode(0, (int)menuBarH, (int)viewW, (int)viewH);

    Camera3D cam3d = state.orbit.toRaylib();
    BeginMode3D(cam3d);

    state.renderer.draw3DCloud(
        state.cloud,
        state.vizParams,
        state.intrinsics,
        state.extrinsics,
        state.imageTexture,
        state.imageLoaded,
        state.imageW,
        state.imageH);
    if (state.imageLoaded)
        state.renderer.drawCameraFrustum(state.intrinsics, state.extrinsics, state.imageW, state.imageH);
    state.renderer.drawAxes(2.f);
    if (state.showLidarModel)
        state.renderer.drawLidarModel();
    if (state.showCameraModel)
        state.renderer.drawCameraModel(state.extrinsics, state.cameraBody);

    // Grid on ground plane
    DrawGrid(20, 1.f);

    Rectangle viewport3D = { 0.f, menuBarH, viewW, viewH };
    std::vector<std::pair<Vector2, int>> pickLabels;
    updateAndDrawPicking3D(state, cam3d, viewport3D, pickLabels);

    EndMode3D();
    EndScissorMode();

    // Index labels for the pair markers -- 2D text, drawn after EndMode3D
    // (see updateAndDrawPicking3D's comment for why).
    for (const auto& [screenPos, index] : pickLabels)
        DrawText(std::to_string(index).c_str(), (int)screenPos.x + 8, (int)screenPos.y - 8, 14, YELLOW);

    if (state.showCompassRuler)
    {
        Vector3 fwd = Vector3Normalize(Vector3Subtract(cam3d.target, cam3d.position));
        Vector3 right = Vector3Normalize(Vector3CrossProduct(fwd, cam3d.up));
        Vector3 up = Vector3CrossProduct(right, fwd);
        raylib_widgets::drawCompassRuler(right, up, state.orbit.distance, LIGHTGRAY);
    }

    // ── 3D label
    if (shiftHeld())
        DrawText("Shift+click to pick a 3D point (green = candidate)", 8, (int)menuBarH + 4, 14, YELLOW);
    else
        DrawText("3D View  [LMB: orbit | RMB: pan | Scroll: zoom | Shift: pick | F: focus sensors]", 8, (int)menuBarH + 4, 14, LIGHTGRAY);

    DrawFPS((int)viewW - 90, (int)menuBarH + 4);

    // ── ImGui on top ─────────────────────────────────────────────────────────
    rlImGuiBegin();
    state.ui.draw(state);
    rlImGuiEnd();

    EndDrawing();
}
