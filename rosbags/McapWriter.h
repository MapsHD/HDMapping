#pragma once

// cmake/cpu_optimizations.cmake defines _HAS_STD_BYTE=0 project-wide for
// MSVC (worked around a std::byte/pybind11 conflict on Windows -- see commit
// 2af71be); mcap's headers (pulled in transitively by McapWriter.cpp,
// McapReader.cpp and rosbags/tests/*) genuinely need real std::byte, so
// re-enable it here before any standard header can lock the disabled value
// in for these translation units.
#if defined(_MSC_VER)
#undef _HAS_STD_BYTE
#define _HAS_STD_BYTE 1
#endif

#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

// Forward-declare mcap types so this header stays light.
namespace mcap
{
    class McapWriter;
}

namespace rosbags
{

    // One lidar point, laid out for direct copy into the ros2msg PointCloud2
    // wire format (see McapFileWriter's class comment below). `timestamp` is
    // an absolute timestamp in seconds (e.g. LAS/LAZ gps_time), matching the
    // unit HDMapping already stores on Core::Point3Di::timestamp.
    struct McapPoint
    {
        float x{};
        float y{};
        float z{};
        float intensity{};
        uint16_t ring{};
        uint8_t laser_id{};
        double timestamp{};
    };

    // One IMU sample. `timestamp` is an absolute timestamp in seconds.
    // gyro is rad/s, acc is m/s^2 (sensor_msgs/Imu convention) -- values are
    // written through as given, no unit conversion is performed.
    struct McapImuSample
    {
        double timestamp{};
        float gyro_x{};
        float gyro_y{};
        float gyro_z{};
        float acc_x{};
        float acc_y{};
        float acc_z{};
    };

    // One rigid transform sample (parent -> child), written as a single-element
    // tf2_msgs/msg/TFMessage -- one message per sample, matching how a real /tf
    // topic carries one changed transform per publish. `timestamp` is an
    // absolute timestamp in seconds. Rotation must be a unit quaternion; the
    // default is identity.
    struct McapTransform
    {
        double timestamp{};
        double tx{};
        double ty{};
        double tz{};
        double qx{};
        double qy{};
        double qz{};
        double qw{ 1.0 };
    };

    // Selects the sensor_msgs/msg/PointCloud2 field layout the lidar channel is
    // written with. The message type is always PointCloud2 -- only the `fields`
    // array/point_step (and thus which McapPoint members get written) changes,
    // to match what a given downstream consumer expects.
    enum class PointCloudLayout
    {
        Generic, // x,y,z,intensity,ring,laser_id,time -- point_step = 28 (default)
        Velodyne, // x,y,z,intensity,ring,time -- point_step = 26 (no laser_id)
        Ouster, // x,y,z,intensity,t,reflectivity,ring,ambient -- point_step = 26
        Hesai, // x,y,z,intensity,timestamp,ring -- point_step = 26
        Canonical, // x,y,z,intensity,ring,time(float32),t -- point_step = 28 (benchmark canonical bag)
    };

    // One PointCloud2 field of a layout; datatype as in sensor_msgs/PointField
    // (2 UINT8, 4 UINT16, 6 UINT32, 7 FLOAT32, 8 FLOAT64).
    struct PointCloudField
    {
        const char* name;
        uint32_t offset;
        uint8_t datatype;
    };

    // The field table and point_step of `layout` (the tables below), and the
    // PointCloud2 `data` bytes for `points` in it. Relative per-point times are
    // taken from points.front(), so `points` should be sorted by timestamp.
    // McapFileWriter uses these, and so does the ROS1 bag writer, so both formats
    // carry identical records.
    std::vector<PointCloudField> pointCloudFields(PointCloudLayout layout);
    uint32_t pointCloudPointStep(PointCloudLayout layout);
    std::vector<uint8_t> packPointCloud(const std::vector<McapPoint>& points, PointCloudLayout layout);

    struct McapWriterOptions
    {
        std::string frame_id = "lidar";
        // Overrides frame_id for PointCloud2 headers only (Imu headers and the
        // /tf child_frame_id keep using frame_id). Left empty, PointCloud2 also
        // uses frame_id -- unchanged default behavior. Set this to distinguish a
        // point cloud published in a fixed frame (e.g. "map", already
        // motion-compensated) from a sensor's own moving frame.
        std::string pointcloud_frame_id;
        // Parent frame written into /tf's TransformStamped.header.frame_id.
        std::string map_frame = "map";
        std::string lidar_topic = "/lidar_points";
        std::string imu_topic = "/imu";
        std::string sn_topic = "/lidar_sn";
        std::string tf_topic = "/tf";
        PointCloudLayout lidar_layout = PointCloudLayout::Generic;
    };

    // Writes lidar points and IMU samples to an MCAP file using ros2msg schema
    // encoding + CDR serialization.  The resulting file is playable with
    // `ros2 bag play` and renderable in Foxglove Studio without any ROS2 runtime.
    //
    // Default topics:
    //   /lidar_points  — sensor_msgs/msg/PointCloud2  (field layout per options().lidar_layout)
    //   /imu           — sensor_msgs/msg/Imu
    //   /lidar_sn      — std_msgs/msg/String
    //   /tf            — tf2_msgs/msg/TFMessage        (one TransformStamped per message)
    //
    // PointCloud2 field layouts (see PointCloudLayout):
    //   Generic (point_step = 28):
    //     x          float32  offset  0
    //     y          float32  offset  4
    //     z          float32  offset  8
    //     intensity  float32  offset 12
    //     ring       uint16   offset 16
    //     laser_id   uint8    offset 18
    //     time       float64  offset 20  (seconds, relative to the message stamp)
    //   Velodyne (point_step = 26, no laser_id):
    //     x          float32  offset  0
    //     y          float32  offset  4
    //     z          float32  offset  8
    //     intensity  float32  offset 12
    //     ring       uint16   offset 16
    //     time       float64  offset 18  (seconds, relative to the message stamp)
    //   Ouster (point_step = 26, matches ouster-ros' field names/types):
    //     x             float32  offset  0
    //     y             float32  offset  4
    //     z             float32  offset  8
    //     intensity     float32  offset 12
    //     t             uint32   offset 16  (nanoseconds, relative to the message stamp)
    //     reflectivity  uint16   offset 20  (McapPoint::intensity clamped to [0,65535]; LAZ has no native reflectivity)
    //     ring          uint16   offset 22
    //     ambient       uint16   offset 24  (always 0; LAZ has no native ambient-light channel)
    //   Hesai (point_step = 26, matches common Hesai driver field names/types):
    //     x          float32  offset  0
    //     y          float32  offset  4
    //     z          float32  offset  8
    //     intensity  float32  offset 12
    //     timestamp  float64  offset 16  (seconds, ABSOLUTE -- not relative to the message stamp, per Hesai convention)
    //     ring       uint16   offset 24
    //   Canonical (point_step = 28, the benchmark's canonical spinning-lidar bag; its float32
    //   `time` is what FAST-LIO/LIO-SAM Velodyne point types read -- PCL matches fields by
    //   name and datatype, so the float64 `time` of the Velodyne layout above reads as 0 there):
    //     x          float32  offset  0
    //     y          float32  offset  4
    //     z          float32  offset  8
    //     intensity  float32  offset 12
    //     ring       uint16   offset 16  (2 bytes padding follow)
    //     time       float32  offset 20  (seconds, relative to the message stamp)
    //     t          uint32   offset 24  (nanoseconds, relative to the message stamp)
    class McapFileWriter
    {
    public:
        explicit McapFileWriter(const std::filesystem::path& path, const McapWriterOptions& options = {});
        ~McapFileWriter();

        // Non-copyable, movable
        McapFileWriter(const McapFileWriter&) = delete;
        McapFileWriter& operator=(const McapFileWriter&) = delete;

        // Write a batch of points as a single PointCloud2 message (layout per options().lidar_layout).
        // timestamp_ns is the message publish time (nanoseconds since epoch).
        void writePointCloud(uint64_t timestamp_ns, const std::vector<McapPoint>& points);

        // Write a single IMU sample as its own /imu message.
        void writeImuSample(const McapImuSample& imu);

        // Write a batch of IMU samples, one /imu message per sample.
        void writeImu(const std::vector<McapImuSample>& imu);

        // Write a string to /lidar_sn (std_msgs/msg/String).
        void writeSn(uint64_t timestamp_ns, const std::string& data);

        // Write a single transform as its own tf2_msgs/msg/TFMessage (one
        // TransformStamped, parent = options().map_frame, child = options().frame_id).
        void writeTfSample(const McapTransform& transform);

        // Write a batch of transforms, one /tf message per sample.
        void writeTf(const std::vector<McapTransform>& transforms);

        bool isOpen() const;

    private:
        struct Impl;
        std::unique_ptr<Impl> impl_;
    };

} // namespace rosbags