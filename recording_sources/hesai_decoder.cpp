// The rosbags headers come first: they re-enable std::byte on MSVC before any standard header (see rosbags/McapWriter.h).
#include "hesai_decoder.h"

#include "PcapUdpReader.h"

#include "driver_param.h"
#include "udp_parser.h"

#include <algorithm>
#include <cstring>
#include <numbers>

namespace fs = std::filesystem;
using namespace hesai::lidar;

namespace
{
    /**
     * @brief Finds the strongest return among the returns a Hesai return mode sends for each firing.
     * @param return_mode The return mode byte of the packet tail.
     * @return The 1-based position of the strongest return (the SDK's echo_mode_filter); 0 when the mode sends one
     * return per firing or none of its returns is the strongest, so nothing is filtered.
     */
    uint8_t strongestEchoIndex(uint16_t return_mode)
    {
        switch (return_mode)
        {
        case 0x39: // last, strongest
        case 0x3c: // first, strongest
            return 2;
        case 0x3d: // first, last, strongest
            return 3;
        case 0x3e: // strongest, second strongest
            return 1;
        default: // single return; 0x3a first + second and 0x3b first + last carry no strongest return
            return 0;
        }
    }
} // namespace

struct HesaiDecoder::Impl
{
    fs::path correction;
    bool decode_points = true;
    DriverParam param;
    UdpParser<LidarPointXYZICRT> parser;
    LidarDecodedFrame<LidarPointXYZICRT> frame;
    bool ready = false; // the model-specific parser exists and the correction is loaded
    uint32_t packet_index = 0;
    LidarImuData last_imu;
    std::vector<rosbags::McapPoint> points;

    void prepare()
    {
        parser.setFrameRightMemorySpace(frame);
        parser.SetPcapPlay(param.input_param.source_type);
        parser.SetFrameAzimuth(param.decoder_param.frame_start_azimuth);
        parser.LoadCorrectionFile(correction.string());
        ready = true;
    }

    // As the SDK driver does once a frame is complete: points of all packets packed together, then FrameProcess.
    void emitFrame(HesaiDecoder& owner)
    {
        if (decode_points && frame.points_num == 0)
        {
            uint32_t points_num = 0;
            for (uint32_t i = 0; i < frame.packet_num; ++i)
            {
                if (points_num != i * frame.per_points_num)
                    std::memmove(
                        frame.points + points_num, frame.points + i * frame.per_points_num, frame.getPointSize() * frame.valid_points[i]);
                points_num += frame.valid_points[i];
            }
            frame.points_num = points_num;
        }
        if (decode_points && frame.points_num > 0)
        {
            parser.FrameProcess(frame);
            points.clear();
            points.reserve(frame.points_num);
            for (uint32_t i = 0; i < frame.points_num; ++i)
            {
                const auto& p = frame.points[i];
                if (p.x == 0.f && p.y == 0.f && p.z == 0.f)
                    continue; // a "no return" slot, which the SDK still emits at the origin
                rosbags::McapPoint out;
                out.x = p.x;
                out.y = p.y;
                out.z = p.z;
                out.intensity = static_cast<float>(p.intensity);
                out.ring = p.ring;
                out.timestamp = p.timestamp;
                points.push_back(out);
            }
            if (!points.empty() && owner.onFrame)
                owner.onFrame(std::move(points));
            points = {};
        }
        frame.Update();
        packet_index = 0;
    }

    void emitImu(HesaiDecoder& owner)
    {
        if (!frame.imu_config.flag || last_imu.isSameImuValue(frame.imu_config))
            return;
        last_imu = frame.imu_config;
        if (!owner.onImu)
            return;
        // SDK units: acceleration in g, angular velocity in deg/s; mandeye stores g and rad/s.
        constexpr double kDegToRad = std::numbers::pi / 180.0;
        const LidarImuData& d = frame.imu_config;
        rosbags::McapImuSample s;
        s.timestamp = d.timestamp;
        s.acc_x = static_cast<float>(d.imu_accel_x);
        s.acc_y = static_cast<float>(d.imu_accel_y);
        s.acc_z = static_cast<float>(d.imu_accel_z);
        s.gyro_x = static_cast<float>(d.imu_ang_vel_x * kDegToRad);
        s.gyro_y = static_cast<float>(d.imu_ang_vel_y * kDegToRad);
        s.gyro_z = static_cast<float>(d.imu_ang_vel_z * kDegToRad);
        owner.onImu(s);
    }

    // A packet that is not the one splitting the frame: its points are computed into the frame's next slot.
    void addPacket()
    {
        if (frame.packet_num == packet_index)
            return; // the packet carried no points (e.g. an IMU-only packet)
        if (decode_points)
        {
            // Of a multi-return firing only the strongest return is kept; the mode is known once a packet is decoded.
            frame.fParam.echo_mode_filter = strongestEchoIndex(frame.return_mode);
            parser.ComputeXYZI(frame, packet_index);
        }
        ++packet_index;
    }
};

HesaiDecoder::HesaiDecoder(const fs::path& correction, bool decode_points)
    : impl_(std::make_unique<Impl>())
{
    impl_->correction = correction;
    impl_->decode_points = decode_points;
    impl_->param.input_param.source_type = DATA_FROM_ROS_PACKET;
    impl_->param.input_param.correction_file_path = correction.string();
    impl_->frame.fParam.Init(impl_->param);
}

HesaiDecoder::~HesaiDecoder() = default;

void HesaiDecoder::push(const uint8_t* payload, size_t size)
{
    Impl& d = *impl_;
    if (size == 0 || size > kBufSize)
        return; // not a Hesai point cloud packet (the SDK's packet buffer holds kBufSize bytes)
    const UdpPacket packet(payload, static_cast<uint16_t>(size));

    if (!d.ready)
    {
        // The first packet only picks the parser for the lidar model; then it is decoded like any other, so a decoder
        // per file (one per chunk) loses no packet.
        d.parser.DecodePacket(d.frame, packet);
        if (d.parser.GetGeneralParser() == nullptr)
            return;
        d.prepare();
    }

    const int result = d.parser.DecodePacket(d.frame, packet);
    d.emitImu(*this);
    if (result != 0)
        return;
    if (d.frame.scan_complete)
    {
        d.emitFrame(*this);
        // The packet that completed the frame is the first packet of the next one.
        if (d.parser.DecodePacket(d.frame, packet) == 0)
            d.addPacket();
        return;
    }
    d.addPacket();
}

void HesaiDecoder::finish()
{
    if (impl_->ready && impl_->packet_index > 0)
        impl_->emitFrame(*this);
}

std::string HesaiDecoder::error() const
{
    if (impl_->ready && !impl_->parser.isSetCorrectionSucc())
        return "cannot use the angle correction " + impl_->correction.string();
    return {};
}

static bool is_compressed_capture(const std::string& name)
{
    return name.ends_with(".pcap.zstd") || name.ends_with(".pcap.zst");
}

bool is_hesai_capture(const fs::path& file)
{
    const std::string name = file.filename().string();
    return name.ends_with(".pcap") || is_compressed_capture(name);
}

std::vector<fs::path> hesai_recorder_chunks(const fs::path& dir)
{
    std::vector<fs::path> compressed, plain;
    std::error_code ec;
    for (const auto& e : fs::directory_iterator(dir, ec))
    {
        const std::string n = e.path().filename().string();
        if (n.rfind("lidar", 0) != 0)
            continue;
        if (is_compressed_capture(n))
            compressed.push_back(e.path());
        else if (n.ends_with(".pcap"))
            plain.push_back(e.path());
    }
    for (const auto& p : plain)
    {
        const auto has_copy = [&](const char* suffix)
        {
            return std::find(compressed.begin(), compressed.end(), fs::path(p.string() + suffix)) != compressed.end();
        };
        if (!has_copy(".zstd") && !has_copy(".zst"))
            compressed.push_back(p);
    }
    std::sort(compressed.begin(), compressed.end());
    return compressed;
}

bool decode_hesai_capture(
    const fs::path& file, uint16_t udp_port, HesaiDecoder& decoder, std::string& error, const std::function<void(uint64_t)>& on_bytes)
{
    rosbags::PcapUdpReader pcap(file);
    if (!pcap.isOpen())
    {
        error = pcap.error();
        return false;
    }
    const bool ok = pcap.read(
        [&](const rosbags::UdpDatagram& d)
        {
            if (on_bytes)
                on_bytes(pcap.stats().compressed_bytes_read);
            if (d.dst_port == udp_port)
                decoder.push(d.payload, d.size);
        });
    if (!ok)
        error = pcap.error();
    return ok;
}
