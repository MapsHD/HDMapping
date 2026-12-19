#include <doctest.h>

#include "../lidar_odometry_utils.h"

#include <filesystem>
#include <fstream>

namespace
{
    using ImuSamples = std::vector<std::tuple<std::pair<double, double>, Eigen::Vector3f, Eigen::Vector3f>>;

    // One sample at `t` [s]; the Unix timestamp is t + 1000, gyro and accelerometer readings are `value` on every axis
    void appendSample(ImuSamples& imu, double t, float value)
    {
        imu.emplace_back(std::pair(t, t + 1000.0), Eigen::Vector3f::Constant(value), Eigen::Vector3f::Constant(-value));
    }
} // namespace

TEST_CASE("average_imu_to_rate: a rate <= 0 returns the samples unchanged")
{
    ImuSamples imu;
    appendSample(imu, 10.000, 1.0f);
    appendSample(imu, 10.001, 2.0f);

    for (const double rate : { -1.0, 0.0 })
    {
        const auto averaged = average_imu_to_rate(imu, rate);
        REQUIRE(averaged.size() == imu.size());
        for (size_t i = 0; i < imu.size(); i++)
        {
            CHECK(std::get<0>(averaged[i]) == std::get<0>(imu[i]));
            CHECK(std::get<1>(averaged[i]) == std::get<1>(imu[i]));
            CHECK(std::get<2>(averaged[i]) == std::get<2>(imu[i]));
        }
    }
}

TEST_CASE("average_imu_to_rate: each bin of 1 / rate seconds becomes the mean of its readings at its last sample's time")
{
    ImuSamples imu;
    appendSample(imu, 10.000, 1.0f); // 200 Hz: bin [10.000, 10.005)
    appendSample(imu, 10.001, 2.0f);
    appendSample(imu, 10.002, 3.0f);
    appendSample(imu, 10.003, 6.0f);
    appendSample(imu, 10.006, 10.0f); // bin [10.005, 10.010)
    appendSample(imu, 10.008, 20.0f);

    const auto averaged = average_imu_to_rate(imu, 200.0);
    REQUIRE(averaged.size() == 2);

    CHECK(std::get<0>(averaged[0]).first == doctest::Approx(10.003));
    CHECK(std::get<0>(averaged[0]).second == doctest::Approx(1010.003));
    CHECK(std::get<1>(averaged[0]).x() == doctest::Approx(3.0));
    CHECK(std::get<2>(averaged[0]).z() == doctest::Approx(-3.0));

    CHECK(std::get<0>(averaged[1]).first == doctest::Approx(10.008));
    CHECK(std::get<1>(averaged[1]).y() == doctest::Approx(15.0));
    CHECK(std::get<2>(averaged[1]).x() == doctest::Approx(-15.0));
}

TEST_CASE("average_imu_to_rate: samples on either side of a gap stay apart")
{
    ImuSamples imu;
    appendSample(imu, 10.0000, 1.0f);
    appendSample(imu, 10.0010, 3.0f);
    appendSample(imu, 10.1002, 5.0f); // 20 bins later, the bins in between are empty
    appendSample(imu, 10.1012, 7.0f);

    const auto averaged = average_imu_to_rate(imu, 200.0);
    REQUIRE(averaged.size() == 2);
    CHECK(std::get<0>(averaged[0]).first == doctest::Approx(10.0010));
    CHECK(std::get<1>(averaged[0]).x() == doctest::Approx(2.0));
    CHECK(std::get<0>(averaged[1]).first == doctest::Approx(10.1012));
    CHECK(std::get<1>(averaged[1]).x() == doctest::Approx(6.0));
}

TEST_CASE("load_imu: in a file without a header every row is read once and a row that cannot be read is skipped")
{
    const auto path = std::filesystem::temp_directory_path() / "hdmapping_test_load_imu_legacy.csv";
    {
        // time [ns], gyro xyz, acc xyz, imuId; the file ends with a newline
        std::ofstream f(path);
        f << "1000000000 0.1 0.2 0.3 0.4 0.5 0.6 0\n"
             "2000000000 0.1 0.2 0.3 0.4\n"
             "3000000000 0.7 0.2 0.3 0.4 0.5 0.6 0\n"
             "\n"
             "4000000000 nan 0.2 0.3 0.4 0.5 0.6 0\n"
             "5000000000 0.1 0.2 0.3 0.4 0.5 0.6 1\n"
             "6000000000 0.8 0.2 0.3 0.4 0.5 0.6 0\n";
    }

    const auto imu = load_imu(path.string(), 0);
    std::filesystem::remove(path);

    REQUIRE(imu.size() == 3);
    CHECK(std::get<0>(imu[0]).first == doctest::Approx(1.0));
    CHECK(std::get<0>(imu[1]).first == doctest::Approx(3.0));
    CHECK(std::get<1>(imu[1]).x() == doctest::Approx(0.7));
    CHECK(std::get<0>(imu[2]).first == doctest::Approx(6.0));
    CHECK(std::get<1>(imu[2]).x() == doctest::Approx(0.8));
    CHECK(std::get<2>(imu[2]).z() == doctest::Approx(0.6));
}

TEST_CASE("rotate_imu: +90 deg about z maps the IMU x axis to lidar y and y to -x")
{
    ImuSamples imu;
    imu.emplace_back(std::pair(10.0, 1010.0), Eigen::Vector3f(1.0f, 0.0f, 0.5f), Eigen::Vector3f(0.0f, 1.0f, 0.0f));

    // not normalized on purpose: the rotation is the same
    rotate_imu(imu, Eigen::Quaterniond(2.0, 0.0, 0.0, 2.0));

    const auto& [timestamps, gyr, acc] = imu[0];
    CHECK(timestamps.first == 10.0);
    CHECK(timestamps.second == 1010.0);
    CHECK(gyr.x() == doctest::Approx(0.0));
    CHECK(gyr.y() == doctest::Approx(1.0));
    CHECK(gyr.z() == doctest::Approx(0.5));
    CHECK(acc.x() == doctest::Approx(-1.0));
    CHECK(acc.y() == doctest::Approx(0.0));
    CHECK(acc.z() == doctest::Approx(0.0));
}

TEST_CASE("load_imu: a row with a value that is not a number is skipped and the rows after it are still read")
{
    const auto path = std::filesystem::temp_directory_path() / "hdmapping_test_load_imu_not_a_number.csv";
    {
        std::ofstream f(path);
        f << "timestamp gyroX gyroY gyroZ accX accY accZ imuId timestampUnix\n"
             "1000000000 0.1 0.2 0.3 0.4 0.5 0.6 0 1700000000001\n"
             "2000000000 0.1 0.2 0.3 0.4 0.5 0.6 1 1700000000002\n"
             "3000000000 nan 0.2 0.3 0.4 0.5 0.6 0 1700000000003\n"
             "4000000000 0.1 0.2 0.3 0.4 0.5 0.6 0 1700000000004\n"
             "5000000000 0.1 0.2 0.3 0.4 0.5 0.6 0 1700000000005\n";
    }

    const auto imu = load_imu(path.string(), 0);
    std::filesystem::remove(path);

    REQUIRE(imu.size() == 3);
    CHECK(std::get<0>(imu[0]).first == doctest::Approx(1.0));
    CHECK(std::get<0>(imu[1]).first == doctest::Approx(4.0));
    CHECK(std::get<0>(imu[1]).second == doctest::Approx(1700000000004.0 / 1e9));
    CHECK(std::get<0>(imu[2]).first == doctest::Approx(5.0));
    CHECK(std::get<1>(imu[2]).x() == doctest::Approx(0.1));
    CHECK(std::get<2>(imu[2]).z() == doctest::Approx(0.6));
}
