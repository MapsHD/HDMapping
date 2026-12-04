#include <doctest.h>

#include <Core/imu_rest_detection.h>

#include <cmath>

namespace
{
    //! Feeds rate_hz samples of a level IMU from t_begin to t_end; moving adds a rotation about z with gyro and
    //! accelerometer jitter well over the rest thresholds.
    void feed(ImuRestDetector& detector, double rate_hz, double t_begin, double t_end, bool moving)
    {
        const double dt = 1.0 / rate_hz;
        for (double t = t_begin; t < t_end - dt / 2; t += dt)
        {
            Eigen::Vector3d gyr = Eigen::Vector3d::Zero();
            Eigen::Vector3d acc(0.0, 0.0, 1.0);
            if (moving)
            {
                gyr.z() = 0.5 + 0.3 * std::sin(10.0 * t);
                acc.x() = 0.2 * std::sin(7.0 * t);
            }
            detector.update(t, gyr, acc);
        }
    }
} // namespace

TEST_CASE("ImuRestDetector finds still, moving, still")
{
    const double rate = 200.0;
    ImuRestDetector detector({}, 1.0 / rate);
    CHECK(detector.window() == 1);
    feed(detector, rate, 0.0, 10.0, false);
    feed(detector, rate, 10.0, 15.0, true);
    feed(detector, rate, 15.0, 30.0, false);
    const auto& segments = detector.finish();

    REQUIRE(segments.size() == 2);
    // VQF flags rest once still for rest_min_t; the segment starts that much earlier
    CHECK(segments[0].first == doctest::Approx(0.0).epsilon(0.05));
    CHECK(segments[0].second == doctest::Approx(10.0).epsilon(0.01));
    // after motion the rest filter (rest_filter_tau) settles before the stillness starts to count
    CHECK(segments[1].first >= 15.0);
    CHECK(segments[1].first < 16.5);
    CHECK(segments[1].second == doctest::Approx(30.0 - 1.0 / rate));
}

TEST_CASE("ImuRestDetector finds no rest while moving")
{
    ImuRestDetector detector({}, 1.0 / 200.0);
    feed(detector, 200.0, 0.0, 20.0, true);
    CHECK(detector.finish().empty());
}

TEST_CASE("ImuRestDetector ignores the gyroscope")
{
    // still with a 4 deg/s gyro bias, over VQF's 2 deg/s bias clip
    ImuRestDetector detector({}, 1.0 / 200.0);
    for (int i = 0; i < 2000; i++)
        detector.update(i / 200.0, Eigen::Vector3d(4.0 * M_PI / 180.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, 1.0));
    const auto& segments = detector.finish();
    REQUIRE(segments.size() == 1);
    CHECK(segments[0].second - segments[0].first > 8.0);
}

TEST_CASE("ImuRestDetector averages a fast IMU")
{
    const double rate = 1400.0;
    ImuRestDetector detector({}, 1.0 / rate);
    CHECK(detector.window() == 7);

    // still, but each sample alternates far over the accelerometer threshold; the average over 1/200 s cancels it
    for (int i = 0; i < static_cast<int>(10.0 * rate); i++)
    {
        const double sign = i % 2 == 0 ? 1.0 : -1.0;
        detector.update(i / rate, Eigen::Vector3d::Zero(), Eigen::Vector3d(sign * 0.1, 0.0, 1.0));
    }
    const auto& segments = detector.finish();
    REQUIRE(segments.size() == 1);
    CHECK(segments[0].second - segments[0].first > 8.0);
}
