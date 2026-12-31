#include <doctest.h>

#include <Core/gnss.h>
#include <Core/gnss_filter_json.h>
#include <Core/nmea.h>

#include <filesystem>
#include <fstream>

TEST_CASE("GNSS filter accepts by solution type")
{
    GnssFilter filter;
    CHECK(filter.accepts(1, 1.0, std::nullopt));
    CHECK(filter.accepts(2, 1.0, std::nullopt));
    CHECK(filter.accepts(4, 1.0, std::nullopt));
    CHECK(filter.accepts(5, 1.0, std::nullopt));
    CHECK_FALSE(filter.accepts(0, 1.0, std::nullopt));
    CHECK_FALSE(filter.accepts(6, 1.0, std::nullopt));

    filter.accepted_fix_quality = { 4 };
    CHECK(filter.accepts(4, 1.0, std::nullopt));
    CHECK_FALSE(filter.accepts(5, 1.0, std::nullopt));
}

TEST_CASE("GNSS filter HDOP and VDOP gates")
{
    GnssFilter filter;
    filter.max_hdop = 1.0;
    CHECK(filter.accepts(4, 1.0, 1.0));
    CHECK_FALSE(filter.accepts(4, 1.01, 1.0));

    filter.max_vdop = 1.2;
    CHECK(filter.accepts(4, 0.8, 1.2));
    CHECK_FALSE(filter.accepts(4, 0.8, 1.3));
}

TEST_CASE("GNSS filter removes measurements without valid DOP only while a DOP gate or DOP scaling is on")
{
    GnssFilter filter;
    CHECK(filter.accepts(4, 0.0, std::nullopt));

    filter.max_hdop = 2.0;
    CHECK_FALSE(filter.accepts(4, 0.8, std::nullopt));
    CHECK_FALSE(filter.accepts(4, 0.0, 1.0));
    CHECK(filter.accepts(4, 0.8, 1.0));

    filter.max_hdop.reset();
    filter.dop_scaling = GnssFilter::DopScaling{};
    CHECK_FALSE(filter.accepts(4, 0.8, std::nullopt));
    CHECK(filter.accepts(4, 0.8, 1.0));
}

TEST_CASE("GNSS filter weights")
{
    GnssFilter filter;
    const auto unscaled = filter.weights(0.75, 1.16, 0.01);
    CHECK(unscaled.horizontal == 0.01);
    CHECK(unscaled.vertical == 0.01);

    filter.dop_scaling = GnssFilter::DopScaling{ 10.0, 2.0 };
    const auto scaled = filter.weights(0.5, 2.0, 0.01);
    CHECK(scaled.horizontal == doctest::Approx(1.0 / (5.0 * 5.0)));
    CHECK(scaled.vertical == doctest::Approx(1.0 / (4.0 * 4.0)));
    // 10 m at DOP 1 gives the unscaled Pose Graph SLAM weight.
    filter.dop_scaling = GnssFilter::DopScaling{};
    CHECK(filter.weights(1.0, 1.0, 0.01).horizontal == doctest::Approx(0.01));
}

TEST_CASE("GNSS filter JSON round trip")
{
    GnssFilter filter;
    filter.accepted_fix_quality = { 4, 5 };
    filter.max_hdop = 1.5;
    filter.dop_scaling = GnssFilter::DopScaling{ 0.5, 1.5 };

    const nlohmann::json j = gnss_filter_to_json(filter);
    CHECK_FALSE(j.contains("max_vdop"));
    const GnssFilter back = gnss_filter_from_json(j);
    CHECK(back.accepted_fix_quality == std::set<int>{ 4, 5 });
    REQUIRE(back.max_hdop);
    CHECK(*back.max_hdop == 1.5);
    CHECK_FALSE(back.max_vdop);
    REQUIRE(back.dop_scaling);
    CHECK(back.dop_scaling->horizontal_m == 0.5);
    CHECK(back.dop_scaling->vertical_m == 1.5);
}

TEST_CASE("GNSS filter from an empty JSON object keeps the defaults")
{
    const GnssFilter filter = gnss_filter_from_json(nlohmann::json::object());
    CHECK(filter.accepted_fix_quality == GnssFilter{}.accepted_fix_quality);
    CHECK_FALSE(filter.max_hdop);
    CHECK_FALSE(filter.max_vdop);
    CHECK_FALSE(filter.dop_scaling);
}

TEST_CASE("parse GSA DOPs")
{
    using hd_mapping::nmea::parseGSA;
    // NMEA 4.10, with the system ID field.
    const auto gsa = parseGSA("$GNGSA,M,3,11,18,25,29,28,12,31,13,21,26,,,1.38,0.75,1.16,1*08");
    REQUIRE(gsa);
    CHECK(*gsa->pdop == doctest::Approx(1.38));
    CHECK(*gsa->hdop == doctest::Approx(0.75));
    CHECK(*gsa->vdop == doctest::Approx(1.16));

    // Before NMEA 4.10: VDOP is the last field, before the checksum.
    const auto old = parseGSA("$GPGSA,A,3,04,05,,09,12,,,24,,,,,2.5,1.3,2.1*39");
    REQUIRE(old);
    CHECK(*old->vdop == doctest::Approx(2.1));

    const auto empty = parseGSA("$GNGSA,A,1,,,,,,,,,,,,,,,,1*1D");
    REQUIRE(empty);
    CHECK_FALSE(empty->vdop);

    CHECK_FALSE(parseGSA("$GNGGA,142613.65,5206.5955416,N,02037.8249427,E,5,12,0.75,102.881,M,34.883,M,0.7,0093*6C"));
}

TEST_CASE("NMEA loader takes VDOP from the GSA of the same epoch")
{
    const auto path = std::filesystem::temp_directory_path() / "hdmapping_test_gnss_filter.nmea";
    {
        std::ofstream out(path);
        // Epoch 1: GGA, then three GSA (one per constellation) with the same lidar timestamp.
        out << "1798381564320674048 1798381564406669605 "
               "$GNGGA,142613.65,5206.5955416,N,02037.8249427,E,5,12,0.75,102.881,M,34.883,M,0.7,0093*6C\n"
            << "1798381564320674048 1798381564406718400 $GNGSA,M,3,11,18,25,29,28,12,31,13,21,26,,,1.38,0.75,1.16,1*08\n"
            << "1798381564320674048 1798381564406759270 $GNGSA,M,3,02,27,30,34,36,,,,,,,,1.38,0.75,1.16,3*07\n"
            << "1798381564320674048 1798381564406792473 $GNGSA,M,3,,,,,,,,,,,,,1.38,0.75,1.16,4*06\n";
        // Epoch 2: GGA only.
        out << "1798381564445807872 1798381564454907819 "
               "$GNGGA,142613.70,5206.5955589,N,02037.8249159,E,5,12,0.75,102.881,M,34.883,M,0.7,0093*63\n";
        // A GSA of another epoch is not attached to epoch 2.
        out << "1798381564570000000 1798381564454956577 $GNGSA,M,3,11,18,25,29,28,12,31,13,21,26,,,1.38,0.75,1.16,1*08\n";
    }

    GNSS gnss;
    REQUIRE(gnss.load_raw_data_from_nmea({ path.string() }));
    std::filesystem::remove(path);

    REQUIRE(gnss.gnss_poses.size() == 2);
    const auto& first = gnss.gnss_poses[0];
    CHECK(first.fix_quality == 5);
    CHECK(first.hdop == doctest::Approx(0.75));
    CHECK(first.satelites_tracked == 12);
    REQUIRE(first.vdop);
    CHECK(*first.vdop == doctest::Approx(1.16));
    REQUIRE(first.pdop);
    CHECK(*first.pdop == doctest::Approx(1.38));
    CHECK_FALSE(gnss.gnss_poses[1].vdop);
    CHECK_FALSE(gnss.gnss_poses[1].pdop);
}

TEST_CASE("GNSS pose is paired with a trajectory node only if accepted and within 0.1 s")
{
    PointCloud pc;
    for (double t : { 0.0, 1e9, 2e9 })
    {
        PointCloud::LocalTrajectoryNode node{};
        node.timestamps = { t, 0.0 };
        node.m_pose = Eigen::Affine3d::Identity();
        pc.local_trajectory.push_back(node);
    }

    GNSS gnss;
    GNSS::GlobalPose pose;
    pose.fix_quality = 4;
    pose.timestamp = 1e9 - 5e7; // 50 ms before node 1
    gnss.gnss_poses.push_back(pose);
    pose.timestamp = 1e9 - 2e8; // 200 ms before node 1
    gnss.gnss_poses.push_back(pose);
    pose.timestamp = 2e9;
    pose.fix_quality = 0; // invalid fix
    gnss.gnss_poses.push_back(pose);

    REQUIRE(gnss.matching_trajectory_node(pc, 0));
    CHECK(*gnss.matching_trajectory_node(pc, 0) == 1);
    CHECK_FALSE(gnss.matching_trajectory_node(pc, 1));
    CHECK_FALSE(gnss.matching_trajectory_node(pc, 2));

    gnss.filter.accepted_fix_quality = { 5 };
    CHECK_FALSE(gnss.matching_trajectory_node(pc, 0));
}
