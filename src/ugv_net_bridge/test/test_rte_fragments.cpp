#include <gtest/gtest.h>

#include <ugv_net_bridge/rte_deserializer.hpp>

using namespace gis;

class RteFragmentTest : public ::testing::Test {
 protected:
  Route route;

  std::vector<uint8_t> make_fragment(uint8_t frag_idx, uint8_t frag_count,
                                     const std::vector<Waypoint>& wps,
                                     uint16_t total_count) {
    size_t payload_size = 2 + 1 + wps.size() * Waypoint::expected_wire_size();
    std::vector<uint8_t> buf(41 + payload_size, 0);

    // Tag + version
    buf[0] = 'R';
    buf[1] = 'T';
    buf[2] = 'E';
    buf[3] = 0x01;
    buf[6] = 0x02;

    // Fragment index/count
    buf[34] = frag_idx;
    buf[35] = frag_count;

    // Total waypoint count (network order)
    buf[39] = (total_count >> 8) & 0xFF;
    buf[40] = total_count & 0xFF;

    // Waypoints
    size_t p = 41;
    for (const auto& wp : wps) {
      buf[p++] = (wp.serial_no >> 8) & 0xFF;
      buf[p++] = wp.serial_no & 0xFF;
      buf[p++] = wp.mission_type;
      buf[p++] = wp.waypoint_tag;
      uint64_t lat_bits;
      std::memcpy(&lat_bits, &wp.latitude_deg, 8);
      for (int i = 7; i >= 0; --i) buf[p++] = (lat_bits >> (i * 8)) & 0xFF;
      uint64_t lon_bits;
      std::memcpy(&lon_bits, &wp.longitude_deg, 8);
      for (int i = 7; i >= 0; --i) buf[p++] = (lon_bits >> (i * 8)) & 0xFF;
      buf[p++] = (wp.running_depth_m >> 8) & 0xFF;
      buf[p++] = wp.running_depth_m & 0xFF;
      buf[p++] = wp.speed_mps;
    }

    return buf;
  }
};

TEST_F(RteFragmentTest, FragmentedWaypointsMergeCorrectly) {
  RteDeserializer deserializer;

  std::vector<std::vector<Waypoint>> fragments_wps = {
      {make_waypoint(1, 1.1, 2.2, 10, 5), make_waypoint(2, 3.3, 4.4, 20, 6)},
      {make_waypoint(3, 5.5, 6.6, 30, 7), make_waypoint(4, 7.7, 8.8, 40, 8)},
      {make_waypoint(5, 9.9, 10.10, 50, 9)}};

  uint16_t total_wp_count = 5;

  for (size_t i = 0; i < fragments_wps.size(); ++i) {
    auto buf = make_fragment(i, fragments_wps.size(), fragments_wps[i],
                             total_wp_count);
    size_t parsed_count =
        deserializer.deserialize_fragment(buf.data(), buf.size(), route);
    ASSERT_EQ(parsed_count, fragments_wps[i].size())
        << "Fragment " << i << " parsing failed";
  }

  ASSERT_EQ(route.waypoints.size(), total_wp_count);
  for (uint16_t i = 0; i < total_wp_count; ++i) {
    EXPECT_EQ(route.waypoints[i].serial_no, i + 1);
  }
}

// Edge Case: Out-of-Order Fragments
TEST_F(RteFragmentTest, OutOfOrderFragments) {
  RteDeserializer deserializer;
  route.waypoints.clear();

  std::vector<std::vector<Waypoint>> fragments_wps = {
      {make_waypoint(3, 5.5, 6.6, 30, 7)},  // fragment 2
      {make_waypoint(1, 1.1, 2.2, 10, 5),
       make_waypoint(2, 3.3, 4.4, 20, 6)},  // fragment 0
      {make_waypoint(4, 7.7, 8.8, 40, 8),
       make_waypoint(5, 9.9, 10.10, 50, 9)}  // fragment 1
  };

  uint16_t total_wp_count = 5;

  std::vector<size_t> frag_order = {1, 2, 0};  // simulate out-of-order arrival
  for (size_t idx : frag_order) {
    auto buf = make_fragment(idx, fragments_wps.size(), fragments_wps[idx],
                             total_wp_count);
    size_t parsed_count =
        deserializer.deserialize_fragment(buf.data(), buf.size(), route);
    ASSERT_EQ(parsed_count, fragments_wps[idx].size());
  }

  ASSERT_EQ(route.waypoints.size(), total_wp_count);
}

// Edge Case: Duplicate fragments
TEST_F(RteFragmentTest, DuplicateFragments) {
  RteDeserializer deserializer;
  route.waypoints.clear();

  auto buf0 = make_fragment(0, 2, {make_waypoint(1, 1.1, 2.2, 10, 5)}, 2);
  auto buf1 = make_fragment(1, 2, {make_waypoint(2, 3.3, 4.4, 20, 6)}, 2);

  // Duplicate arrival
  deserializer.deserialize_fragment(buf0.data(), buf0.size(), route);
  deserializer.deserialize_fragment(buf0.data(), buf0.size(), route);
  deserializer.deserialize_fragment(buf1.data(), buf1.size(), route);
  deserializer.deserialize_fragment(buf1.data(), buf1.size(), route);

  ASSERT_EQ(route.waypoints.size(), 2);
  EXPECT_EQ(route.waypoints[0].serial_no, 1);
  EXPECT_EQ(route.waypoints[1].serial_no, 2);
}

// Edge Case: Missing fragment
TEST_F(RteFragmentTest, MissingFragment) {
  RteDeserializer deserializer;
  route.waypoints.clear();

  auto buf0 = make_fragment(0, 3, {make_waypoint(1, 1.1, 2.2, 10, 5)}, 3);
  auto buf2 = make_fragment(2, 3, {make_waypoint(3, 5.5, 6.6, 30, 7)}, 3);

  deserializer.deserialize_fragment(buf0.data(), buf0.size(), route);
  deserializer.deserialize_fragment(buf2.data(), buf2.size(), route);

  // Only two waypoints received, missing fragment 1
  ASSERT_EQ(route.waypoints.size(), 2);
  EXPECT_EQ(route.waypoints[0].serial_no, 1);
  EXPECT_EQ(route.waypoints[1].serial_no, 3);
}

// Edge Case: Empty fragment
TEST_F(RteFragmentTest, EmptyFragment) {
  RteDeserializer deserializer;
  route.waypoints.clear();

  std::vector<uint8_t> empty_buf(41, 0);
  empty_buf[0] = 'R';
  empty_buf[1] = 'T';
  empty_buf[2] = 'E';
  empty_buf[3] = 0x01;
  empty_buf[6] = 0x02;

  size_t parsed_count = deserializer.deserialize_fragment(
      empty_buf.data(), empty_buf.size(), route);
  ASSERT_EQ(parsed_count, 0);  // should fail gracefully
}
