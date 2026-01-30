// message_bridge/include/message_bridge/sonar_aggregator.hpp
#pragma once

#include "sonar_packet.hpp"
#include <map>
#include <vector>
#include <chrono>

/**
 * Simple aggregator: collects packets for a single scan cycle (0..N-1).
 * The node controls start of a scan (sends packet requests in sequence); aggregator
 * receives replies and when all expected packets are present it assembles them.
 */
namespace message_bridge {

struct AggregatedScan
{
  uint8_t head_id = 0;
  uint8_t range = 0;
  uint8_t data_points = 8;
  uint8_t frequency = 0;
  float nadir_offset_deg = 0.0f;

  std::map<uint8_t, SonarPacket> packets_by_no;
  std::chrono::steady_clock::time_point t_started = std::chrono::steady_clock::now();

  void reset()
  {
    packets_by_no.clear();
    t_started = std::chrono::steady_clock::now();
  }

  bool is_complete(size_t expected_packets) const
  {
    return packets_by_no.size() == expected_packets;
  }

  // assemble full byte stream in packet number order
  std::vector<uint8_t> assembled_echo() const
  {
    std::vector<uint8_t> out;
    for (auto & kv : packets_by_no) {
      const auto & p = kv.second;
      out.insert(out.end(), p.echo_data.begin(), p.echo_data.end());
    }
    return out;
  }
};

} // namespace message_bridge
