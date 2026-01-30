#pragma once
// sonar_processing/utils.hpp
#include <cstdint>
#include <cstddef>
#include <memory>
#include <string>
#include <arpa/inet.h>

namespace sonar_processing::utils
{

// Copy helpers using shared offset (conforms to your existing style)
template<typename T>
inline void memcpyFrom(T* dest, const uint8_t* src, std::shared_ptr<size_t> offset, size_t size = sizeof(T)) {
  std::memcpy(dest, &src[*offset], size);
  *offset += size;
}
template<typename T>
inline void memcpyTo(uint8_t* dest, const T* src, std::shared_ptr<size_t> offset, size_t size = sizeof(T)) {
  std::memcpy(&dest[*offset], src, size);
  *offset += size;
}

// Bit manipulation on a single byte
inline bool readBit(uint8_t byte, uint8_t pos) { return ((byte >> pos) & 0x1) != 0; }
inline void setBit(uint8_t &byte, uint8_t pos) { byte |= (uint8_t(1) << pos); }
inline void clearBit(uint8_t &byte, uint8_t pos) { byte &= ~(uint8_t(1) << pos); }
inline void toggleBit(uint8_t &byte, uint8_t pos) { byte ^= (uint8_t(1) << pos); }

// convert dotted IP string to uint32 (host-endian in_addr_t)
inline uint32_t ipStrToUint(const std::string &ip) {
  in_addr a{};
  inet_pton(AF_INET, ip.c_str(), &a);
  return a.s_addr;
}
} // namespace sonar_processing::utils
