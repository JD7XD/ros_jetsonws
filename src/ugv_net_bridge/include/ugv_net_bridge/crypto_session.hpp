#pragma once

#include <arpa/inet.h>

#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

#include "ugv_net_bridge/encrypt_decrypt.hpp"

namespace ugv_net_bridge {

/**
 * @brief Generic X25519 + HKDF-SHA256 + AES-256-GCM session
 *
 * Provides:
 *  - Handshake:
 *      Client: send 32-byte pub, then receive 32-byte pub from server.
 *      Server: receive 32-byte pub, return 32-byte pub.
 *  - Once ready, encrypt/decrypt frames:
 *      Frame format: IV(12) || TAG(16) || LEN(4, net) || CIPHERTEXT
 */
class CryptoSession {
 public:
  enum class Role { Client, Server };

  explicit CryptoSession(Role role);
  ~CryptoSession();

  bool is_ready() const { return ready_; }
  Role role() const { return role_; }

  // CLIENT SIDE:
  // Build 32-byte public key to send as "hello" to server.
  bool build_client_hello(std::vector<uint8_t>& out_client_pub);

  // CLIENT SIDE:
  // Handle 32-byte server public key and derive symmetric key.
  bool on_server_hello(const uint8_t* server_pub, size_t len);

  // SERVER SIDE:
  // Handle 32-byte client public key, derive symmetric key, and produce
  // 32-byte server pub to send back.
  bool handle_client_hello(const uint8_t* client_pub, size_t len,
                           std::vector<uint8_t>& out_server_pub);

  // Encrypt plaintext into frame:
  //   IV(12) || TAG(16) || LEN(4, net) || CIPHERTEXT
  bool encrypt_frame(const uint8_t* plaintext, size_t plaintext_len,
                     std::vector<uint8_t>& out_packet);

  // Decrypt full frame back to plaintext
  bool decrypt_frame(const uint8_t* packet, size_t packet_len,
                     std::vector<uint8_t>& out_plain);

 private:
  Role role_;
  bool ready_{false};

  EncryptDecrypt crypto_;

  EVP_PKEY* local_key_{nullptr};
  std::vector<unsigned char> local_pub_;
  std::vector<unsigned char> shared_secret_;
  std::vector<unsigned char> sym_key_;

  bool ensure_local_key();
  bool derive_key_from_peer_pub(const unsigned char* peer_pub, size_t len);
};

}  // namespace ugv_net_bridge
