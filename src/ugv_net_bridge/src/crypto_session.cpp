//crypto_session.cpp
#include "ugv_net_bridge/crypto_session.hpp"

namespace ugv_net_bridge {

CryptoSession::CryptoSession(Role role) : role_(role) {}

CryptoSession::~CryptoSession() {
  if (local_key_) {
    EVP_PKEY_free(local_key_);
    local_key_ = nullptr;
  }
}

bool CryptoSession::ensure_local_key() {
  if (local_key_) return true;
  local_key_ = crypto_.generate_x25519_key();
  if (!local_key_) return false;
  if (!crypto_.get_raw_public(local_key_, local_pub_)) return false;
  return true;
}

bool CryptoSession::derive_key_from_peer_pub(const unsigned char* peer_pub,
                                             size_t len) {
  if (!ensure_local_key()) return false;
  if (!crypto_.derive_shared_secret(local_key_, peer_pub, len,
                                    shared_secret_)) {
    return false;
  }

  const unsigned char salt[1] = {0};
  const unsigned char info[] = "udp-x25519-handshake";
  sym_key_.clear();
  if (!crypto_.hkdf_sha256(shared_secret_, salt, 0, info,
                           strlen((const char*)info), sym_key_, 32)) {
    return false;
  }

  ready_ = true;
  return true;
}

// CLIENT

bool CryptoSession::build_client_hello(std::vector<uint8_t>& out_client_pub) {
  if (role_ != Role::Client) return false;
  if (!ensure_local_key()) return false;
  out_client_pub.assign(local_pub_.begin(), local_pub_.end());
  return true;
}

bool CryptoSession::on_server_hello(const uint8_t* server_pub, size_t len) {
  if (role_ != Role::Client) return false;
  if (len != 32) return false;
  return derive_key_from_peer_pub(server_pub, len);
}

// SERVER

bool CryptoSession::handle_client_hello(const uint8_t* client_pub, size_t len,
                                        std::vector<uint8_t>& out_server_pub) {
  if (role_ != Role::Server) return false;
  if (len != 32) return false;
  if (!ensure_local_key()) return false;
  if (!derive_key_from_peer_pub(client_pub, len)) return false;
  out_server_pub.assign(local_pub_.begin(), local_pub_.end());
  return true;
}

// Encrypt: IV(12) || TAG(16) || LEN(4, net) || CIPHERTEXT

bool CryptoSession::encrypt_frame(const uint8_t* plaintext,
                                  size_t plaintext_len,
                                  std::vector<uint8_t>& out_packet) {
  if (!ready_ || sym_key_.size() != 32) return false;

  unsigned char iv[12];
  if (RAND_bytes(iv, sizeof(iv)) != 1) {
    EncryptDecrypt::handleOpenSSLErrors();
    return false;
  }

  std::string plain_str(reinterpret_cast<const char*>(plaintext),
                        plaintext_len);
  std::vector<unsigned char> ciphertext;
  std::vector<unsigned char> tag;

  if (!crypto_.aes_gcm_encrypt(sym_key_, iv, sizeof(iv), plain_str, ciphertext,
                               tag)) {
    return false;
  }

  if (tag.size() != 16) {
    std::cerr << "[CryptoSession] Unexpected tag size" << std::endl;
    return false;
  }

  out_packet.clear();
  out_packet.reserve(12 + 16 + 4 + ciphertext.size());

  out_packet.insert(out_packet.end(), iv, iv + 12);
  out_packet.insert(out_packet.end(), tag.begin(), tag.end());

  uint32_t clen = static_cast<uint32_t>(ciphertext.size());
  uint32_t clen_n = htonl(clen);
  unsigned char len_bytes[4];
  std::memcpy(len_bytes, &clen_n, 4);
  out_packet.insert(out_packet.end(), len_bytes, len_bytes + 4);

  out_packet.insert(out_packet.end(), ciphertext.begin(), ciphertext.end());
  return true;
}

bool CryptoSession::decrypt_frame(const uint8_t* packet, size_t packet_len,
                                  std::vector<uint8_t>& out_plain) {
  if (!ready_ || sym_key_.size() != 32) return false;
  if (packet_len < 12 + 16 + 4) return false;

  const unsigned char* iv = packet;
  const unsigned char* tag = packet + 12;

  uint32_t cipher_len_n = 0;
  std::memcpy(&cipher_len_n, packet + 12 + 16, 4);
  uint32_t cipher_len = ntohl(cipher_len_n);

  if (12 + 16 + 4 + cipher_len > packet_len) {
    std::cerr << "[CryptoSession] Invalid cipher length" << std::endl;
    return false;
  }

  const unsigned char* ciphertext = packet + 12 + 16 + 4;

  std::vector<unsigned char> plain;
  if (!crypto_.aes_256_gcm_decrypt(sym_key_, iv, 12, tag, 16, ciphertext,
                                   static_cast<int>(cipher_len), plain)) {
    return false;
  }

  out_plain.assign(plain.begin(), plain.end());
  return true;
}

}  // namespace ugv_net_bridge
