#pragma once

#include <openssl/err.h>
#include <openssl/evp.h>
#include <openssl/hmac.h>
#include <openssl/rand.h>

#include <cstring>
#include <iomanip>
#include <iostream>
#include <string>
#include <vector>

namespace ugv_net_bridge {

class EncryptDecrypt {
 public:
  EncryptDecrypt();
  bool aes_gcm_encrypt(const std::vector<unsigned char>& key,
                       const unsigned char* iv, int iv_len,
                       const std::string& plaintext,
                       std::vector<unsigned char>& ciphertext,
                       std::vector<unsigned char>& tag_out);
  bool aes_256_gcm_decrypt(const std::vector<unsigned char>& key,
                           const unsigned char* iv, int iv_len,
                           const unsigned char* tag, int tag_len,
                           const unsigned char* ciphertext, int ciphertext_len,
                           std::vector<unsigned char>& plaintext_out);
  bool hkdf_sha256(const std::vector<unsigned char>& ikm,
                   const unsigned char* salt, size_t salt_len,
                   const unsigned char* info, size_t info_len,
                   std::vector<unsigned char>& out, size_t out_len);
  bool derive_shared_secret(EVP_PKEY* mykey, const unsigned char* peer_pub,
                            size_t peer_pub_len,
                            std::vector<unsigned char>& shared);
  bool get_raw_public(EVP_PKEY* pkey, std::vector<unsigned char>& out);
  EVP_PKEY* generate_x25519_key();
  static void handleOpenSSLErrors();
  static void print_hex(const std::vector<unsigned char>& v,
                        const std::string& label);
};

}  // namespace ugv_net_bridge
