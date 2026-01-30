//encrypt_decrypt.cpp
#include "ugv_net_bridge/encrypt_decrypt.hpp"

namespace ugv_net_bridge {

EncryptDecrypt::EncryptDecrypt() = default;

void EncryptDecrypt::print_hex(const std::vector<unsigned char>& v,
                                const std::string& label) {
  std::cout << label << ": ";
  for (unsigned char c : v)
    std::cout << std::hex << std::setw(2) << std::setfill('0') << (int)c;
  std::cout << std::dec << std::endl;
}

void EncryptDecrypt::handleOpenSSLErrors() { ERR_print_errors_fp(stderr); }

EVP_PKEY* EncryptDecrypt::generate_x25519_key() {
  EVP_PKEY_CTX* pctx = EVP_PKEY_CTX_new_id(NID_X25519, NULL);
  if (!pctx) {
    handleOpenSSLErrors();
    return nullptr;
  }
  if (EVP_PKEY_keygen_init(pctx) <= 0) {
    handleOpenSSLErrors();
    EVP_PKEY_CTX_free(pctx);
    return nullptr;
  }
  EVP_PKEY* pkey = nullptr;
  if (EVP_PKEY_keygen(pctx, &pkey) <= 0) {
    handleOpenSSLErrors();
    EVP_PKEY_CTX_free(pctx);
    return nullptr;
  }
  EVP_PKEY_CTX_free(pctx);
  return pkey;
}

bool EncryptDecrypt::get_raw_public(EVP_PKEY* pkey,
                                     std::vector<unsigned char>& out) {
  size_t len = 0;
  if (EVP_PKEY_get_raw_public_key(pkey, NULL, &len) <= 0) {
    handleOpenSSLErrors();
    return false;
  }
  out.resize(len);
  if (EVP_PKEY_get_raw_public_key(pkey, out.data(), &len) <= 0) {
    handleOpenSSLErrors();
    return false;
  }
  return true;
}

bool EncryptDecrypt::derive_shared_secret(EVP_PKEY* mykey,
                                           const unsigned char* peer_pub,
                                           size_t peer_pub_len,
                                           std::vector<unsigned char>& shared) {
  EVP_PKEY* peer = EVP_PKEY_new_raw_public_key(EVP_PKEY_X25519, NULL, peer_pub,
                                               (int)peer_pub_len);
  if (!peer) {
    handleOpenSSLErrors();
    return false;
  }

  EVP_PKEY_CTX* ctx = EVP_PKEY_CTX_new(mykey, NULL);
  if (!ctx) {
    handleOpenSSLErrors();
    EVP_PKEY_free(peer);
    return false;
  }
  if (EVP_PKEY_derive_init(ctx) <= 0) {
    handleOpenSSLErrors();
    EVP_PKEY_free(peer);
    EVP_PKEY_CTX_free(ctx);
    return false;
  }
  if (EVP_PKEY_derive_set_peer(ctx, peer) <= 0) {
    handleOpenSSLErrors();
    EVP_PKEY_free(peer);
    EVP_PKEY_CTX_free(ctx);
    return false;
  }

  size_t secret_len = 0;
  if (EVP_PKEY_derive(ctx, NULL, &secret_len) <= 0) {
    handleOpenSSLErrors();
    EVP_PKEY_free(peer);
    EVP_PKEY_CTX_free(ctx);
    return false;
  }
  shared.resize(secret_len);
  if (EVP_PKEY_derive(ctx, shared.data(), &secret_len) <= 0) {
    handleOpenSSLErrors();
    EVP_PKEY_free(peer);
    EVP_PKEY_CTX_free(ctx);
    return false;
  }
  shared.resize(secret_len);

  EVP_PKEY_free(peer);
  EVP_PKEY_CTX_free(ctx);
  return true;
}

// Simple HKDF-SHA256 (RFC 5869) implemented with OpenSSL HMAC
bool EncryptDecrypt::hkdf_sha256(const std::vector<unsigned char>& ikm,
                                  const unsigned char* salt, size_t salt_len,
                                  const unsigned char* info, size_t info_len,
                                  std::vector<unsigned char>& out,
                                  size_t out_len) {
  // Extract
  unsigned int prk_len = EVP_MAX_MD_SIZE;
  unsigned char prk[EVP_MAX_MD_SIZE];
  if (!HMAC(EVP_sha256(), salt, (int)salt_len, ikm.data(), (int)ikm.size(), prk,
            &prk_len)) {
    handleOpenSSLErrors();
    return false;
  }

  // Expand
  out.clear();
  out.reserve(out_len);
  std::vector<unsigned char> previous;
  unsigned int hash_len = 32;  // SHA256
  unsigned char buffer[EVP_MAX_MD_SIZE];

  size_t n = (out_len + hash_len - 1) / hash_len;
  unsigned char counter = 1;
  for (size_t i = 0; i < n; ++i) {
    HMAC_CTX* hctx = HMAC_CTX_new();
    if (!hctx) {
      handleOpenSSLErrors();
      return false;
    }
    if (HMAC_Init_ex(hctx, prk, prk_len, EVP_sha256(), NULL) != 1) {
      handleOpenSSLErrors();
      HMAC_CTX_free(hctx);
      return false;
    }
    if (!previous.empty()) {
      if (HMAC_Update(hctx, previous.data(), previous.size()) != 1) {
        handleOpenSSLErrors();
        HMAC_CTX_free(hctx);
        return false;
      }
    }
    if (info && info_len > 0) {
      if (HMAC_Update(hctx, info, info_len) != 1) {
        handleOpenSSLErrors();
        HMAC_CTX_free(hctx);
        return false;
      }
    }
    if (HMAC_Update(hctx, &counter, 1) != 1) {
      handleOpenSSLErrors();
      HMAC_CTX_free(hctx);
      return false;
    }
    unsigned int len = 0;
    if (HMAC_Final(hctx, buffer, &len) != 1) {
      handleOpenSSLErrors();
      HMAC_CTX_free(hctx);
      return false;
    }
    HMAC_CTX_free(hctx);

    previous.assign(buffer, buffer + len);
    size_t copy_len = std::min<size_t>(hash_len, out_len - out.size());
    out.insert(out.end(), previous.begin(), previous.begin() + copy_len);
    ++counter;
  }
  return true;
}

// AES-256-GCM encrypt
// key must be 32 bytes, iv_len typically 12
bool EncryptDecrypt::aes_gcm_encrypt(const std::vector<unsigned char>& key,
                                      const unsigned char* iv, int iv_len,
                                      const std::string& plaintext,
                                      std::vector<unsigned char>& ciphertext,
                                      std::vector<unsigned char>& tag_out) {
  if ((int)key.size() != 32) {
    std::cerr << "AES key must be 32 bytes" << std::endl;
    return false;
  }

  EVP_CIPHER_CTX* ctx = EVP_CIPHER_CTX_new();
  if (!ctx) {
    handleOpenSSLErrors();
    return false;
  }

  bool ok = false;  // set to true on success

  do {
    // Initialize encryption operation for AES-256-GCM
    if (EVP_EncryptInit_ex(ctx, EVP_aes_256_gcm(), NULL, NULL, NULL) != 1) {
      handleOpenSSLErrors();
      break;
    }

    // Set IV length if not default (default is 12 for GCM but we keep explicit)
    if (EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_GCM_SET_IVLEN, iv_len, NULL) != 1) {
      handleOpenSSLErrors();
      break;
    }

    // Set key and IV
    if (EVP_EncryptInit_ex(ctx, NULL, NULL, key.data(), iv) != 1) {
      handleOpenSSLErrors();
      break;
    }

    // If you have AAD, call EVP_EncryptUpdate with NULL output buffer and AAD
    // data here.

    // Allocate output buffer (ciphertext length <= plaintext length +
    // block_size)
    int max_out_len =
        (int)plaintext.size() + EVP_CIPHER_block_size(EVP_aes_256_gcm());
    ciphertext.assign(max_out_len, 0);

    int out_len1 = 0;
    if (!plaintext.empty()) {
      if (EVP_EncryptUpdate(
              ctx, ciphertext.data(), &out_len1,
              reinterpret_cast<const unsigned char*>(plaintext.data()),
              (int)plaintext.size()) != 1) {
        handleOpenSSLErrors();
        break;
      }
    } else {
      out_len1 = 0;
    }

    int out_len2 = 0;
    if (EVP_EncryptFinal_ex(ctx, ciphertext.data() + out_len1, &out_len2) !=
        1) {
      handleOpenSSLErrors();
      break;
    }

    int ciphertext_len = out_len1 + out_len2;
    ciphertext.resize(ciphertext_len);

    // Get tag (16 bytes)
    tag_out.resize(16);
    if (EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_GCM_GET_TAG, (int)tag_out.size(),
                            tag_out.data()) != 1) {
      handleOpenSSLErrors();
      break;
    }

    ok = true;
  } while (0);

  EVP_CIPHER_CTX_free(ctx);
  return ok;
}

// AES-256-GCM decrypt. Returns true on success. plaintext_out is resized to
// plaintext length.
bool EncryptDecrypt::aes_256_gcm_decrypt(
    const std::vector<unsigned char>& key, const unsigned char* iv, int iv_len,
    const unsigned char* tag, int tag_len, const unsigned char* ciphertext,
    int ciphertext_len, std::vector<unsigned char>& plaintext_out) {
  if ((int)key.size() != 32) {
    std::cerr << "AES key must be 32 bytes" << std::endl;
    return false;
  }
  EVP_CIPHER_CTX* ctx = EVP_CIPHER_CTX_new();
  if (!ctx) {
    handleOpenSSLErrors();
    return false;
  }
  bool ok = false;

  do {
    if (EVP_DecryptInit_ex(ctx, EVP_aes_256_gcm(), NULL, NULL, NULL) != 1) {
      handleOpenSSLErrors();
      break;
    }
    if (EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_GCM_SET_IVLEN, iv_len, NULL) != 1) {
      handleOpenSSLErrors();
      break;
    }
    if (EVP_DecryptInit_ex(ctx, NULL, NULL, key.data(), iv) != 1) {
      handleOpenSSLErrors();
      break;
    }

    int len = 0;
    plaintext_out.resize(ciphertext_len);
    if (ciphertext_len > 0) {
      if (EVP_DecryptUpdate(ctx, plaintext_out.data(), &len, ciphertext,
                            ciphertext_len) != 1) {
        handleOpenSSLErrors();
        break;
      }
    } else {
      len = 0;
    }
    int plaintext_len = len;

    // set expected tag
    if (EVP_CIPHER_CTX_ctrl(ctx, EVP_CTRL_GCM_SET_TAG, tag_len, (void*)tag) !=
        1) {
      handleOpenSSLErrors();
      break;
    }

    int len2 = 0;
    if (EVP_DecryptFinal_ex(ctx, plaintext_out.data() + plaintext_len, &len2) !=
        1) {
      std::cerr << "AES-GCM: authentication failed (bad tag)" << std::endl;
      break;
    }
    plaintext_len += len2;
    plaintext_out.resize(plaintext_len);
    ok = true;
  } while (0);

  EVP_CIPHER_CTX_free(ctx);
  return ok;
}

}  // namespace ugv_net_bridge