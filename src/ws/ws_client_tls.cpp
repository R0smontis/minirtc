#include "ws_client.h"
#include "../rtc/tls_context.h"

// Shared platform trust loading for signaling, HTTPS and certificate inspection.

#include <openssl/err.h>
#include <openssl/x509.h>
#include <openssl/x509v3.h>
#include <openssl/bio.h>
#include <openssl/pem.h>

#ifdef _WIN32
#include <windows.h>
#include <wincrypt.h>
#endif

#ifdef __APPLE__
#include <CoreFoundation/CoreFoundation.h>
#include <Security/Security.h>
#include <TargetConditionals.h>
#endif

#include <asio/ip/address.hpp>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <string>

#include "log.h"

namespace minirtc {
namespace {
constexpr unsigned int kTlsHostnameFlags =
    X509_CHECK_FLAG_NEVER_CHECK_SUBJECT | X509_CHECK_FLAG_NO_PARTIAL_WILDCARDS;

#ifdef _WIN32
struct WindowsRootStoreLocation {
  DWORD flag;
  const char* name;
};

bool ShouldImportWindowsCertificateAsRoot(X509* x509,
                                          bool require_self_signed_ca) {
  if (!require_self_signed_ca) {
    return true;
  }

  return X509_check_issued(x509, x509) == X509_V_OK &&
         X509_check_ca(x509) > 0;
}

int LoadWindowsCertificateStore(X509_STORE* store, DWORD location_flag,
                                const wchar_t* store_name,
                                const char* location_name,
                                bool require_self_signed_ca) {
  HCERTSTORE sys_store =
      CertOpenStore(CERT_STORE_PROV_SYSTEM_W, 0, 0,
                    location_flag | CERT_STORE_READONLY_FLAG, store_name);
  if (!sys_store) {
    LOG_WARN("Failed to open Windows {} certificate store", location_name);
    return 0;
  }

  int imported_count = 0;
  PCCERT_CONTEXT cert_ctx = nullptr;
  while ((cert_ctx = CertEnumCertificatesInStore(sys_store, cert_ctx)) !=
         nullptr) {
    const unsigned char* cert_data = cert_ctx->pbCertEncoded;
    X509* x509 = d2i_X509(
        nullptr, &cert_data, static_cast<long>(cert_ctx->cbCertEncoded));
    if (!x509) {
      ERR_clear_error();
      continue;
    }

    if (!ShouldImportWindowsCertificateAsRoot(x509,
                                              require_self_signed_ca)) {
      X509_free(x509);
      continue;
    }

    if (X509_STORE_add_cert(store, x509) == 1) {
      ++imported_count;
    } else {
      ERR_clear_error();
    }
    X509_free(x509);
  }

  CertCloseStore(sys_store, 0);
  LOG_DEBUG("Loaded {} Windows certificates from {}", imported_count,
           location_name);
  return imported_count;
}

bool LoadWindowsRootCertificates(SSL_CTX* ssl_ctx) {
  if (!ssl_ctx) {
    return false;
  }

  X509_STORE* store = SSL_CTX_get_cert_store(ssl_ctx);
  if (!store) {
    LOG_WARN("Failed to get OpenSSL X509_STORE for Windows certificates");
    return false;
  }

  const WindowsRootStoreLocation locations[] = {
      {CERT_SYSTEM_STORE_CURRENT_USER, "CurrentUser"},
      {CERT_SYSTEM_STORE_LOCAL_MACHINE, "LocalMachine"},
      {CERT_SYSTEM_STORE_CURRENT_USER_GROUP_POLICY,
       "CurrentUserGroupPolicy"},
      {CERT_SYSTEM_STORE_LOCAL_MACHINE_GROUP_POLICY,
       "LocalMachineGroupPolicy"},
      {CERT_SYSTEM_STORE_LOCAL_MACHINE_ENTERPRISE,
       "LocalMachineEnterprise"},
  };

  int total_count = 0;
  for (const auto& location : locations) {
    total_count += LoadWindowsCertificateStore(store, location.flag, L"ROOT",
                                               location.name, false);
  }

  const WindowsRootStoreLocation compatibility_locations[] = {
      {CERT_SYSTEM_STORE_CURRENT_USER, "CurrentUserIntermediate"},
      {CERT_SYSTEM_STORE_LOCAL_MACHINE, "LocalMachineIntermediate"},
  };

  for (const auto& location : compatibility_locations) {
    total_count += LoadWindowsCertificateStore(store, location.flag, L"CA",
                                               location.name, true);
  }

  return total_count > 0;
}
#endif

#ifdef __APPLE__
#if TARGET_OS_IPHONE
bool AddX509ToCertificateArray(CFMutableArrayRef certificates, X509* x509) {
  if (!certificates || !x509) {
    return false;
  }

  unsigned char* der = nullptr;
  const int der_size = i2d_X509(x509, &der);
  if (der_size <= 0) {
    OPENSSL_free(der);
    ERR_clear_error();
    return false;
  }

  CFDataRef data = CFDataCreate(kCFAllocatorDefault, der, der_size);
  OPENSSL_free(der);
  if (!data) {
    return false;
  }
  SecCertificateRef certificate =
      SecCertificateCreateWithData(kCFAllocatorDefault, data);
  CFRelease(data);
  if (!certificate) {
    return false;
  }

  CFArrayAppendValue(certificates, certificate);
  CFRelease(certificate);
  return true;
}

bool VerifyWithAppleSystemTrust(X509_STORE_CTX* store_ctx,
                                const std::string& hostname) {
  if (!store_ctx || hostname.empty()) {
    return false;
  }

  CFMutableArrayRef certificates = CFArrayCreateMutable(
      kCFAllocatorDefault, 0, &kCFTypeArrayCallBacks);
  if (!certificates) {
    return false;
  }

  X509* leaf = X509_STORE_CTX_get0_cert(store_ctx);
  if (!AddX509ToCertificateArray(certificates, leaf)) {
    CFRelease(certificates);
    return false;
  }
  STACK_OF(X509)* untrusted = X509_STORE_CTX_get0_untrusted(store_ctx);
  const int untrusted_count = untrusted ? sk_X509_num(untrusted) : 0;
  for (int index = 0; index < untrusted_count; ++index) {
    X509* certificate = sk_X509_value(untrusted, index);
    if (X509_cmp(certificate, leaf) != 0) {
      if (!AddX509ToCertificateArray(certificates, certificate)) {
        CFRelease(certificates);
        return false;
      }
    }
  }

  bool trusted = false;
  CFStringRef host = CFStringCreateWithCString(
      kCFAllocatorDefault, hostname.c_str(), kCFStringEncodingUTF8);
  SecPolicyRef policy = host ? SecPolicyCreateSSL(true, host) : nullptr;
  SecTrustRef trust = nullptr;
  if (policy &&
      SecTrustCreateWithCertificates(certificates, policy, &trust) ==
          errSecSuccess &&
      trust) {
    // The probe has already obtained the presented chain. Do not let SecTrust
    // start unbounded AIA/OCSP network requests outside the probe deadline.
    SecTrustSetNetworkFetchAllowed(trust, false);
    CFErrorRef error = nullptr;
    trusted = SecTrustEvaluateWithError(trust, &error);
    if (!trusted && error) {
      LOG_ERROR("Apple system trust evaluation failed: code={}",
                CFErrorGetCode(error));
      CFStringRef description = CFErrorCopyDescription(error);
      char buffer[512] = {};
      if (description && CFStringGetCString(description, buffer,
                                            sizeof(buffer),
                                            kCFStringEncodingUTF8)) {
        LOG_DEBUG("Apple system trust evaluation details: {}", buffer);
      }
      if (description) {
        CFRelease(description);
      }
      CFRelease(error);
    }
  }

  if (trust) {
    CFRelease(trust);
  }
  if (policy) {
    CFRelease(policy);
  }
  if (host) {
    CFRelease(host);
  }
  CFRelease(certificates);
  return trusted;
}
#else
int AddMacCertificateToOpenSslStore(X509_STORE* store, SecCertificateRef cert) {
  if (!store || !cert) {
    return 0;
  }

  CFDataRef cert_data = SecCertificateCopyData(cert);
  if (!cert_data) {
    return 0;
  }

  int imported_count = 0;
  const unsigned char* data =
      reinterpret_cast<const unsigned char*>(CFDataGetBytePtr(cert_data));
  long data_len = static_cast<long>(CFDataGetLength(cert_data));
  if (data && data_len > 0) {
    const unsigned char* cursor = data;
    X509* x509 = d2i_X509(nullptr, &cursor, data_len);
    if (x509) {
      if (X509_STORE_add_cert(store, x509) == 1) {
        imported_count = 1;
      } else {
        ERR_clear_error();
      }
      X509_free(x509);
    } else {
      ERR_clear_error();
    }
  }

  CFRelease(cert_data);
  return imported_count;
}

bool MacTrustSettingsAllowRoot(SecCertificateRef cert,
                               SecTrustSettingsDomain domain) {
  CFArrayRef trust_settings = nullptr;
  OSStatus status =
      SecTrustSettingsCopyTrustSettings(cert, domain, &trust_settings);
  if (status != errSecSuccess || trust_settings == nullptr) {
    return false;
  }

  bool allow_root = false;
  CFIndex settings_count = CFArrayGetCount(trust_settings);
  if (settings_count == 0) {
    allow_root = true;
  }

  for (CFIndex i = 0; i < settings_count; ++i) {
    CFTypeRef setting = CFArrayGetValueAtIndex(trust_settings, i);
    if (!setting || CFGetTypeID(setting) != CFDictionaryGetTypeID()) {
      continue;
    }

    auto setting_dict =
        reinterpret_cast<CFDictionaryRef>(const_cast<void*>(setting));
    SecTrustSettingsResult result = kSecTrustSettingsResultTrustRoot;
    CFTypeRef result_value =
        CFDictionaryGetValue(setting_dict, kSecTrustSettingsResult);
    if (result_value) {
      if (CFGetTypeID(result_value) != CFNumberGetTypeID()) {
        continue;
      }

      SInt32 raw_result = kSecTrustSettingsResultInvalid;
      if (!CFNumberGetValue(reinterpret_cast<CFNumberRef>(
                                const_cast<void*>(result_value)),
                            kCFNumberSInt32Type, &raw_result)) {
        continue;
      }
      result = static_cast<SecTrustSettingsResult>(raw_result);
    }

    if (result == kSecTrustSettingsResultTrustRoot ||
        result == kSecTrustSettingsResultTrustAsRoot) {
      allow_root = true;
      break;
    }
  }

  CFRelease(trust_settings);
  return allow_root;
}

int LoadMacCertificatesFromArray(X509_STORE* store, CFArrayRef certs) {
  if (!store || !certs) {
    return 0;
  }

  int imported_count = 0;
  CFIndex cert_count = CFArrayGetCount(certs);
  for (CFIndex i = 0; i < cert_count; ++i) {
    auto cert = reinterpret_cast<SecCertificateRef>(
        const_cast<void*>(CFArrayGetValueAtIndex(certs, i)));
    imported_count += AddMacCertificateToOpenSslStore(store, cert);
  }
  return imported_count;
}

int LoadMacAnchorCertificates(X509_STORE* store) {
  CFArrayRef certs = nullptr;
  OSStatus status = SecTrustCopyAnchorCertificates(&certs);
  if (status != errSecSuccess || certs == nullptr) {
    LOG_WARN("SecTrustCopyAnchorCertificates failed: {}",
             static_cast<int>(status));
    return 0;
  }

  int imported_count = LoadMacCertificatesFromArray(store, certs);
  CFRelease(certs);

  LOG_DEBUG("Loaded {} anchor certificates from macOS default anchors",
           imported_count);
  return imported_count;
}

int LoadMacTrustSettingsCertificates(X509_STORE* store,
                                     SecTrustSettingsDomain domain,
                                     const char* domain_name) {
  CFArrayRef certs = nullptr;
  OSStatus status = SecTrustSettingsCopyCertificates(domain, &certs);
  if (status != errSecSuccess || certs == nullptr) {
    if (status != errSecNoTrustSettings) {
      LOG_WARN("SecTrustSettingsCopyCertificates({}) failed: {}", domain_name,
               static_cast<int>(status));
    }
    return 0;
  }

  int imported_count = 0;
  CFIndex cert_count = CFArrayGetCount(certs);
  for (CFIndex i = 0; i < cert_count; ++i) {
    auto cert = reinterpret_cast<SecCertificateRef>(
        const_cast<void*>(CFArrayGetValueAtIndex(certs, i)));
    if (MacTrustSettingsAllowRoot(cert, domain)) {
      imported_count += AddMacCertificateToOpenSslStore(store, cert);
    }
  }

  CFRelease(certs);
  LOG_DEBUG("Loaded {} trusted root certificates from macOS {} trust settings",
           imported_count, domain_name);
  return imported_count;
}

bool LoadMacSystemAnchorCertificates(SSL_CTX* ssl_ctx) {
  if (!ssl_ctx) {
    return false;
  }

  X509_STORE* store = SSL_CTX_get_cert_store(ssl_ctx);
  if (!store) {
    LOG_WARN("Failed to get OpenSSL X509_STORE for macOS system certificates");
    return false;
  }

  int total_count = LoadMacAnchorCertificates(store);
  total_count += LoadMacTrustSettingsCertificates(
      store, kSecTrustSettingsDomainAdmin, "Admin");
  total_count += LoadMacTrustSettingsCertificates(
      store, kSecTrustSettingsDomainUser, "User");

  LOG_DEBUG("Loaded {} certificates from macOS trust stores", total_count);
  return total_count > 0;
}
#endif
#endif

}  // namespace

bool LoadTlsSystemRootCertificates(SSL_CTX* ssl_ctx) {
  if (!ssl_ctx) {
    LOG_WARN("Unable to load system certificates: no SSL context");
    return false;
  }

#if defined(__OHOS__)
  // Certificate Manager supplies device roots, never a build-host CA path.
  const char* directory = std::getenv("SSL_CERT_DIR");
  if (!directory || !*directory ||
      SSL_CTX_load_verify_locations(ssl_ctx, nullptr, directory) != 1) {
    ERR_clear_error();
    LOG_WARN("Unable to load HarmonyOS system trust store");
    return false;
  }
  return true;
#elif defined(__ANDROID__)
  // AT_SECURE makes OpenSSL ignore SSL_CERT_FILE through ossl_safe_getenv.
  // Explicitly load the app-owned TrustManager export supplied by JNI.
  const char* bundle = std::getenv("SSL_CERT_FILE");
  if (!bundle || !*bundle ||
      SSL_CTX_load_verify_locations(ssl_ctx, bundle, nullptr) != 1) {
    ERR_clear_error();
    LOG_WARN("Unable to load Android system trust bundle");
    return false;
  }
  return true;
#elif defined(__APPLE__) && TARGET_OS_IPHONE
  // iOS cannot enumerate system anchors. Verification falls back to SecTrust.
  return true;
#else
  bool loaded = false;
#ifdef _WIN32
  loaded = LoadWindowsRootCertificates(ssl_ctx);
#elif defined(__APPLE__)
  loaded = LoadMacSystemAnchorCertificates(ssl_ctx);
#endif
  if (SSL_CTX_set_default_verify_paths(ssl_ctx) == 1) {
    loaded = true;
  } else {
    LOG_WARN("Failed to load system CA certificates from default verify paths");
    ERR_clear_error();
  }

#if defined(__linux__)
  const char* ca_bundle_paths[] = {
      "/etc/ssl/certs/ca-certificates.crt",  // Debian/Ubuntu
      "/etc/pki/tls/certs/ca-bundle.crt",    // RHEL/CentOS/Fedora
      "/etc/ssl/ca-bundle.pem",             // openSUSE/SLES
      "/etc/pki/ca-trust/extracted/pem/tls-ca-bundle.pem",
      "/etc/ssl/cert.pem"  // Arch, Alpine, etc.
  };
  for (const char* path : ca_bundle_paths) {
    if (SSL_CTX_load_verify_locations(ssl_ctx, path, nullptr) == 1) {
      LOG_DEBUG("Loaded Linux system CA bundle from {}", path);
      loaded = true;
      break;
    }
    ERR_clear_error();
  }
#endif
  if (!loaded) LOG_WARN("Unable to load system TLS trust anchors");
  return loaded;
#endif
}

bool LoadTlsCustomCaCertificates(SSL_CTX* ssl_ctx, const std::string& path) {
  if (!ssl_ctx || path.empty()) {
    return false;
  }
  X509_STORE* store = SSL_CTX_get_cert_store(ssl_ctx);
  if (!store) {
    LOG_WARN("Unable to access X509_STORE for custom signaling CA: {}", path);
    return false;
  }

  std::filesystem::path fs_path;
#ifdef _WIN32
  const int wide_len = MultiByteToWideChar(
      CP_UTF8, 0, path.data(), static_cast<int>(path.size()), nullptr, 0);
  if (wide_len <= 0) {
    LOG_WARN("Invalid UTF-8 path for custom signaling CA");
    return false;
  }
  std::wstring wide(static_cast<size_t>(wide_len), L'\0');
  MultiByteToWideChar(CP_UTF8, 0, path.data(), static_cast<int>(path.size()),
                      wide.data(), wide_len);
  fs_path = std::filesystem::path(wide);
#else
  fs_path = std::filesystem::path(path);
#endif

  std::ifstream input(fs_path, std::ios::binary);
  if (!input.is_open()) {
    LOG_WARN("Failed to open custom signaling CA file: {}", path);
    return false;
  }
  std::string pem((std::istreambuf_iterator<char>(input)),
                  std::istreambuf_iterator<char>());
  if (pem.empty() ||
      pem.size() > static_cast<size_t>(std::numeric_limits<int>::max())) {
    LOG_WARN("Custom signaling CA file has an invalid size: {}", path);
    return false;
  }

  BIO* bio = BIO_new_mem_buf(pem.data(), static_cast<int>(pem.size()));
  if (!bio) {
    LOG_WARN("Failed to allocate BIO for custom signaling CA: {}", path);
    return false;
  }

  int loaded = 0;
  while (X509* cert = PEM_read_bio_X509_AUX(bio, nullptr, nullptr, nullptr)) {
    if (X509_STORE_add_cert(store, cert) == 1) {
      ++loaded;
    } else {
      const unsigned long err = ERR_peek_last_error();
      if (ERR_GET_REASON(err) == X509_R_CERT_ALREADY_IN_HASH_TABLE) {
        ++loaded;
      }
      ERR_clear_error();
    }
    X509_free(cert);
  }
  ERR_clear_error();
  BIO_free(bio);

  if (loaded == 0) {
    LOG_WARN("No valid PEM certificates found in custom signaling CA: {}", path);
    return false;
  }
  // OpenSSL 3 requires PARTIAL_CHAIN to terminate verification at an explicitly
  // trusted leaf or intermediate rather than only at a self-signed root.
  if (X509_STORE_set_flags(store, X509_V_FLAG_PARTIAL_CHAIN) != 1) {
    ERR_clear_error();
    return false;
  }
  LOG_INFO("Loaded {} custom signaling CA certificate(s) from {}", loaded, path);
  return true;
}

bool ConfigureTlsContext(SSL_CTX* ssl_ctx, const std::string& custom_ca_path) {
  if (!ssl_ctx) return false;
  SSL_CTX_set_options(ssl_ctx, SSL_OP_NO_SSLv2 | SSL_OP_NO_SSLv3 |
                                  SSL_OP_NO_COMPRESSION);
  SSL_CTX_set_verify(ssl_ctx, SSL_VERIFY_PEER,
#if defined(__APPLE__) && TARGET_OS_IPHONE
      [](int preverified, X509_STORE_CTX* store_ctx) -> int {
        if (preverified) return 1;
        try {
          X509_VERIFY_PARAM* param = X509_STORE_CTX_get0_param(store_ctx);
          const char* hostname = X509_VERIFY_PARAM_get0_host(param, 0);
          const auto free_ip = [](char* ip) { OPENSSL_free(ip); };
          std::unique_ptr<char, decltype(free_ip)> ip(
              hostname ? nullptr : X509_VERIFY_PARAM_get1_ip_asc(param), free_ip);
          if (!hostname) hostname = ip.get();
          if (!hostname) {
            SSL* ssl = static_cast<SSL*>(X509_STORE_CTX_get_ex_data(
                store_ctx, SSL_get_ex_data_X509_STORE_CTX_idx()));
            if (ssl) hostname = SSL_get_servername(ssl, TLSEXT_NAMETYPE_host_name);
          }
          if (hostname && VerifyTlsWithSystemTrust(store_ctx, hostname)) {
            X509_STORE_CTX_set_error(store_ctx, X509_V_OK);
            return 1;
          }
        } catch (...) {
          // OpenSSL callbacks must not propagate C++ exceptions.
        }
        return 0;
      }
#else
      nullptr
#endif
  );
  const bool system_loaded = LoadTlsSystemRootCertificates(ssl_ctx);
  if (!custom_ca_path.empty()) {
    return LoadTlsCustomCaCertificates(ssl_ctx, custom_ca_path);
  }
  return system_loaded;
}

bool SetTlsVerificationHostname(X509_VERIFY_PARAM* param,
                                const std::string& hostname) {
  if (!param || hostname.empty()) return false;
  X509_VERIFY_PARAM_set_hostflags(param, kTlsHostnameFlags);
  asio::error_code error;
  asio::ip::make_address(hostname, error);
  return (error ? X509_VERIFY_PARAM_set1_host(param, hostname.c_str(),
                                             hostname.size())
                : X509_VERIFY_PARAM_set1_ip_asc(param, hostname.c_str())) == 1;
}

bool ConfigureTlsPeerName(SSL* ssl, const std::string& hostname) {
  if (!ssl || !SetTlsVerificationHostname(SSL_get0_param(ssl), hostname)) {
    return false;
  }
  asio::error_code error;
  asio::ip::make_address(hostname, error);
  // Passing nullptr removes SNI set by WebSocket++ for numeric addresses.
  const char* sni = error ? hostname.c_str() : nullptr;
  return SSL_set_tlsext_host_name(ssl, sni) == 1;
}

bool TlsCertificateMatchesHostname(X509* certificate,
                                   const std::string& hostname) {
  if (!certificate || hostname.empty()) return false;
  asio::error_code error;
  asio::ip::make_address(hostname, error);
  return (error ? X509_check_host(certificate, hostname.c_str(),
                                  hostname.size(), kTlsHostnameFlags, nullptr)
                : X509_check_ip_asc(certificate, hostname.c_str(), 0)) == 1;
}

bool VerifyTlsWithSystemTrust(X509_STORE_CTX* store_ctx,
                              const std::string& hostname) {
#if defined(__APPLE__) && TARGET_OS_IPHONE
  // SecTrust must not reintroduce Common Name fallback or partial wildcards
  // after OpenSSL rejected the endpoint's DNS/IP subject alternative names.
  return store_ctx &&
         TlsCertificateMatchesHostname(X509_STORE_CTX_get0_cert(store_ctx),
                                      hostname) &&
         VerifyWithAppleSystemTrust(store_ctx, hostname);
#else
  (void)store_ctx;
  (void)hostname;
  return false;
#endif
}

void WsClient::LogTlsVerificationError(X509_STORE_CTX* store_ctx) {
  if (!store_ctx) {
    LOG_ERROR("TLS certificate verify failed: no certificate store context");
    return;
  }

  const int error = X509_STORE_CTX_get_error(store_ctx);
  const char* message = X509_verify_cert_error_string(error);
  LOG_ERROR("TLS certificate verify failed: {} (err={}, depth={})",
            message ? message : "unknown", error,
            X509_STORE_CTX_get_error_depth(store_ctx));
}

}  // namespace minirtc
