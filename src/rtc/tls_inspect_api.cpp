#include "minirtc.h"
#include "signal_server_address.h"
#include "tls_context.h"
#include "direct_targets.h"

#include <asio/connect.hpp>
#include <asio/io_context.hpp>
#include <asio/ip/tcp.hpp>
#include <asio/post.hpp>
#include <asio/ssl/context.hpp>
#include <asio/ssl/stream.hpp>
#include <asio/steady_timer.hpp>
#include <asio/thread_pool.hpp>
#include <nlohmann/json.hpp>
#include <openssl/bn.h>
#include <openssl/err.h>
#include <openssl/pem.h>
#include <openssl/x509v3.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <memory>
#include <new>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

namespace minirtc {
namespace {

using Json = nlohmann::json;
using Tcp = asio::ip::tcp;

template <typename T, auto Destroy>
struct OpenSslDeleter {
  void operator()(T* value) const {
    if (value) Destroy(value);
  }
};

template <typename T, auto Destroy>
using OpenSslPtr = std::unique_ptr<T, OpenSslDeleter<T, Destroy>>;

struct OpenSslBufferDeleter {
  template <typename T>
  void operator()(T* value) const { OPENSSL_free(value); }
};

void FreeBorrowedCertificateStack(STACK_OF(X509)* certificates) {
  sk_X509_free(certificates);
}

Json EmptyInspection() {
  return {{"ok", false},
          {"host", ""},
          {"port", 0},
          {"trusted", false},
          {"trusted_by_system", false},
          {"trusted_by_custom_ca", false},
          {"can_trust", false},
          {"verify_error_code", "invalid_endpoint"},
          {"verify_error_detail", "Invalid TLS endpoint"},
          {"subject_cn", ""},
          {"subject", ""},
          {"issuer_cn", ""},
          {"issuer", ""},
          {"sha256_fingerprint", ""},
          {"serial_number", ""},
          {"not_before", ""},
          {"not_after", ""},
          {"is_expired", false},
          {"is_not_yet_valid", false},
          {"is_self_signed", false},
          {"hostname_matched", false},
          {"san_dns", Json::array()},
          {"san_ips", Json::array()},
          {"chain", Json::array()},
          {"trust_pem", ""}};
}

struct Endpoint {
  std::string host;
  int port;
};

std::optional<Endpoint> ParseEndpoint(const char* input, int fallback_port) {
  if (!input) return std::nullopt;
  auto parsed = ParseSignalServerAddress(input);
  if (!parsed) {
    // A bare IPv6 literal has no unambiguous port; bracket it for the shared
    // endpoint parser rather than interpreting any final hextet as a port.
    std::string_view address(input);
    const auto first = address.find_first_not_of(" \t\r\n");
    if (first == std::string_view::npos) return std::nullopt;
    address = address.substr(first, address.find_last_not_of(" \t\r\n") - first + 1);
    asio::error_code error;
    const auto ip = asio::ip::make_address(std::string(address), error);
    if (error || !ip.is_v6()) return std::nullopt;
    parsed = ParseSignalServerAddress("[" + ip.to_string() + "]");
    if (!parsed) return std::nullopt;
  }
  Endpoint endpoint{parsed->host, parsed->port.value_or(fallback_port)};
  if (endpoint.port < 1 || endpoint.port > 65535) return std::nullopt;
  const bool bracketed = endpoint.host.front() == '[';
  if (bracketed) endpoint.host = endpoint.host.substr(1, endpoint.host.size() - 2);
  asio::error_code error;
  const auto ip = asio::ip::make_address(endpoint.host, error);
  if (bracketed && (error || !ip.is_v6())) return std::nullopt;
  if (!error) {
    endpoint.host = ip.to_string();
  } else {
    for (char& c : endpoint.host) {
      if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
    }
    if (endpoint.host.back() == '.') endpoint.host.pop_back();
    if (endpoint.host.empty()) return std::nullopt;
  }
  return endpoint;
}

// getaddrinfo is not cancellable on every supported OS. Keep its Asio service
// outside individual probes so destroying a timed-out probe never joins an
// outstanding OS resolver call. Completions only post through a weak probe.
asio::thread_pool& ResolverPool() {
  static asio::thread_pool pool(1);
  return pool;
}

class CertificateProbe : public std::enable_shared_from_this<CertificateProbe> {
 public:
  CertificateProbe(const Endpoint& endpoint, bool bypass_tunnels)
      : bypass_tunnels_(bypass_tunnels),
        context_(asio::ssl::context::tls_client),
        stream_(io_, context_),
        resolver_(ResolverPool().get_executor()),
        deadline_(io_),
        host_(endpoint.host),
        service_(std::to_string(endpoint.port)) {
    // Inspection must obtain the certificate even when normal verification
    // would abort the handshake. Trust is evaluated in a separate store below.
    stream_.set_verify_mode(asio::ssl::verify_none);
  }

  bool Run(int timeout_ms) {
    if (!ConfigureTlsPeerName(stream_.native_handle(), host_)) {
      failure_code_ = "tls_handshake_failed";
      error_ = asio::error::invalid_argument;
      return false;
    }
    deadline_.expires_after(std::chrono::milliseconds(timeout_ms > 0 ? timeout_ms : 6000));
    deadline_.async_wait([this](const asio::error_code& error) {
      if (!error) Finish(asio::error::timed_out);
    });
    std::weak_ptr<CertificateProbe> weak = shared_from_this();
    resolver_.async_resolve(host_, service_,
        [weak](const asio::error_code& error, Tcp::resolver::results_type results) {
          if (const auto probe = weak.lock()) {
            asio::post(probe->io_, [weak, error, results = std::move(results)] {
              if (const auto current = weak.lock()) current->OnResolved(error, results);
            });
          }
        });
    io_.run();
    return complete_ && !error_;
  }

  SSL* ssl() { return stream_.native_handle(); }
  const char* failure_code() const { return failure_code_; }
  std::string failure_detail() const { return error_.message(); }

 private:
  void OnResolved(const asio::error_code& error,
                  const Tcp::resolver::results_type& results) {
    if (complete_) return;
    if (error) {
      Finish(error);
      return;
    }
    if (bypass_tunnels_) {
      direct_.emplace(results);
      ConnectDirect({});
    } else {
      asio::async_connect(stream_.next_layer(), results,
          [this](const asio::error_code& ec, const Tcp::endpoint&) { Connected(ec); });
    }
  }

  void ConnectDirect(asio::error_code error) {
    Tcp::endpoint endpoint;
    if (!direct_->OpenNext(stream_.next_layer(), endpoint, error)) return Finish(error);
    direct_->Connect(stream_.next_layer(), endpoint, [this](const asio::error_code& ec) {
      if (complete_) return;
      if (ec && direct_->HasNext()) return ConnectDirect(ec);
      Connected(ec);
    });
  }

  void Connected(const asio::error_code& error) {
    if (complete_) return;
    if (error) return Finish(error);
    failure_code_ = "tls_handshake_failed";
    stream_.async_handshake(asio::ssl::stream_base::client,
        [this](const asio::error_code& ec) { Finish(ec); });
  }

  void Finish(const asio::error_code& error) {
    if (complete_) return;
    complete_ = true;
    error_ = error;
    resolver_.cancel();
    asio::error_code ignored;
    deadline_.cancel(ignored);
    stream_.next_layer().cancel(ignored);
    if (error) stream_.next_layer().close(ignored);
    io_.stop();
  }

  bool bypass_tunnels_;
  std::optional<route::DirectTargets> direct_;
  asio::io_context io_;
  asio::ssl::context context_;
  asio::ssl::stream<Tcp::socket> stream_;
  Tcp::resolver resolver_;
  asio::steady_timer deadline_;
  std::string host_;
  std::string service_;
  asio::error_code error_;
  const char* failure_code_ = "connection_failed";
  bool complete_ = false;
};

std::string BioString(BIO* bio) {
  char* data = nullptr;
  const long size = BIO_get_mem_data(bio, &data);
  return size > 0 ? std::string(data, static_cast<size_t>(size)) : std::string();
}

std::string CommonName(X509_NAME* name) {
  const int index = X509_NAME_get_index_by_NID(name, NID_commonName, -1);
  if (index < 0) return {};
  ASN1_STRING* value = X509_NAME_ENTRY_get_data(X509_NAME_get_entry(name, index));
  unsigned char* raw = nullptr;
  const int size = ASN1_STRING_to_UTF8(&raw, value);
  std::unique_ptr<unsigned char, OpenSslBufferDeleter> utf8(raw);
  return size > 0 ? std::string(reinterpret_cast<const char*>(utf8.get()),
                               static_cast<size_t>(size)) : std::string();
}

std::string DistinguishedName(X509_NAME* name) {
  OpenSslPtr<BIO, BIO_free> bio(BIO_new(BIO_s_mem()));
  if (!bio) throw std::bad_alloc();
  if (X509_NAME_print_ex(bio.get(), name, 0, XN_FLAG_RFC2253) < 0) return {};
  return BioString(bio.get());
}

std::string Fingerprint(X509* certificate) {
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int size = 0;
  if (X509_digest(certificate, EVP_sha256(), digest, &size) != 1 || size == 0) return {};
  constexpr char hex[] = "0123456789ABCDEF";
  std::string result(static_cast<size_t>(size) * 3 - 1, ':');
  for (unsigned int i = 0; i < size; ++i) {
    result[static_cast<size_t>(i) * 3] = hex[digest[i] >> 4];
    result[static_cast<size_t>(i) * 3 + 1] = hex[digest[i] & 15];
  }
  return result;
}

std::string SerialNumber(X509* certificate) {
  OpenSslPtr<BIGNUM, BN_free> number(ASN1_INTEGER_to_BN(X509_get0_serialNumber(certificate), nullptr));
  if (!number) return {};
  std::unique_ptr<char, OpenSslBufferDeleter> hex(BN_bn2hex(number.get()));
  return hex ? std::string(hex.get()) : std::string();
}

std::string IsoTime(const ASN1_TIME* time) {
  std::tm utc{};
  if (ASN1_TIME_to_tm(time, &utc) != 1) return {};
  char text[32];
  const int size = std::snprintf(text, sizeof(text), "%04d-%02d-%02dT%02d:%02d:%02dZ",
      utc.tm_year + 1900, utc.tm_mon + 1, utc.tm_mday, utc.tm_hour, utc.tm_min, utc.tm_sec);
  return size > 0 && static_cast<size_t>(size) < sizeof(text)
             ? std::string(text, static_cast<size_t>(size)) : std::string();
}

void AddSubjectAlternativeNames(Json& result, X509* leaf) {
  OpenSslPtr<GENERAL_NAMES, GENERAL_NAMES_free> names(
      static_cast<GENERAL_NAMES*>(X509_get_ext_d2i(leaf, NID_subject_alt_name, nullptr, nullptr)));
  if (!names) return;
  for (int i = 0; i < sk_GENERAL_NAME_num(names.get()); ++i) {
    const GENERAL_NAME* name = sk_GENERAL_NAME_value(names.get(), i);
    if (name->type == GEN_DNS) {
      const ASN1_STRING* dns = name->d.dNSName;
      const int size = ASN1_STRING_length(dns);
      if (size > 0) {
        result["san_dns"].push_back(std::string(
            reinterpret_cast<const char*>(ASN1_STRING_get0_data(dns)), static_cast<size_t>(size)));
      }
    } else if (name->type == GEN_IPADD) {
      const unsigned char* bytes = ASN1_STRING_get0_data(name->d.iPAddress);
      const int size = ASN1_STRING_length(name->d.iPAddress);
      if (size == 4) {
        asio::ip::address_v4::bytes_type address;
        std::copy_n(bytes, address.size(), address.begin());
        result["san_ips"].push_back(asio::ip::address_v4(address).to_string());
      } else if (size == 16) {
        asio::ip::address_v6::bytes_type address;
        std::copy_n(bytes, address.size(), address.begin());
        result["san_ips"].push_back(asio::ip::address_v6(address).to_string());
      }
    }
  }
}

struct Verification {
  bool trusted = false;
  int error = X509_V_ERR_UNSPECIFIED;
};

Verification VerifyCertificate(SSL_CTX* context, X509* leaf,
                               STACK_OF(X509)* untrusted,
                               const std::string& hostname,
                               bool use_system_fallback) {
  OpenSslPtr<X509_STORE_CTX, X509_STORE_CTX_free> verify(X509_STORE_CTX_new());
  if (!verify) throw std::bad_alloc();
  if (X509_STORE_CTX_init(verify.get(), SSL_CTX_get_cert_store(context), leaf, untrusted) != 1 ||
      X509_STORE_CTX_set_purpose(verify.get(), X509_PURPOSE_SSL_SERVER) != 1 ||
      !SetTlsVerificationHostname(X509_STORE_CTX_get0_param(verify.get()), hostname)) {
    ERR_clear_error();
    return {};
  }
  Verification result;
  result.trusted = X509_verify_cert(verify.get()) == 1;
  result.error = X509_STORE_CTX_get_error(verify.get());
  if (!result.trusted && use_system_fallback &&
      VerifyTlsWithSystemTrust(verify.get(), hostname)) {
    result.trusted = true;
    result.error = X509_V_OK;
  }
  ERR_clear_error();
  return result;
}

const char* VerificationErrorCode(int error, bool hostname_matched,
                                 bool expired, bool not_yet_valid) {
  if (!hostname_matched) return "hostname_mismatch";
  if (expired || error == X509_V_ERR_CERT_HAS_EXPIRED) return "expired";
  if (not_yet_valid || error == X509_V_ERR_CERT_NOT_YET_VALID) return "not_yet_valid";
  switch (error) {
    case X509_V_ERR_DEPTH_ZERO_SELF_SIGNED_CERT:
    case X509_V_ERR_SELF_SIGNED_CERT_IN_CHAIN:
      return "self_signed";
    case X509_V_ERR_UNABLE_TO_GET_ISSUER_CERT_LOCALLY:
    case X509_V_ERR_UNABLE_TO_GET_ISSUER_CERT:
    case X509_V_ERR_UNABLE_TO_VERIFY_LEAF_SIGNATURE:
      return "untrusted_ca";
    default:
      return "verify_failed";
  }
}

void InspectCertificate(Json& result, const char* host_or_url, int port,
                        const char* custom_ca_path, int timeout_ms, bool bypass_tunnels) {
  const auto endpoint = ParseEndpoint(host_or_url, port);
  if (!endpoint) return;
  result["host"] = endpoint->host;
  result["port"] = endpoint->port;
  result["verify_error_code"] = "connection_failed";
  auto probe = std::make_shared<CertificateProbe>(*endpoint, bypass_tunnels);
  const bool handshake_completed = probe->Run(timeout_ms);
  OpenSslPtr<X509, X509_free> leaf(SSL_get1_peer_certificate(probe->ssl()));
  if (!leaf) {
    result["verify_error_code"] = handshake_completed ? "tls_handshake_failed" : probe->failure_code();
    result["verify_error_detail"] = handshake_completed
        ? "TLS peer did not present a certificate" : probe->failure_detail();
    return;
  }
  result["ok"] = true;
  result["verify_error_code"] = "verify_failed";
  const bool hostname_matched = TlsCertificateMatchesHostname(leaf.get(), endpoint->host);
  const bool expired = X509_cmp_current_time(X509_get0_notAfter(leaf.get())) < 0;
  const bool not_yet_valid = X509_cmp_current_time(X509_get0_notBefore(leaf.get())) > 0;
  result["hostname_matched"] = hostname_matched;
  result["is_expired"] = expired;
  result["is_not_yet_valid"] = not_yet_valid;
  result["is_self_signed"] = X509_check_issued(leaf.get(), leaf.get()) == X509_V_OK;
  result["subject_cn"] = CommonName(X509_get_subject_name(leaf.get()));
  result["subject"] = DistinguishedName(X509_get_subject_name(leaf.get()));
  result["issuer_cn"] = CommonName(X509_get_issuer_name(leaf.get()));
  result["issuer"] = DistinguishedName(X509_get_issuer_name(leaf.get()));
  result["sha256_fingerprint"] = Fingerprint(leaf.get());
  result["serial_number"] = SerialNumber(leaf.get());
  result["not_before"] = IsoTime(X509_get0_notBefore(leaf.get()));
  result["not_after"] = IsoTime(X509_get0_notAfter(leaf.get()));
  AddSubjectAlternativeNames(result, leaf.get());

  std::vector<X509*> certificates{leaf.get()};
  STACK_OF(X509)* presented = SSL_get_peer_cert_chain(probe->ssl());
  const int count = presented ? sk_X509_num(presented) : 0;
  for (int i = 0; i < count; ++i) {
    X509* certificate = sk_X509_value(presented, i);
    if (std::none_of(certificates.begin(), certificates.end(),
                    [certificate](X509* existing) { return X509_cmp(existing, certificate) == 0; })) {
      certificates.push_back(certificate);
    }
  }
  OpenSslPtr<STACK_OF(X509), FreeBorrowedCertificateStack> untrusted(sk_X509_new_null());
  OpenSslPtr<BIO, BIO_free> pem(BIO_new(BIO_s_mem()));
  if (!untrusted || !pem) throw std::bad_alloc();
  bool pem_complete = true;
  for (X509* certificate : certificates) {
    if (certificate != leaf.get() && sk_X509_push(untrusted.get(), certificate) == 0) {
      throw std::bad_alloc();
    }
    result["chain"].push_back({
        {"subject_cn", CommonName(X509_get_subject_name(certificate))},
        {"issuer_cn", CommonName(X509_get_issuer_name(certificate))},
        {"sha256_fingerprint", Fingerprint(certificate)},
        {"is_ca", X509_check_ca(certificate) > 0},
        {"not_before", IsoTime(X509_get0_notBefore(certificate))},
        {"not_after", IsoTime(X509_get0_notAfter(certificate))}});
    if (PEM_write_bio_X509(pem.get(), certificate) != 1) pem_complete = false;
  }
  std::string trust_pem = pem_complete ? BioString(pem.get()) : std::string();
  result["trust_pem"] = std::move(trust_pem);

  OpenSslPtr<SSL_CTX, SSL_CTX_free> trust_context(SSL_CTX_new(TLS_client_method()));
  if (!trust_context) throw std::bad_alloc();
  LoadTlsSystemRootCertificates(trust_context.get());
  const Verification system = VerifyCertificate(trust_context.get(), leaf.get(),
                                                untrusted.get(), endpoint->host, true);
  const bool identity_valid = hostname_matched && !expired && !not_yet_valid;
  const bool trusted_by_system = system.trusted && identity_valid;
  Verification combined = system;
  if (!trusted_by_system && custom_ca_path && *custom_ca_path &&
      LoadTlsCustomCaCertificates(trust_context.get(), custom_ca_path)) {
    combined = VerifyCertificate(trust_context.get(), leaf.get(), untrusted.get(), endpoint->host, false);
  }
  const bool trusted = combined.trusted && identity_valid;
  result["trusted"] = trusted;
  result["trusted_by_system"] = trusted_by_system;
  result["trusted_by_custom_ca"] = !trusted_by_system && trusted;
  result["can_trust"] = !trusted && identity_valid && !result["trust_pem"].get_ref<const std::string&>().empty();
  if (trusted) {
    result["verify_error_code"] = "ok";
    result["verify_error_detail"] = "Certificate verified";
  } else {
    result["verify_error_code"] = VerificationErrorCode(combined.error, hostname_matched, expired, not_yet_valid);
    int detail_error = combined.error;
    if (!hostname_matched) detail_error = X509_V_ERR_HOSTNAME_MISMATCH;
    else if (expired) detail_error = X509_V_ERR_CERT_HAS_EXPIRED;
    else if (not_yet_valid) detail_error = X509_V_ERR_CERT_NOT_YET_VALID;
    result["verify_error_detail"] = X509_verify_cert_error_string(detail_error);
  }
}

char* CopyJson(const Json& result) {
  // Malformed UTF-8 in an untrusted certificate must not invalidate the JSON
  // envelope or escape this C API as a serialization exception.
  const std::string text = result.dump(-1, ' ', false, Json::error_handler_t::replace);
  char* output = static_cast<char*>(std::malloc(text.size() + 1));
  if (output) std::memcpy(output, text.c_str(), text.size() + 1);
  return output;
}

}  // namespace
}  // namespace minirtc

void MiniRtcFreeString(char* str) { std::free(str); }

int MiniRtcConfigureTlsContext(void* openssl_ssl_ctx, const char* custom_ca_cert_path) {
  try {
    return minirtc::ConfigureTlsContext(static_cast<SSL_CTX*>(openssl_ssl_ctx),
        custom_ca_cert_path ? custom_ca_cert_path : "") ? 0 : -1;
  } catch (...) {
    return -1;
  }
}

char* MiniRtcInspectServerCertificate(const char* host_or_url, int port,
                                      const char* custom_ca_cert_path, int timeout_ms) {
  return MiniRtcInspectServerCertificateWithRoute(host_or_url, port,
      custom_ca_cert_path, timeout_ms, false);
}

char* MiniRtcInspectServerCertificateWithRoute(const char* host_or_url, int port,
    const char* custom_ca_cert_path, int timeout_ms, bool bypass_tunnels) {
  try {
    auto result = minirtc::EmptyInspection();
    try {
      minirtc::InspectCertificate(result, host_or_url, port, custom_ca_cert_path,
                                   timeout_ms, bypass_tunnels);
    } catch (const std::bad_alloc&) {
      throw;
    } catch (const std::exception&) {
      if (result["verify_error_code"] == "invalid_endpoint") {
        result["verify_error_code"] = "verify_failed";
      }
      result["verify_error_detail"] = "Certificate inspection failed";
    } catch (...) {
      result["verify_error_code"] = "verify_failed";
      result["verify_error_detail"] = "Certificate inspection failed";
    }
    return minirtc::CopyJson(result);
  } catch (const std::bad_alloc&) {
    return nullptr;
  } catch (...) {
    // Even a serialization/runtime failure must not cross the C ABI or return
    // NULL for anything other than an allocation failure.
    constexpr char failure[] =
        "{\"ok\":false,\"host\":\"\",\"port\":0,\"trusted\":false,"
        "\"trusted_by_system\":false,\"trusted_by_custom_ca\":false,\"can_trust\":false,"
        "\"verify_error_code\":\"verify_failed\",\"verify_error_detail\":\"Certificate inspection failed\","
        "\"subject_cn\":\"\",\"subject\":\"\",\"issuer_cn\":\"\",\"issuer\":\"\","
        "\"sha256_fingerprint\":\"\",\"serial_number\":\"\",\"not_before\":\"\",\"not_after\":\"\","
        "\"is_expired\":false,\"is_not_yet_valid\":false,\"is_self_signed\":false,"
        "\"hostname_matched\":false,\"san_dns\":[],\"san_ips\":[],\"chain\":[],\"trust_pem\":\"\"}";
    char* output = static_cast<char*>(std::malloc(sizeof(failure)));
    if (output) std::memcpy(output, failure, sizeof(failure));
    return output;
  }
}
