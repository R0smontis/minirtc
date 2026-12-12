#ifndef MINIRTC_TLS_CONTEXT_H_
#define MINIRTC_TLS_CONTEXT_H_

#include <openssl/ssl.h>

#include <string>

namespace minirtc {

bool LoadTlsSystemRootCertificates(SSL_CTX* ssl_ctx);
bool LoadTlsCustomCaCertificates(SSL_CTX* ssl_ctx, const std::string& path);
bool ConfigureTlsContext(SSL_CTX* ssl_ctx, const std::string& custom_ca_path);

// All hostnames passed to these helpers are unbracketed, including IPv6.
bool SetTlsVerificationHostname(X509_VERIFY_PARAM* param,
                                const std::string& hostname);
bool ConfigureTlsPeerName(SSL* ssl, const std::string& hostname);
bool TlsCertificateMatchesHostname(X509* certificate,
                                   const std::string& hostname);
bool VerifyTlsWithSystemTrust(X509_STORE_CTX* store_ctx,
                              const std::string& hostname);

}  // namespace minirtc

#endif
