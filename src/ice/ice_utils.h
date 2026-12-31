/*
 * @Author: DI JUNKUN
 * @Date: 2026-09-07
 * Copyright (c) 2026 by DI JUNKUN, All Rights Reserved.
 */

#ifndef _ICE_UTILS_H_
#define _ICE_UTILS_H_

#include <algorithm>
#include <cctype>
#include <cstdint>
#include <optional>
#include <sstream>
#include <string>
#include <string_view>
#include <vector>

#include "punch_config.h"

namespace minirtc {

inline constexpr char kPathQualityAttribute[] = "a=x-minirtc-path-quality:1";
inline constexpr char kRelayUpgradeAttribute[] = "a=x-minirtc-relay-upgrade:1";
inline constexpr char kRelayRenewalAttribute[] = "a=x-minirtc-relay-renewal:1";
inline constexpr char kForcedRelayAttribute[] = "a=x-minirtc-force-relay:1";
// A validated local pair wins immediately. Do not hold TURN for Internet ICE.
inline constexpr uint32_t kDirectPreferenceMs = 1;
inline constexpr char kFastRenewalAttribute[] = "a=x-minirtc-fast-renewal:1";
inline constexpr int64_t kFastRenewalBackoffMs = 1000;
inline constexpr uint32_t kFastRenewalWindowMs = 12000;
inline constexpr char kEarlyRenewalAttribute[] =
    "a=x-minirtc-udp-punch-early-renewal:1";
inline constexpr uint32_t kEarlyRenewalWindowMs = 8400;
inline constexpr int64_t kEarlyRenewalBackoffMs = 400;
inline constexpr int64_t kRelayRenewalBackoffMs = 5000;
inline constexpr int64_t kRelayRenewalWindowMs = 20000;

inline constexpr char kP2pEnhancementAttribute[] =
    "a=x-minirtc-p2p-enhancement:1";
// Advertise rfc5764 support; legacy or an absent attribute uses the old layout.
inline constexpr char kSrtpKeyLayoutAttribute[] =
    "a=x-minirtc-srtp-key-layout:rfc5764";
// Older peers advertise SRTP for video only. Audio/data (including KCP ACKs)
// require this separate capability in both the offer and the answer.
inline constexpr char kAudioDataSrtpAttribute[] =
    "a=x-minirtc-audio-data-srtp:1";
inline constexpr char kUdpPunchAttribute[] = "a=x-minirtc-udp-punch:1";
// Enables the authenticated pool-wide retry mode on the same sockets, sharing
// the original ICE deadline and replay state.
inline constexpr char kUdpPunchRetryAttribute[] =
    "a=x-minirtc-udp-punch-retry:1";
inline constexpr char kUdpPunchExtendedWindowAttribute[] =
    "a=x-minirtc-udp-punch-window:60000";
inline constexpr char kUdpPunchMultiAnchorAttribute[] =
    "a=x-minirtc-udp-punch-multi-anchor:1";
// A separate fingerprint advertises DTLS authentication without requesting
// SRTP from peers that use the standard fingerprint as their media switch.
inline constexpr char kUdpPunchFingerprintAttribute[] =
    "a=x-minirtc-udp-punch-fingerprint:";

// 48 kHz stereo Opus at 96 kbps with OPUS_APPLICATION_AUDIO and DTX. Both
// the offer and the answer carry this in their audio media section when the
// local build supports stereo; negotiated stereo requires BOTH sides to
// advertise it. Legacy peers without the attribute keep the original mono
// 32 kbps VOIP shape with no behavior change — the attribute is additive,
// so negotiation is fully backward compatible.
inline constexpr char kAudioStereoAttribute[] = "a=x-minirtc-audio-stereo";
inline bool SupportsAudioStereo(const std::string& audio_media_section) {
  std::istringstream lines(audio_media_section);
  std::string line;
  while (std::getline(lines, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line == kAudioStereoAttribute) return true;
  }
  return false;
}

// HEVC 4:4:4 true-color video. Both the offer and the answer carry this in
// their video media section when the local configuration enables true color;
// negotiated 4:4:4 requires BOTH sides to advertise it AND the negotiated
// codec to be H.265. Peers without the
// attribute keep the standard 4:2:0 pipeline with zero behavior change.
inline constexpr char kVideo444Attribute[] = "a=x-minirtc-video-444:1";
inline bool SupportsVideo444(const std::string& video_media_section) {
  std::istringstream lines(video_media_section);
  std::string line;
  while (std::getline(lines, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line == kVideo444Attribute) return true;
  }
  return false;
}

// The entire SDP is the authority. Duplicates and unknown versions disable
// this extension, including a conflicting declaration in a discarded section.
inline bool SupportsUniqueIceAttribute(const std::string& sdp,
                                       const std::string& prefix,
                                       const std::string& expected) {
  std::istringstream lines(sdp);
  std::string line;
  unsigned count = 0;
  bool supported = false;
  while (std::getline(lines, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.rfind(prefix, 0) == 0) {
      ++count;
      supported = line == expected;
    }
  }
  return count == 1 && supported;
}

inline bool SupportsUdpPunch(const std::string& sdp) {
  return SupportsUniqueIceAttribute(
      sdp, "a=x-minirtc-udp-punch:", kUdpPunchAttribute);
}

// Absence selects the legacy wire format. Malformed, duplicate, or unknown
// declarations reject negotiation instead of silently selecting plaintext.
inline std::optional<bool> ParseAudioDataSrtpCapability(const std::string& sdp) {
  std::istringstream lines(sdp);
  std::string line;
  bool found = false;
  while (std::getline(lines, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line == "a=x-minirtc-audio-data-srtp" ||
        line.rfind("a=x-minirtc-audio-data-srtp:", 0) == 0) {
      if (found || line != kAudioDataSrtpAttribute) return std::nullopt;
      found = true;
    }
  }
  return found;
}
inline bool SupportsUdpPunchRetry(const std::string& sdp) {
  return SupportsUdpPunch(sdp) &&
         SupportsUniqueIceAttribute(
             sdp, "a=x-minirtc-udp-punch-retry:", kUdpPunchRetryAttribute);
}
inline bool SupportsUdpPunchExtendedWindow(const std::string& sdp) {
  return SupportsUdpPunchRetry(sdp) &&
         SupportsUniqueIceAttribute(sdp, "a=x-minirtc-udp-punch-window:",
                                   kUdpPunchExtendedWindowAttribute);
}
inline bool SupportsUdpPunchMultiAnchor(const std::string& sdp) {
  return SupportsUdpPunchExtendedWindow(sdp) &&
         SupportsUniqueIceAttribute(sdp, "a=x-minirtc-udp-punch-multi-anchor:",
                                   kUdpPunchMultiAnchorAttribute);
}

inline bool SupportsPathQuality(const std::string& sdp) {
  return SupportsUniqueIceAttribute(sdp, "a=x-minirtc-path-quality:",
                                    kPathQualityAttribute);
}

inline bool SupportsRelayRenewal(const std::string& sdp) {
  return SupportsUniqueIceAttribute(sdp, "a=x-minirtc-relay-renewal:",
                                    kRelayRenewalAttribute);
}

inline bool SupportsFastRenewal(const std::string& sdp) {
  return SupportsUniqueIceAttribute(sdp, "a=x-minirtc-fast-renewal:",
                                    kFastRenewalAttribute);
}

inline bool SupportsEarlyRenewal(const std::string& sdp) {
  return SupportsFastRenewal(sdp) && SupportsRelayRenewal(sdp) &&
         SupportsUdpPunchMultiAnchor(sdp) &&
         SupportsUniqueIceAttribute(sdp, "a=x-minirtc-udp-punch-early-renewal:",
                                    kEarlyRenewalAttribute);
}

// The first two retries start at 8.8 and 17.6 s. Then resume the normal
// cadence. A 30 s direct-only session still has at most three windows.
// Compute slots from the original epoch so late ticks cannot cause catch-up
// bursts or change the authenticated round number on just one peer.
struct RenewalSlot {
  int64_t index;
  int64_t start_ms;
  int64_t window_ms;
  int64_t next_ms;
};
inline RenewalSlot RelayRenewalSlot(int64_t first, int64_t now, bool fast,
                                    bool early) {
  const int64_t window = early ? kEarlyRenewalWindowMs
                               : (fast ? kFastRenewalWindowMs : kRelayRenewalWindowMs);
  const int64_t period = fast ? kFastRenewalWindowMs + kFastRenewalBackoffMs
                              : kRelayRenewalWindowMs + kRelayRenewalBackoffMs;
  const int64_t second = first + kEarlyRenewalWindowMs + kEarlyRenewalBackoffMs;
  if (early && now < second) return {1, first, window, second};
  const auto base = early ? second : first;
  const auto offset = std::max<int64_t>(0, now - base) / period;
  const auto start = base + offset * period;
  return {offset + (early ? 2 : 1), start, window, start + period};
}

struct RelayUpgradeLimits {
  uint32_t window_ms = 0;
  uint32_t attempts = 1;
  bool renewable = false;
  bool fast = false;
  bool early = false;
};
inline RelayUpgradeLimits NegotiateRelayUpgrade(bool upgrade, bool punch,
                                               const std::string& remote_sdp,
                                               bool local_multi_anchor = false) {
  if (!upgrade) return {};
  if (punch && local_multi_anchor && SupportsEarlyRenewal(remote_sdp))
    return {kEarlyRenewalWindowMs, 1, true, true, true};
  // Both sides derive round numbers from these windows. Never change the
  // clock of a legacy peer or shorten an unrenewable upgrade attempt.
  if (SupportsRelayRenewal(remote_sdp) && SupportsFastRenewal(remote_sdp) &&
      (!punch || SupportsUdpPunchExtendedWindow(remote_sdp)))
    return {kFastRenewalWindowMs, punch ? 2u : 1u, true, true};
  if (SupportsRelayRenewal(remote_sdp) &&
      (!punch || SupportsUdpPunchExtendedWindow(remote_sdp)))
    return {kPunchRelayUpgradeWindowMs, punch ? kPunchRetryAttempts : 1u, true};
  if (!punch || !SupportsUdpPunchRetry(remote_sdp))
    return {kLegacyPunchRelayUpgradeWindowMs, 1};
  if (SupportsUdpPunchExtendedWindow(remote_sdp))
    return {kPunchRelayUpgradeWindowMs, kPunchRetryAttempts};
  return {kLegacyPunchRelayUpgradeWindowMs, 2};
}

inline std::string PreserveUdpPunchCapability(const std::string& full,
                                              const std::string& extracted) {
  if (full.find("a=x-minirtc-path-quality:") == std::string::npos &&
      extracted.find("a=x-minirtc-path-quality:") == std::string::npos &&
      full.find("a=x-minirtc-relay-renewal:") == std::string::npos &&
      full.find("a=x-minirtc-fast-renewal:") == std::string::npos &&
      extracted.find("a=x-minirtc-fast-renewal:") == std::string::npos &&
      extracted.find("a=x-minirtc-relay-renewal:") == std::string::npos &&
      full.find("a=x-minirtc-udp-punch:") == std::string::npos &&
      extracted.find("a=x-minirtc-udp-punch:") == std::string::npos &&
      full.find("a=x-minirtc-udp-punch-retry:") == std::string::npos &&
      extracted.find("a=x-minirtc-udp-punch-retry:") == std::string::npos &&
      full.find("a=x-minirtc-udp-punch-window:") == std::string::npos &&
      extracted.find("a=x-minirtc-udp-punch-window:") == std::string::npos &&
      full.find("a=x-minirtc-udp-punch-early-renewal:") == std::string::npos &&
      extracted.find("a=x-minirtc-udp-punch-early-renewal:") == std::string::npos &&
      full.find("a=x-minirtc-udp-punch-multi-anchor:") == std::string::npos &&
      extracted.find("a=x-minirtc-udp-punch-multi-anchor:") == std::string::npos)
    return extracted;
  std::istringstream lines(extracted);
  std::string line, result;
  while (std::getline(lines, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.rfind("a=x-minirtc-path-quality:", 0) != 0 &&
        line.rfind("a=x-minirtc-relay-renewal:", 0) != 0 &&
        line.rfind("a=x-minirtc-fast-renewal:", 0) != 0 &&
        line.rfind("a=x-minirtc-udp-punch:", 0) != 0 &&
        line.rfind("a=x-minirtc-udp-punch-retry:", 0) != 0 &&
        line.rfind("a=x-minirtc-udp-punch-window:", 0) != 0 &&
        line.rfind("a=x-minirtc-udp-punch-early-renewal:", 0) != 0 &&
        line.rfind("a=x-minirtc-udp-punch-multi-anchor:", 0) != 0)
      result += line + "\n";
  }
  if (SupportsPathQuality(full)) result += std::string(kPathQualityAttribute) + "\n";
  if (SupportsRelayRenewal(full)) result += std::string(kRelayRenewalAttribute) + "\n";
  if (SupportsFastRenewal(full)) result += std::string(kFastRenewalAttribute) + "\n";
  if (SupportsUdpPunch(full)) result += std::string(kUdpPunchAttribute) + "\n";
  if (SupportsUdpPunchRetry(full))
    result += std::string(kUdpPunchRetryAttribute) + "\n";
  if (SupportsUdpPunchExtendedWindow(full))
    result += std::string(kUdpPunchExtendedWindowAttribute) + "\n";
  if (SupportsUdpPunchMultiAnchor(full))
    result += std::string(kUdpPunchMultiAnchorAttribute) + "\n";
  if (SupportsEarlyRenewal(full))
    result += std::string(kEarlyRenewalAttribute) + "\n";
  return result;
}


inline bool HasIceAttribute(const std::string& sdp,
                            const std::string& attribute) {
  std::istringstream lines(sdp);
  std::string line;
  while (std::getline(lines, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line == attribute) return true;
  }
  return false;
}

inline bool SupportsRelayUpgrade(const std::string& sdp) {
  return HasIceAttribute(sdp, kRelayUpgradeAttribute);
}

inline bool SupportsP2pEnhancement(const std::string& sdp) {
  return HasIceAttribute(sdp, kP2pEnhancementAttribute);
}

inline std::string TrimIceWhitespace(const std::string& value) {
  const auto start = value.find_first_not_of(" \t\r\n");
  if (start == std::string::npos) return {};
  const auto end = value.find_last_not_of(" \t\r\n");
  return value.substr(start, end - start + 1);
}

inline std::string GetIceUsername(std::string_view sdp) {
  // MiniRTC bundles every section on one stream. Never queue against one
  // generation and let a later attribute install a different one in libnice.
  constexpr std::string_view prefix = "a=ice-ufrag:";
  std::string_view username;
  while (!sdp.empty()) {
    const size_t nl = sdp.find('\n');
    auto line = sdp.substr(0, nl);
    if (!line.empty() && line.back() == '\r') line.remove_suffix(1);
    if (line.substr(0, prefix.size()) == prefix) {
      line.remove_prefix(prefix.size());
      if (line.empty() || line.size() > 256 || line.find('\0') != std::string_view::npos ||
          line.find_first_of(" \t\r") != std::string_view::npos ||
          (!username.empty() && username != line)) return {};
      username = line;
    }
    if (nl == std::string_view::npos) break;
    sdp.remove_prefix(nl + 1);
  }
  return std::string(username);
}

// Scan every type attribute. libnice accepts extension pairs after the type,
// including a second typ that overrides the first one.
inline bool IsRelayIceCandidate(std::string_view line) {
  if (line.substr(0, 2) == "a=") line.remove_prefix(2);
  if (line.substr(0, 10) != "candidate:") return false;
  constexpr char whitespace[] = " \t\r\n";
  const auto matches = [](std::string_view token, std::string_view lower) {
    return token.size() == lower.size() &&
           std::equal(token.begin(), token.end(), lower.begin(),
                      [](unsigned char a, char b) { return std::tolower(a) == b; });
  };
  bool type = false;
  while (!line.empty()) {
    const size_t end = line.find_first_of(whitespace);
    const auto token = line.substr(0, end);
    if (type && matches(token, "relay")) return true;
    type = matches(token, "typ");
    if (end == std::string_view::npos) break;
    line.remove_prefix(end + 1);
    const auto next = line.find_first_not_of(whitespace);
    if (next == std::string_view::npos) break;
    line.remove_prefix(next);
  }
  return false;
}

inline std::string StripRelayIceCandidates(std::string_view sdp) {
  std::string filtered;
  filtered.reserve(sdp.size());
  while (!sdp.empty()) {
    const size_t nl = sdp.find('\n');
    const auto line = sdp.substr(0, nl == std::string_view::npos ? nl : nl + 1);
    if (!IsRelayIceCandidate(line)) filtered.append(line.data(), line.size());
    sdp.remove_prefix(line.size());
  }
  return filtered;
}

struct IceFingerprintSdp {
  std::string sdp, fingerprint, punch_fingerprint;
};
inline std::optional<IceFingerprintSdp> SplitIceFingerprint(
    const std::string& sdp, bool direct_only = false) {
  IceFingerprintSdp result;
  std::istringstream lines(sdp);
  std::string line;
  while (std::getline(lines, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (direct_only && IsRelayIceCandidate(line)) continue;
    const bool punch = line.rfind(kUdpPunchFingerprintAttribute, 0) == 0;
    if (!punch && line.rfind("a=fingerprint:", 0) != 0) {
      result.sdp += line + "\n";
      continue;
    }
    const std::string prefix =
        std::string(punch ? kUdpPunchFingerprintAttribute : "a=fingerprint:") +
        "sha-256 ";
    if (line.rfind(prefix, 0) != 0) return {};
    std::string value = line.substr(prefix.size());
    if (value.size() != 95) return {};
    for (size_t i = 0; i < value.size(); ++i) {
      if (i % 3 == 2) {
        if (value[i] != ':') return {};
      } else {
        const auto c = static_cast<unsigned char>(value[i]);
        if (!std::isxdigit(c)) return {};
        value[i] = static_cast<char>(std::toupper(c));
      }
    }
    auto& fingerprint = punch ? result.punch_fingerprint : result.fingerprint;
    if (!fingerprint.empty() && fingerprint != value) return {};
    fingerprint = std::move(value);
  }
  if (!result.fingerprint.empty() && !result.punch_fingerprint.empty() &&
      result.fingerprint != result.punch_fingerprint)
    return {};
  return result;
}

struct StunEndpoint {
  std::string host;
  uint16_t port = 0;
  std::string ToString() const {
    return (host.find(':') == std::string::npos ? host : "[" + host + "]") +
           ":" + std::to_string(port);
  }
};

struct IceCandidateSignal {
  std::string sdp;
  std::string ufrag;
  bool complete() const { return sdp.empty(); }
};

// Accept one candidate or one completion marker, never arbitrary SDP or a
// substring that merely happens to contain "end-of-candidates".
inline std::optional<IceCandidateSignal> ParseIceCandidateSignal(
    const std::string& candidate_sdp, const std::string& ufrag = {}) {
  if (candidate_sdp.size() > 4096 || ufrag.size() > 256 ||
      candidate_sdp.find('\0') != std::string::npos ||
      ufrag.find('\0') != std::string::npos ||
      ufrag.find_first_of(" \t\r\n") != std::string::npos)
    return std::nullopt;
  std::string sdp = TrimIceWhitespace(candidate_sdp);
  if (sdp.empty() || sdp == "a=end-of-candidates" || sdp == "end-of-candidates")
    return IceCandidateSignal{{}, ufrag};
  if (sdp.find_first_of("\r\n") != std::string::npos) return std::nullopt;
  if (sdp.compare(0, 2, "a=") == 0) sdp.erase(0, 2);
  if (sdp.compare(0, 10, "candidate:") != 0) return std::nullopt;

  IceCandidateSignal signal{"a=" + sdp, ufrag};
  std::istringstream fields(sdp);
  std::string token;
  // candidate foundation, component, transport, priority, address, port,
  // "typ", and candidate type precede all optional extension pairs.
  for (int i = 0; i < 8; ++i) {
    if (!(fields >> token)) return std::nullopt;
  }
  std::string value;
  while (fields >> token) {
    if (!(fields >> value)) return std::nullopt;
    if (token == "ufrag") {
      if (value.size() > 256 ||
          (!signal.ufrag.empty() && signal.ufrag != value))
        return std::nullopt;
      signal.ufrag = value;
    }
  }
  return signal;
}

}  // namespace minirtc

#endif
