#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

namespace minirtc::android {

// MediaCodec normally emits Annex B. Normalize four-byte length prefixes too;
// never forward avcC/invalid lengths as an RTP H.264 access unit.
inline std::vector<uint8_t> AnnexB(const uint8_t* p, size_t n) {
  if (!p || n < 4) return {};
  if (p[0] == 0 && p[1] == 0 && (p[2] == 1 || (p[2] == 0 && p[3] == 1)))
    return {p, p + n};
  std::vector<uint8_t> result;
  for (size_t offset = 0; offset < n;) {
    if (n - offset < 4) return {};
    size_t size = (uint32_t(p[offset]) << 24) |
                  (uint32_t(p[offset + 1]) << 16) |
                  (uint32_t(p[offset + 2]) << 8) | p[offset + 3];
    offset += 4;
    if (!size || size > n - offset) return {};
    result.insert(result.end(), {0, 0, 0, 1});
    result.insert(result.end(), p + offset, p + offset + size);
    offset += size;
  }
  return result;
}

inline size_t FindStartCode(const uint8_t* data, size_t size, size_t from,
                            size_t* code_size) {
  for (size_t i = from; i + 3 <= size; ++i) {
    if (data[i] || data[i + 1]) continue;
    if (data[i + 2] == 1) {
      *code_size = 3;
      return i;
    }
    if (i + 4 <= size && !data[i + 2] && data[i + 3] == 1) {
      *code_size = 4;
      return i;
    }
  }
  return size;
}

// One cache per encoder instance. A format change and separate codec-config
// buffers may supply SPS and PPS independently, including after rotation.
class H264Output {
 public:
  void Configure(const std::vector<uint8_t>& bytes) { Inspect(bytes); }

  bool Prepare(std::vector<uint8_t>& bytes, bool& key) {
    const auto nal = Inspect(bytes);
    // Desktop recovery requires an IDR, not just a sync flag or an SPS.
    if (!nal.idr) return started_ && !key && nal.slice;
    if (sps_.empty() || pps_.empty()) return false;
    // Insert only missing parameter sets, in SPS/PPS order.
    if (!nal.pps)
      bytes.insert(bytes.begin() + nal.sps_end, pps_.begin(), pps_.end());
    if (!nal.sps_end)
      bytes.insert(bytes.begin(), sps_.begin(), sps_.end());
    started_ = true;
    key = true;
    return true;
  }

 private:
  struct Headers {
    size_t sps_end = 0;
    bool pps = false, idr = false, slice = false;
  };

  Headers Inspect(const std::vector<uint8_t>& bytes) {
    Headers found;
    size_t prefix = 0;
    size_t start = FindStartCode(bytes.data(), bytes.size(), 0, &prefix);
    while (start < bytes.size() && start + prefix < bytes.size()) {
      const size_t payload = start + prefix;
      if (payload + 1 >= bytes.size() || (bytes[payload] & 0x80)) break;
      const int type = bytes[payload] & 31;
      if (type == 1 || type == 5) {
        found.slice = true;
        found.idr = type == 5;
        break;
      }
      const size_t next =
          FindStartCode(bytes.data(), bytes.size(), payload, &prefix);
      if ((type == 7 || type == 8) && next > payload + 1) {
        auto& cache = type == 7 ? sps_ : pps_;
        cache.assign(bytes.begin() + start, bytes.begin() + next);
        if (type == 7) found.sps_end = next;
        else found.pps = true;
      }
      start = next;
    }
    return found;
  }

  bool started_ = false;
  std::vector<uint8_t> sps_, pps_;
};

}  // namespace minirtc::android
