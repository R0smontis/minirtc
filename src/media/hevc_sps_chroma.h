/*
 * @Author: Farlink contributors
 * @Date: 2026-11-27
 * Copyright (c) 2026 by Farlink contributors.
 * SPDX-License-Identifier: LGPL-3.0-only
 *
 * Minimal pure-C++ HEVC SPS parser for chroma format verification. Ground
 * truth for the true-color pipeline: a profile string being accepted by the
 * encoder means nothing — macOS VideoToolbox accepts `Main_AutoLevel` with a
 * 4:4:4 input and silently emits 4:2:0. The only trustworthy signal is the
 * emitted SPS itself, so both the encoder verification path and the decoder
 * output-format selection parse it here.
 *
 * Parses ITU-T H.265 §7.3.2.2 far enough to extract:
 *   - general_profile_idc (1 = Main, 2 = Main10, 4 = Range Extensions family)
 *   - chroma_format_idc   (0 = mono, 1 = 4:2:0, 2 = 4:2:2, 3 = 4:4:4)
 *   - bit_depth_luma_minus8 / bit_depth_chroma_minus8
 *
 * Header-only, allocation-free beyond one RBSP unescape copy, no exceptions.
 */

#ifndef _HEVC_SPS_CHROMA_H_
#define _HEVC_SPS_CHROMA_H_

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

namespace minirtc {

struct HevcSpsChromaInfo {
  int general_profile_idc = -1;
  int chroma_format_idc = -1;
  int bit_depth_luma_minus8 = -1;
  int bit_depth_chroma_minus8 = -1;
  int width = 0;
  int height = 0;
};

namespace hevc_sps_detail {

class BitReader {
 public:
  BitReader(const uint8_t* data, size_t size) : data_(data), size_(size) {}

  uint32_t ReadBits(int n) {
    uint32_t v = 0;
    for (int i = 0; i < n; ++i) {
      const size_t byte = bitpos_ / 8;
      if (byte >= size_) {
        overflow_ = true;
        return v;
      }
      v = (v << 1) | ((data_[byte] >> (7 - (bitpos_ % 8))) & 1);
      ++bitpos_;
    }
    return v;
  }

  uint32_t ReadUE() {
    int zeros = 0;
    while (true) {
      const uint32_t b = ReadBits(1);
      if (overflow_) return 0xffffffff;
      if (b == 1) break;
      ++zeros;
      if (zeros > 31) {
        overflow_ = true;
        return 0xffffffff;
      }
    }
    if (zeros == 0) return 0;
    return (1u << zeros) - 1 + ReadBits(zeros);
  }

  int32_t ReadSE() {
    const uint32_t ue = ReadUE();
    if (ue == 0xffffffff) return 0;
    return (ue & 1) ? static_cast<int32_t>((ue + 1) / 2)
                    : -static_cast<int32_t>(ue / 2);
  }

  bool overflow() const { return overflow_; }

 private:
  const uint8_t* data_;
  size_t size_;
  size_t bitpos_ = 0;
  bool overflow_ = false;
};

inline std::vector<uint8_t> UnescapeRbsp(const uint8_t* data, size_t size) {
  std::vector<uint8_t> out;
  out.reserve(size);
  for (size_t i = 0; i < size; ++i) {
    if (i >= 2 && data[i] == 0x03 && out.size() >= 2 &&
        out[out.size() - 1] == 0x00 && out[out.size() - 2] == 0x00)
      continue;  // emulation prevention byte
    out.push_back(data[i]);
  }
  return out;
}

// scaling_list_data() per H.265 §7.3.4 — skip over it bit-exactly.
inline void SkipScalingList(BitReader& br) {
  for (int size_id = 0; size_id < 4; ++size_id) {
    for (int matrix_id = 0; matrix_id < 6; matrix_id += (size_id == 3 ? 3 : 1)) {
      const uint32_t pred_mode = br.ReadBits(1);
      if (!pred_mode) {
        br.ReadUE();  // scaling_list_pred_matrix_id_delta
      } else {
        const int coef_num = std::min(64, (1 << (4 + (size_id << 1))));
        if (size_id > 1) br.ReadSE();  // scaling_list_dc_coef_minus8
        for (int i = 0; i < coef_num; ++i) br.ReadSE();
      }
    }
  }
}

}  // namespace hevc_sps_detail

// Parse one HEVC SPS NAL unit (including the 2-byte NAL header). Returns
// nullopt for malformed/truncated input — callers must treat absence as
// "unknown" and never guess 4:4:4.
inline std::optional<HevcSpsChromaInfo> ParseHevcSpsChroma(const uint8_t* sps,
                                                           size_t len) {
  if (!sps || len < 4) return std::nullopt;
  // Verify this is actually an SPS NAL (type 33 in bits 1..6 of byte 0).
  if (((sps[0] >> 1) & 0x3f) != 33) return std::nullopt;

  const auto rbsp = hevc_sps_detail::UnescapeRbsp(sps + 2, len - 2);
  if (rbsp.size() < 8) return std::nullopt;
  hevc_sps_detail::BitReader br(rbsp.data(), rbsp.size());

  HevcSpsChromaInfo info;
  br.ReadBits(4);  // sps_video_parameter_set_id
  const uint32_t max_sub_layers_minus1 = br.ReadBits(3);
  br.ReadBits(1);  // sps_temporal_id_nesting_flag

  // profile_tier_level(1, max_sub_layers_minus1)
  br.ReadBits(2);  // general_profile_space
  br.ReadBits(1);  // general_tier_flag
  info.general_profile_idc = static_cast<int>(br.ReadBits(5));
  br.ReadBits(32);  // general_profile_compatibility_flags
  br.ReadBits(48);  // general_constraint_indicator_flags
  br.ReadBits(8);   // general_level_idc
  uint8_t sub_profile[8] = {};
  uint8_t sub_level[8] = {};
  for (uint32_t i = 0; i < max_sub_layers_minus1; ++i) {
    sub_profile[i] = static_cast<uint8_t>(br.ReadBits(1));
    sub_level[i] = static_cast<uint8_t>(br.ReadBits(1));
  }
  if (max_sub_layers_minus1 > 0) {
    for (uint32_t i = max_sub_layers_minus1; i < 8; ++i) br.ReadBits(2);
  }
  for (uint32_t i = 0; i < max_sub_layers_minus1; ++i) {
    if (sub_profile[i]) br.ReadBits(88);
    if (sub_level[i]) br.ReadBits(8);
  }

  br.ReadUE();  // sps_seq_parameter_set_id
  info.chroma_format_idc = static_cast<int>(br.ReadUE());
  if (info.chroma_format_idc == 3) br.ReadBits(1);  // separate_colour_plane_flag
  info.width = static_cast<int>(br.ReadUE());   // pic_width_in_luma_samples
  info.height = static_cast<int>(br.ReadUE());  // pic_height_in_luma_samples
  if (br.ReadBits(1)) {                         // conformance_window_flag
    br.ReadUE();
    br.ReadUE();
    br.ReadUE();
    br.ReadUE();
  }
  info.bit_depth_luma_minus8 = static_cast<int>(br.ReadUE());
  info.bit_depth_chroma_minus8 = static_cast<int>(br.ReadUE());
  if (br.overflow()) return std::nullopt;
  // The fields the pipeline depends on are fully parsed at this point. The
  // remainder of the SPS is irrelevant to chroma verification, so parsing
  // stops here deliberately: fewer reads means fewer malformed-input edges.
  if (info.chroma_format_idc < 0 || info.chroma_format_idc > 3)
    return std::nullopt;
  return info;
}

// Look only at the parameter sets preceding the first slice. Delta pictures
// need just the first start code, regardless of their compressed size.
inline std::optional<HevcSpsChromaInfo> HevcAccessUnitChroma(const uint8_t* data,
                                                            size_t size) {
  if (!data) return std::nullopt;
  size_t sps = size;
  for (size_t i = 0; i + 4 < size; ++i) {
    if (data[i] || data[i + 1] || data[i + 2] != 1) continue;
    if (sps != size) return ParseHevcSpsChroma(data + sps, i - sps);
    i += 3;
    const unsigned type = (data[i] >> 1) & 63;
    if (type <= 31) break;
    if (type == 33) sps = i;
  }
  return sps == size ? std::nullopt : ParseHevcSpsChroma(data + sps, size - sps);
}

}  // namespace minirtc

#endif
