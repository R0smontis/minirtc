#ifdef _WIN32

#include "d3d11_hevc_decoder.h"

#include <algorithm>
#include <cstring>
#include <utility>

#include "i444_frame.h"
#include "log.h"

namespace minirtc {
namespace {

using Microsoft::WRL::ComPtr;

struct BitReader {
  const uint8_t* data = nullptr;
  size_t size = 0;
  size_t bit_pos = 0;
  bool ok = true;

  uint32_t ReadBits(int n) {
    if (n == 0) return 0;
    if (n < 0 || n > 32 || bit_pos + static_cast<size_t>(n) > size * 8) {
      ok = false;
      return 0;
    }
    uint32_t value = 0;
    for (int i = 0; i < n; ++i) {
      const size_t pos = bit_pos + static_cast<size_t>(i);
      const size_t byte_idx = pos >> 3;
      const int bit_idx = 7 - static_cast<int>(pos & 7u);
      value = (value << 1) | ((data[byte_idx] >> bit_idx) & 1u);
    }
    bit_pos += static_cast<size_t>(n);
    return value;
  }

  void SkipBits(int n) {
    if (n < 0 || bit_pos + static_cast<size_t>(n) > size * 8) {
      ok = false;
      return;
    }
    bit_pos += static_cast<size_t>(n);
  }

  uint32_t ReadBit() { return ReadBits(1); }

  uint32_t ReadUE() {
    int zeros = 0;
    while (bit_pos < size * 8 && ReadBit() == 0) {
      if (++zeros > 31) {
        ok = false;
        return 0;
      }
    }
    if (zeros == 0) return 0;
    return ((1u << zeros) - 1u) + ReadBits(zeros);
  }

  int32_t ReadSE() {
    const uint32_t v = ReadUE();
    return (v & 1u) ? static_cast<int32_t>((v + 1u) >> 1)
                    : -static_cast<int32_t>(v >> 1);
  }
};

// Skip the remaining VUI syntax to reach sps_range_extension(). HRD lengths
// are stream-dependent, including one CPB table for each enabled sublayer.
bool SkipVuiTail(BitReader& br, unsigned max_layer) {
  if (br.ReadBit()) { br.ReadUE(); br.ReadUE(); }  // chroma sample location
  br.SkipBits(3);  // neutral_chroma_indication, field_seq, frame_field_info
  if (br.ReadBit()) for (int i = 0; i < 4; ++i) br.ReadUE();  // display window
  if (br.ReadBit()) {
    br.SkipBits(64);
    if (br.ReadBit()) br.ReadUE();
    if (br.ReadBit()) {
      const unsigned nal = br.ReadBit(), vcl = br.ReadBit();
      bool sub_pic = false;
      if (nal || vcl) {
        sub_pic = br.ReadBit() != 0;
        if (sub_pic) br.SkipBits(19);
        br.SkipBits(sub_pic ? 27 : 23);
      }
      for (unsigned layer = 0; layer <= max_layer; ++layer) {
        const bool fixed = br.ReadBit() || br.ReadBit();
        if (fixed) br.ReadUE();
        const bool low_delay = !fixed && br.ReadBit();
        const uint32_t last = low_delay ? 0 : br.ReadUE();
        if (last > 31) return false;
        for (unsigned table = 0; table < nal + vcl; ++table) {
          for (uint32_t i = 0; i <= last; ++i) {
            br.ReadUE(); br.ReadUE();
            if (sub_pic) { br.ReadUE(); br.ReadUE(); }
            br.SkipBits(1);
          }
        }
      }
    }
  }
  if (br.ReadBit()) {
    br.SkipBits(3);
    for (int i = 0; i < 5; ++i) br.ReadUE();
  }
  return br.ok;
}

void NalToRbsp(const uint8_t* nal, size_t len, std::vector<uint8_t>& out) {
  out.clear();
  if (out.capacity() < len) {
    out.reserve(len);
  }
  int zeros = 0;
  for (size_t i = 0; i < len; ++i) {
    if (zeros == 2 && nal[i] == 0x03) {
      zeros = 0;
      continue;
    }
    out.push_back(nal[i]);
    if (nal[i] == 0x00) {
      ++zeros;
    } else {
      zeros = 0;
    }
  }
}

void SkipProfileTierLevel(BitReader& br, uint8_t max_sub_layers_minus1) {
  // general_profile_space(2) + general_tier_flag(1) + general_profile_idc(5) +
  // general_profile_compatibility_flag[32] + general_progressive/interlaced/
  // non_packed/frame_only(4) + general_reserved_zero_44bits(44) +
  // general_level_idc(8) = 96 bits.
  br.SkipBits(96);
  uint8_t sub_prof[8]{};
  uint8_t sub_lvl[8]{};
  for (uint8_t i = 0; i < max_sub_layers_minus1 && i < 8; ++i) {
    sub_prof[i] = static_cast<uint8_t>(br.ReadBit());
    sub_lvl[i] = static_cast<uint8_t>(br.ReadBit());
  }
  if (max_sub_layers_minus1 > 0) {
    for (uint8_t i = max_sub_layers_minus1; i < 8; ++i) {
      br.SkipBits(2);
    }
  }
  for (uint8_t i = 0; i < max_sub_layers_minus1 && i < 8; ++i) {
    if (sub_prof[i]) br.SkipBits(88);
    if (sub_lvl[i]) br.SkipBits(8);
  }
}

bool SelectDecoderConfig(ID3D11VideoDevice* video_device,
                         const D3D11_VIDEO_DECODER_DESC& desc,
                         D3D11_VIDEO_DECODER_CONFIG& chosen) {
  UINT cfg_count = 0;
  if (FAILED(video_device->GetVideoDecoderConfigCount(&desc, &cfg_count)) ||
      cfg_count == 0) {
    return false;
  }
  int best_score = 0;
  for (UINT i = 0; i < cfg_count; ++i) {
    D3D11_VIDEO_DECODER_CONFIG candidate{};
    if (SUCCEEDED(video_device->GetVideoDecoderConfig(&desc, i, &candidate))) {
      // DXVA HEVC short slice-control mode requires ConfigBitstreamRaw == 2
      // (preferred) or 1 (used by NVIDIA drivers on Windows).
      const int score =
          (candidate.ConfigBitstreamRaw == 2)
              ? 2
              : ((candidate.ConfigBitstreamRaw == 1) ? 1 : 0);
      if (score > best_score) {
        chosen = candidate;
        best_score = score;
      }
    }
  }
  return best_score > 0;
}

std::pair<size_t, size_t> FindStartCode(const uint8_t* data, size_t size,
                                        size_t from) {
  for (size_t i = from; i + 3 <= size; ++i) {
    if (data[i] == 0 && data[i + 1] == 0) {
      if (data[i + 2] == 1) return {i, 3};
      if (i + 3 < size && data[i + 2] == 0 && data[i + 3] == 1) return {i, 4};
    }
  }
  return {size, 0};
}

}  // namespace

uint32_t NativeD3D11HevcDecoder::Sps::CropX() const {
  const uint32_t sub_w =
      (chroma_format_idc == 1 || chroma_format_idc == 2) ? 2u : 1u;
  return sub_w * conf_win_left;
}

uint32_t NativeD3D11HevcDecoder::Sps::CropY() const {
  const uint32_t sub_h = (chroma_format_idc == 1) ? 2u : 1u;
  return sub_h * conf_win_top;
}

uint32_t NativeD3D11HevcDecoder::Sps::DisplayWidth() const {
  const uint32_t sub_w =
      (chroma_format_idc == 1 || chroma_format_idc == 2) ? 2u : 1u;
  const uint32_t crop = sub_w * (conf_win_left + conf_win_right);
  return crop < pic_width_in_luma_samples ? (pic_width_in_luma_samples - crop)
                                          : 0u;
}

uint32_t NativeD3D11HevcDecoder::Sps::DisplayHeight() const {
  const uint32_t sub_h = (chroma_format_idc == 1) ? 2u : 1u;
  const uint32_t crop = sub_h * (conf_win_top + conf_win_bottom);
  return crop < pic_height_in_luma_samples ? (pic_height_in_luma_samples - crop)
                                           : 0u;
}

namespace {

// ITU-T H.265 Table 7-5 / 7-6 default scaling lists in HEVC up-right diagonal
// scan order (matching DXVA_Qmatrix_HEVC and bitstream delta_coef order).
constexpr uint8_t kDefault4x4Diag[16] = {
    16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 16};
constexpr uint8_t kDefault8x8IntraDiag[64] = {
    16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 17, 16, 17, 16, 17, 18,
    17, 18, 18, 17, 18, 21, 19, 20, 21, 20, 19, 21, 24, 22, 22, 24,
    24, 22, 22, 24, 25, 25, 27, 30, 27, 25, 25, 29, 31, 35, 35, 31,
    29, 36, 41, 44, 41, 36, 48, 54, 54, 48, 65, 70, 65, 88, 88, 115};
constexpr uint8_t kDefault8x8InterDiag[64] = {
    16, 16, 16, 16, 16, 16, 16, 16, 16, 16, 17, 17, 17, 17, 17, 18,
    18, 18, 18, 18, 18, 20, 20, 20, 20, 20, 20, 20, 24, 24, 24, 24,
    24, 24, 24, 24, 25, 25, 25, 25, 25, 25, 25, 28, 28, 28, 28, 28,
    28, 33, 33, 33, 33, 33, 41, 41, 41, 41, 54, 54, 54, 71, 71, 91};

void FillDefaultScalingMatrices(DXVA_Qmatrix_HEVC& qm) {
  for (int i = 0; i < 6; ++i) {
    std::memcpy(qm.ucScalingLists0[i], kDefault4x4Diag, 16);
    std::memcpy(qm.ucScalingLists1[i],
                i < 3 ? kDefault8x8IntraDiag : kDefault8x8InterDiag, 64);
    std::memcpy(qm.ucScalingLists2[i],
                i < 3 ? kDefault8x8IntraDiag : kDefault8x8InterDiag, 64);
    qm.ucScalingListDCCoefSizeID2[i] = 16;
  }
  std::memcpy(qm.ucScalingLists3[0], kDefault8x8IntraDiag, 64);
  std::memcpy(qm.ucScalingLists3[1], kDefault8x8InterDiag, 64);
  qm.ucScalingListDCCoefSizeID3[0] = 16;
  qm.ucScalingListDCCoefSizeID3[1] = 16;
}

void ParseScalingListData(BitReader& br,
                          NativeD3D11HevcDecoder::ScalingList& sl) {
  sl.present = true;
  for (int size_id = 0; size_id < 4; ++size_id) {
    const int num_mat = (size_id == 3) ? 2 : 6;
    for (int mat_id = 0; mat_id < num_mat; ++mat_id) {
      const uint32_t pred_mode = br.ReadBit();
      if (!pred_mode) {
        const uint32_t delta = br.ReadUE();
        if (delta == 0) {
          if (size_id == 0) {
            std::memcpy(sl.sl0[mat_id], kDefault4x4Diag, 16);
          } else if (size_id == 1) {
            std::memcpy(sl.sl1[mat_id],
                        mat_id < 3 ? kDefault8x8IntraDiag : kDefault8x8InterDiag,
                        64);
          } else if (size_id == 2) {
            std::memcpy(sl.sl2[mat_id],
                        mat_id < 3 ? kDefault8x8IntraDiag : kDefault8x8InterDiag,
                        64);
            sl.dc2[mat_id] = 16;
          } else {
            std::memcpy(sl.sl3[mat_id],
                        mat_id < 1 ? kDefault8x8IntraDiag : kDefault8x8InterDiag,
                        64);
            sl.dc3[mat_id] = 16;
          }
        } else {
          const int ref = mat_id - static_cast<int>(delta);
          if (ref >= 0 && ref < num_mat) {
            if (size_id == 0) {
              std::memcpy(sl.sl0[mat_id], sl.sl0[ref], 16);
            } else if (size_id == 1) {
              std::memcpy(sl.sl1[mat_id], sl.sl1[ref], 64);
            } else if (size_id == 2) {
              std::memcpy(sl.sl2[mat_id], sl.sl2[ref], 64);
              sl.dc2[mat_id] = sl.dc2[ref];
            } else {
              std::memcpy(sl.sl3[mat_id], sl.sl3[ref], 64);
              sl.dc3[mat_id] = sl.dc3[ref];
            }
          }
        }
      } else {
        int next_coef = 8;
        const int coef_num = (size_id == 0) ? 16 : 64;
        if (size_id > 1) {
          const int dc = br.ReadSE() + 8;
          next_coef = dc;
          if (size_id == 2) {
            sl.dc2[mat_id] = static_cast<uint8_t>(dc);
          } else {
            sl.dc3[mat_id] = static_cast<uint8_t>(dc);
          }
        }
        uint8_t* dst = (size_id == 0)
                           ? sl.sl0[mat_id]
                           : (size_id == 1 ? sl.sl1[mat_id]
                                           : (size_id == 2 ? sl.sl2[mat_id]
                                                           : sl.sl3[mat_id]));
        for (int i = 0; i < coef_num; ++i) {
          next_coef = (next_coef + br.ReadSE() + 256) & 255;
          dst[i] = static_cast<uint8_t>(next_coef);
        }
      }
    }
  }
}

bool ParseShortTermRps(BitReader& br, NativeD3D11HevcDecoder::ShortTermRps* sets,
                       int idx, int num_sps_sets,
                       uint8_t* out_ref_num_delta_pocs = nullptr) {
  auto& rps = sets[idx];
  rps = {};
  const uint32_t inter_pred = (idx != 0) ? br.ReadBit() : 0;
  if (inter_pred) {
    int ref_idx = idx - 1;
    if (idx == num_sps_sets) {
      const uint32_t delta_idx_minus1 = br.ReadUE();
      if (delta_idx_minus1 >= static_cast<uint32_t>(idx)) return false;
      ref_idx = idx - static_cast<int>(delta_idx_minus1 + 1);
    }
    if (ref_idx < 0 || ref_idx >= idx) return false;
    const auto& ref = sets[ref_idx];
    if (out_ref_num_delta_pocs) *out_ref_num_delta_pocs = ref.num_delta_pocs;
    const uint32_t delta_rps_sign = br.ReadBit();
    const uint32_t abs_delta_rps_minus1 = br.ReadUE();
    const int32_t delta_rps = (1 - 2 * static_cast<int32_t>(delta_rps_sign)) *
                              static_cast<int32_t>(abs_delta_rps_minus1 + 1);
    int32_t neg_dp[16]{};
    int32_t pos_dp[16]{};
    uint8_t neg_u[16]{};
    uint8_t pos_u[16]{};
    int n_neg = 0;
    int n_pos = 0;
    for (int j = 0; j <= ref.num_delta_pocs; ++j) {
      const uint8_t u = static_cast<uint8_t>(br.ReadBit());
      const uint8_t ud = u ? 1u : static_cast<uint8_t>(br.ReadBit());
      if (ud) {
        const int32_t ref_dp = (j < ref.num_delta_pocs) ? ref.delta_poc[j] : 0;
        const int32_t dp = ref_dp + delta_rps;
        if (dp < 0 && n_neg < 16) {
          neg_dp[n_neg] = dp;
          neg_u[n_neg] = u;
          ++n_neg;
        } else if (dp > 0 && n_pos < 16) {
          pos_dp[n_pos] = dp;
          pos_u[n_pos] = u;
          ++n_pos;
        }
      }
    }
    for (int a = 0; a < n_neg; ++a) {
      for (int b = a + 1; b < n_neg; ++b) {
        if (neg_dp[b] > neg_dp[a]) {
          std::swap(neg_dp[a], neg_dp[b]);
          std::swap(neg_u[a], neg_u[b]);
        }
      }
    }
    for (int a = 0; a < n_pos; ++a) {
      for (int b = a + 1; b < n_pos; ++b) {
        if (pos_dp[b] < pos_dp[a]) {
          std::swap(pos_dp[a], pos_dp[b]);
          std::swap(pos_u[a], pos_u[b]);
        }
      }
    }
    if (n_neg + n_pos > 16) return false;
    rps.num_negative_pics = static_cast<uint8_t>(n_neg);
    rps.num_positive_pics = static_cast<uint8_t>(n_pos);
    rps.num_delta_pocs = static_cast<uint8_t>(n_neg + n_pos);
    for (int i = 0; i < n_neg; ++i) {
      rps.delta_poc[i] = neg_dp[i];
      rps.used[i] = neg_u[i];
    }
    for (int i = 0; i < n_pos; ++i) {
      rps.delta_poc[n_neg + i] = pos_dp[i];
      rps.used[n_neg + i] = pos_u[i];
    }
  } else {
    const uint32_t n_neg = br.ReadUE();
    const uint32_t n_pos = br.ReadUE();
    if (n_neg > 16 || n_pos > 16 || n_neg + n_pos > 16) return false;
    rps.num_negative_pics = static_cast<uint8_t>(n_neg);
    rps.num_positive_pics = static_cast<uint8_t>(n_pos);
    rps.num_delta_pocs = static_cast<uint8_t>(n_neg + n_pos);
    int32_t prev = 0;
    for (uint32_t i = 0; i < n_neg; ++i) {
      prev -= static_cast<int32_t>(br.ReadUE() + 1);
      rps.delta_poc[i] = prev;
      rps.used[i] = static_cast<uint8_t>(br.ReadBit());
    }
    prev = 0;
    for (uint32_t i = 0; i < n_pos; ++i) {
      prev += static_cast<int32_t>(br.ReadUE() + 1);
      rps.delta_poc[n_neg + i] = prev;
      rps.used[n_neg + i] = static_cast<uint8_t>(br.ReadBit());
    }
  }
  return br.ok;
}

}  // namespace

NativeD3D11HevcDecoder::~NativeD3D11HevcDecoder() { Reset(); }

bool NativeD3D11HevcDecoder::IsDeviceSupported(ID3D11Device* device) {
  if (!device) return false;
  ComPtr<ID3D11VideoDevice> vdev;
  if (FAILED(device->QueryInterface(IID_PPV_ARGS(&vdev)))) return false;
  BOOL supported = FALSE;
  if (FAILED(vdev->CheckVideoDecoderFormat(&D3D11_DECODER_PROFILE_HEVC_VLD_MAIN,
                                           DXGI_FORMAT_NV12, &supported)) ||
      !supported) {
    return false;
  }
  D3D11_VIDEO_DECODER_DESC desc{};
  desc.Guid = D3D11_DECODER_PROFILE_HEVC_VLD_MAIN;
  desc.SampleWidth = 1920;
  desc.SampleHeight = 1080;
  desc.OutputFormat = DXGI_FORMAT_NV12;
  D3D11_VIDEO_DECODER_CONFIG chosen{};
  return SelectDecoderConfig(vdev.Get(), desc, chosen);
}

HRESULT NativeD3D11HevcDecoder::Init(ID3D11Device* device,
                                     ID3D11DeviceContext* context) {
  Reset();
  if (!device || !context) return E_INVALIDARG;
  if (!IsDeviceSupported(device)) return E_NOINTERFACE;
  device_ = device;
  context_ = context;
  HRESULT hr = device_.As(&video_device_);
  if (FAILED(hr)) {
    Reset();
    return hr;
  }
  hr = context_.As(&video_context_);
  if (FAILED(hr)) {
    Reset();
    return hr;
  }
  return S_OK;
}

void NativeD3D11HevcDecoder::Reset() {
  output_444_.reset();
  gpu_444_disabled_ = false;
  staging_444_.Reset();
  format_ = DXGI_FORMAT_NV12;
  profile_ = D3D11_DECODER_PROFILE_HEVC_VLD_MAIN;
  decoder_.Reset();
  dec_array_.Reset();
  out_views_.clear();
  video_context_.Reset();
  video_device_.Reset();
  context_.Reset();
  device_.Reset();
  for (auto& s : sps_map_) s = {};
  for (auto& p : pps_map_) p = {};
  for (auto& e : dpb_) e = {};
  prev_tid0_poc_lsb_ = 0;
  prev_tid0_poc_msb_ = 0;
  have_sync_ = false;
  cra_skip_rasl_ = false;
  coded_w_ = 0;
  coded_h_ = 0;
  status_feedback_ = 0;
  frame_out_count_ = 0;
  surface_count_ = 16;
}

bool NativeD3D11HevcDecoder::ParseSps(const uint8_t* nal, size_t len, Sps& out,
                                      std::vector<uint8_t>& rbsp) {
  if (len <= 2) return false;
  NalToRbsp(nal + 2, len - 2, rbsp);
  BitReader br{rbsp.data(), rbsp.size(), 0, true};
  Sps s{};
  br.SkipBits(4);  // sps_video_parameter_set_id
  s.max_sub_layers_minus1 = static_cast<uint8_t>(br.ReadBits(3));
  if (s.max_sub_layers_minus1 > 6) return false;
  br.SkipBits(1);  // sps_temporal_id_nesting_flag
  SkipProfileTierLevel(br, s.max_sub_layers_minus1);
  const uint32_t sps_id = br.ReadUE();
  if (sps_id >= 16) return false;
  s.id = static_cast<uint8_t>(sps_id);
  const auto chroma = br.ReadUE();
  if (chroma != 1 && chroma != 3) return false;
  s.chroma_format_idc = static_cast<uint8_t>(chroma);
  if (s.chroma_format_idc == 3) {
    s.separate_colour_plane_flag = static_cast<uint8_t>(br.ReadBit());
  }
  s.pic_width_in_luma_samples = br.ReadUE();
  s.pic_height_in_luma_samples = br.ReadUE();
  if (br.ReadBit()) {
    s.conf_win_left = br.ReadUE();
    s.conf_win_right = br.ReadUE();
    s.conf_win_top = br.ReadUE();
    s.conf_win_bottom = br.ReadUE();
  }
  const auto depth = br.ReadUE();
  if (br.ReadUE() != depth || (depth != 0 && (chroma != 3 || depth != 2)) ||
      s.separate_colour_plane_flag) return false;
  s.bit_depth_luma_minus8 = s.bit_depth_chroma_minus8 = static_cast<uint8_t>(depth);
  s.log2_max_pic_order_cnt_lsb_minus4 = static_cast<uint8_t>(br.ReadUE());
  if (s.log2_max_pic_order_cnt_lsb_minus4 > 12) return false;
  const uint32_t sub_ord = br.ReadBit();
  for (int i = sub_ord ? 0 : s.max_sub_layers_minus1;
       i <= s.max_sub_layers_minus1; ++i) {
    const uint32_t dpb = br.ReadUE();
    const uint32_t reord = br.ReadUE();
    br.ReadUE();  // sps_max_latency_increase_plus1
    if (i == s.max_sub_layers_minus1) {
      if (dpb > 15) return false;
      s.max_dec_pic_buffering_minus1 = static_cast<uint8_t>(dpb);
      s.max_num_reorder_pics = static_cast<uint8_t>(reord);
    }
  }
  s.log2_min_luma_coding_block_size_minus3 = static_cast<uint8_t>(br.ReadUE());
  s.log2_diff_max_min_luma_coding_block_size =
      static_cast<uint8_t>(br.ReadUE());
  s.log2_min_transform_block_size_minus2 = static_cast<uint8_t>(br.ReadUE());
  s.log2_diff_max_min_transform_block_size = static_cast<uint8_t>(br.ReadUE());
  s.max_transform_hierarchy_depth_inter = static_cast<uint8_t>(br.ReadUE());
  s.max_transform_hierarchy_depth_intra = static_cast<uint8_t>(br.ReadUE());
  s.scaling_list_enabled_flag = static_cast<uint8_t>(br.ReadBit());
  if (s.scaling_list_enabled_flag && br.ReadBit()) {
    ParseScalingListData(br, s.scaling_list);
  }
  s.amp_enabled_flag = static_cast<uint8_t>(br.ReadBit());
  s.sample_adaptive_offset_enabled_flag = static_cast<uint8_t>(br.ReadBit());
  s.pcm_enabled_flag = static_cast<uint8_t>(br.ReadBit());
  if (s.pcm_enabled_flag) {
    s.pcm_sample_bit_depth_luma_minus1 = static_cast<uint8_t>(br.ReadBits(4));
    s.pcm_sample_bit_depth_chroma_minus1 = static_cast<uint8_t>(br.ReadBits(4));
    s.log2_min_pcm_luma_coding_block_size_minus3 =
        static_cast<uint8_t>(br.ReadUE());
    s.log2_diff_max_min_pcm_luma_coding_block_size =
        static_cast<uint8_t>(br.ReadUE());
    s.pcm_loop_filter_disabled_flag = static_cast<uint8_t>(br.ReadBit());
  }
  const uint32_t num_st_rps = br.ReadUE();
  if (num_st_rps > 64) return false;
  s.num_short_term_ref_pic_sets = static_cast<uint8_t>(num_st_rps);
  for (int i = 0; i < s.num_short_term_ref_pic_sets; ++i) {
    if (!ParseShortTermRps(br, s.st_rps, i, s.num_short_term_ref_pic_sets)) {
      return false;
    }
  }
  s.long_term_ref_pics_present_flag = static_cast<uint8_t>(br.ReadBit());
  if (s.long_term_ref_pics_present_flag) {
    const uint32_t num_lt = br.ReadUE();
    if (num_lt > 32) return false;
    s.num_long_term_ref_pics_sps = static_cast<uint8_t>(num_lt);
    const int poc_bits = s.log2_max_pic_order_cnt_lsb_minus4 + 4;
    for (int i = 0; i < s.num_long_term_ref_pics_sps; ++i) {
      s.lt_ref_pic_poc_lsb_sps[i] = br.ReadBits(poc_bits);
      s.used_by_curr_pic_lt_sps_flag[i] = static_cast<uint8_t>(br.ReadBit());
    }
  }
  s.sps_temporal_mvp_enabled_flag = static_cast<uint8_t>(br.ReadBit());
  s.strong_intra_smoothing_enabled_flag = static_cast<uint8_t>(br.ReadBit());

  // Extract VUI color matrix / range when present. Default unspecified HD to
  // BT.709 limited-range; NVENC explicitly tags BT.601 (matrix_coeffs == 6).
  s.color = {chroma == 3, s.DisplayHeight() >= 720};
  const uint32_t vui_present = br.ReadBit();
  if (br.ok && vui_present) {
    if (br.ReadBit()) {  // aspect_ratio_info_present_flag
      const uint32_t aspect_ratio_idc = br.ReadBits(8);
      if (aspect_ratio_idc == 255) {
        br.SkipBits(32);  // sar_width + sar_height
      }
    }
    if (br.ReadBit()) {  // overscan_info_present_flag
      br.SkipBits(1);    // overscan_appropriate_flag
    }
    if (br.ReadBit()) {  // video_signal_type_present_flag
      br.SkipBits(3);    // video_format
      const uint32_t full_range = br.ReadBit();
      const uint32_t colour_desc = br.ReadBit();
      if (br.ok) {
        s.color.full_range = (full_range != 0);
      }
      if (colour_desc) {
        const uint32_t primaries = br.ReadBits(8);
        const uint32_t transfer = br.ReadBits(8);
        const uint32_t matrix_coeffs = br.ReadBits(8);
        s.color.hdr10 = br.ok && chroma == 3 && s.bit_depth_luma_minus8 == 2 &&
                        primaries == 9 && transfer == 16 && matrix_coeffs == 9;
        if (br.ok && matrix_coeffs != 2) {
          s.color.bt709 = (matrix_coeffs == 1);
        }
      }
    }
  }

  if (chroma == 3) {
    if (vui_present && !SkipVuiTail(br, s.max_sub_layers_minus1)) return false;
    if (br.ReadBit()) {
      const bool range = br.ReadBit() != 0;
      if (br.ReadBits(7)) return false;  // multilayer, 3D, SCC or reserved flags
      if (range) {
        // The SDK swaps persistent_rice and high_precision_offsets relative
        // to the SPS bit order.
        for (unsigned bit : {0u, 1u, 2u, 3u, 4u, 5u, 7u, 6u, 8u})
          s.range_flags |= static_cast<uint16_t>(br.ReadBit() << bit);
      }
    }
  }
  if (!br.ok) return false;
  const uint32_t min_cb_log2 = s.log2_min_luma_coding_block_size_minus3 + 3;
  if (min_cb_log2 > 6 ||
      min_cb_log2 + s.log2_diff_max_min_luma_coding_block_size > 6) {
    return false;
  }
  const uint32_t disp_w = s.DisplayWidth();
  const uint32_t disp_h = s.DisplayHeight();
  const uint32_t crop_x = s.CropX();
  const uint32_t crop_y = s.CropY();
  if (disp_w == 0 || disp_h == 0 || disp_w > 8192 || disp_h > 8192 ||
      s.pic_width_in_luma_samples > 8192 ||
      s.pic_height_in_luma_samples > 8192 || (crop_x & 1u) || (crop_y & 1u) ||
      crop_x > s.pic_width_in_luma_samples || disp_w > s.pic_width_in_luma_samples - crop_x ||
      crop_y > s.pic_height_in_luma_samples || disp_h > s.pic_height_in_luma_samples - crop_y) {
    return false;
  }
  s.valid = true;
  out = s;
  return true;
}

bool NativeD3D11HevcDecoder::ParsePps(const uint8_t* nal, size_t len, Pps& out,
                                      std::vector<uint8_t>& rbsp) {
  if (len <= 2) return false;
  NalToRbsp(nal + 2, len - 2, rbsp);
  BitReader br{rbsp.data(), rbsp.size(), 0, true};
  Pps p{};
  const uint32_t pps_id = br.ReadUE();
  const uint32_t sps_id = br.ReadUE();
  if (pps_id >= 64 || sps_id >= 16) return false;
  p.id = static_cast<uint8_t>(pps_id);
  p.sps_id = static_cast<uint8_t>(sps_id);
  p.dependent_slice_segments_enabled_flag = static_cast<uint8_t>(br.ReadBit());
  p.output_flag_present_flag = static_cast<uint8_t>(br.ReadBit());
  p.num_extra_slice_header_bits = static_cast<uint8_t>(br.ReadBits(3));
  p.sign_data_hiding_enabled_flag = static_cast<uint8_t>(br.ReadBit());
  p.cabac_init_present_flag = static_cast<uint8_t>(br.ReadBit());
  p.num_ref_idx_l0_default_active_minus1 = static_cast<uint8_t>(br.ReadUE());
  p.num_ref_idx_l1_default_active_minus1 = static_cast<uint8_t>(br.ReadUE());
  p.init_qp_minus26 = static_cast<int8_t>(br.ReadSE());
  p.constrained_intra_pred_flag = static_cast<uint8_t>(br.ReadBit());
  p.transform_skip_enabled_flag = static_cast<uint8_t>(br.ReadBit());
  p.cu_qp_delta_enabled_flag = static_cast<uint8_t>(br.ReadBit());
  if (p.cu_qp_delta_enabled_flag) {
    p.diff_cu_qp_delta_depth = static_cast<uint8_t>(br.ReadUE());
  }
  p.pps_cb_qp_offset = static_cast<int8_t>(br.ReadSE());
  p.pps_cr_qp_offset = static_cast<int8_t>(br.ReadSE());
  p.pps_slice_chroma_qp_offsets_present_flag =
      static_cast<uint8_t>(br.ReadBit());
  p.weighted_pred_flag = static_cast<uint8_t>(br.ReadBit());
  p.weighted_bipred_flag = static_cast<uint8_t>(br.ReadBit());
  p.transquant_bypass_enabled_flag = static_cast<uint8_t>(br.ReadBit());
  p.tiles_enabled_flag = static_cast<uint8_t>(br.ReadBit());
  p.entropy_coding_sync_enabled_flag = static_cast<uint8_t>(br.ReadBit());
  if (p.tiles_enabled_flag) {
    const uint32_t cols = br.ReadUE();
    const uint32_t rows = br.ReadUE();
    if (cols > 19 || rows > 21) return false;
    p.num_tile_columns_minus1 = static_cast<uint8_t>(cols);
    p.num_tile_rows_minus1 = static_cast<uint8_t>(rows);
    p.uniform_spacing_flag = static_cast<uint8_t>(br.ReadBit());
    if (!p.uniform_spacing_flag) {
      for (int i = 0; i < p.num_tile_columns_minus1 && i < 19; ++i) {
        p.column_width_minus1[i] = static_cast<uint16_t>(br.ReadUE());
      }
      for (int i = 0; i < p.num_tile_rows_minus1 && i < 21; ++i) {
        p.row_height_minus1[i] = static_cast<uint16_t>(br.ReadUE());
      }
    }
    p.loop_filter_across_tiles_enabled_flag =
        static_cast<uint8_t>(br.ReadBit());
  }
  p.pps_loop_filter_across_slices_enabled_flag =
      static_cast<uint8_t>(br.ReadBit());
  if (br.ReadBit()) {  // deblocking_filter_control_present_flag
    p.deblocking_filter_override_enabled_flag =
        static_cast<uint8_t>(br.ReadBit());
    p.pps_deblocking_filter_disabled_flag = static_cast<uint8_t>(br.ReadBit());
    if (!p.pps_deblocking_filter_disabled_flag) {
      p.pps_beta_offset_div2 = static_cast<int8_t>(br.ReadSE());
      p.pps_tc_offset_div2 = static_cast<int8_t>(br.ReadSE());
    }
  }
  if (br.ReadBit()) {  // pps_scaling_list_data_present_flag
    ParseScalingListData(br, p.scaling_list);
  }
  p.lists_modification_present_flag = static_cast<uint8_t>(br.ReadBit());
  p.log2_parallel_merge_level_minus2 = static_cast<uint8_t>(br.ReadUE());
  p.slice_segment_header_extension_present_flag =
      static_cast<uint8_t>(br.ReadBit());
  if (br.ReadBit()) {  // pps_extension_present_flag
    const bool range = br.ReadBit() != 0;
    if (br.ReadBits(7)) return false;
    if (range) {
      auto& ext = p.range;
      if (p.transform_skip_enabled_flag) {
        const auto size = br.ReadUE();
        if (size > 3) return false;
        ext.log2_max_transform_skip_block_size_minus2 = static_cast<uint8_t>(size);
      }
      ext.flags = static_cast<uint16_t>(br.ReadBit() << 9);
      if (br.ReadBit()) {
        ext.flags |= 1u << 10;
        const auto depth = br.ReadUE(), last = br.ReadUE();
        if (depth > 3 || last > 5) return false;
        ext.diff_cu_chroma_qp_offset_depth = static_cast<uint8_t>(depth);
        ext.chroma_qp_offset_list_len_minus1 = static_cast<uint8_t>(last);
        for (unsigned i = 0; i <= last; ++i) {
          const auto cb = br.ReadSE(), cr = br.ReadSE();
          if (cb < -12 || cb > 12 || cr < -12 || cr > 12) return false;
          ext.cb_qp_offset_list[i] = static_cast<int8_t>(cb);
          ext.cr_qp_offset_list[i] = static_cast<int8_t>(cr);
        }
      }
      if (br.ReadUE() || br.ReadUE()) return false;  // SAO scales must be 0 at <=10 bits
    }
  }
  if (!br.ok) return false;
  p.valid = true;
  out = p;
  return true;
}

bool NativeD3D11HevcDecoder::NeedsRebuild(const uint8_t* au,
                                          size_t au_size) const {
  if (!decoder_) return true;
  size_t pos = 0;
  std::vector<uint8_t> tmp_rbsp;
  while (pos < au_size) {
    const auto [sc_pos, sc_len] = FindStartCode(au, au_size, pos);
    if (sc_len == 0) break;
    const size_t nal_start = sc_pos + sc_len;
    const auto [next_sc, next_len] = FindStartCode(au, au_size, nal_start);
    (void)next_len;
    const size_t nal_len = next_sc - nal_start;
    pos = next_sc;
    if (nal_len < 2) continue;
    const uint8_t ntype = static_cast<uint8_t>((au[nal_start] >> 1) & 0x3F);
    if (ntype == 33) {
      Sps s{};
      if (ParseSps(au + nal_start, nal_len, s, tmp_rbsp)) {
        if (s.pic_width_in_luma_samples != coded_w_ ||
            s.pic_height_in_luma_samples != coded_h_) {
          return true;
        }
      }
    }
  }
  return false;
}

HRESULT NativeD3D11HevcDecoder::EnsureDecoder(const Sps& sps) {
  const auto expected = sps.chroma_format_idc == 1 ? DXGI_FORMAT_NV12 :
                        sps.bit_depth_luma_minus8 ? DXGI_FORMAT_Y410 : DXGI_FORMAT_AYUV;
  if (format_ != expected) return E_NOINTERFACE;
  if (decoder_ && coded_w_ == sps.pic_width_in_luma_samples &&
      coded_h_ == sps.pic_height_in_luma_samples) {
    return S_OK;
  }
  decoder_.Reset();
  dec_array_.Reset();
  out_views_.clear();
  for (auto& e : dpb_) e = {};
  have_sync_ = false;
  cra_skip_rasl_ = false;

  const uint32_t new_w = sps.pic_width_in_luma_samples;
  const uint32_t new_h = sps.pic_height_in_luma_samples;

  D3D11_VIDEO_DECODER_DESC vdesc{};
  vdesc.Guid = profile_;
  vdesc.SampleWidth = new_w;
  vdesc.SampleHeight = new_h;
  vdesc.OutputFormat = format_;
  staging_444_.Reset();

  D3D11_VIDEO_DECODER_CONFIG chosen{};
  if (!SelectDecoderConfig(video_device_.Get(), vdesc, chosen)) {
    return E_NOINTERFACE;
  }
  // AYUV and Y410 require four bytes per pixel. Respect the driver's minimum
  // and SPS reference count without reserving sixteen 4K surfaces for a
  // low-delay, single-reference stream.
  const int minimum = format_ == DXGI_FORMAT_NV12 ? 16 : 5;
  const int required = (std::max)(minimum, static_cast<int>(chosen.ConfigMinRenderTargetBuffCount));
  if (required > 32) return E_NOINTERFACE;
  const auto new_surfaces = static_cast<uint8_t>(
      (std::max)(required, static_cast<int>(sps.max_dec_pic_buffering_minus1) + 5));
  HRESULT hr =
      video_device_->CreateVideoDecoder(&vdesc, &chosen, &decoder_);
  if (FAILED(hr)) return hr;

  D3D11_TEXTURE2D_DESC td{};
  td.Width = new_w;
  td.Height = new_h;
  td.MipLevels = 1;
  td.ArraySize = new_surfaces;
  td.Format = format_;
  td.SampleDesc.Count = 1;
  td.Usage = D3D11_USAGE_DEFAULT;
  td.BindFlags = D3D11_BIND_DECODER;
  hr = device_->CreateTexture2D(&td, nullptr, &dec_array_);
  if (FAILED(hr)) {
    decoder_.Reset();
    return hr;
  }

  out_views_.resize(new_surfaces);
  for (UINT i = 0; i < new_surfaces; ++i) {
    D3D11_VIDEO_DECODER_OUTPUT_VIEW_DESC vd{};
    vd.DecodeProfile = profile_;
    vd.ViewDimension = D3D11_VDOV_DIMENSION_TEXTURE2D;
    vd.Texture2D.ArraySlice = i;
    hr = video_device_->CreateVideoDecoderOutputView(dec_array_.Get(), &vd,
                                                     &out_views_[i]);
    if (FAILED(hr)) {
      decoder_.Reset();
      dec_array_.Reset();
      out_views_.clear();
      return hr;
    }
  }

  coded_w_ = new_w;
  coded_h_ = new_h;
  surface_count_ = new_surfaces;
  LOG_INFO(
      "Native D3D11VA HEVC decoder ready: {}x{} (disp {}x{}, crop {},{}, "
      "surfaces={}, raw={})",
      coded_w_, coded_h_, sps.DisplayWidth(), sps.DisplayHeight(), sps.CropX(),
      sps.CropY(), surface_count_, chosen.ConfigBitstreamRaw);
  return S_OK;
}

HRESULT NativeD3D11HevcDecoder::Decode(const uint8_t* au, size_t au_size,
                                       DecodedSurface& out) {
  out = {};
  if (!video_device_ || !video_context_ || !au || au_size < 4) {
    return E_INVALIDARG;
  }

  slices_scratch_.clear();
  size_t pos = 0;
  while (pos < au_size) {
    const auto [sc_pos, sc_len] = FindStartCode(au, au_size, pos);
    if (sc_len == 0) break;
    const size_t nal_start = sc_pos + sc_len;
    const auto [next_sc, next_len] = FindStartCode(au, au_size, nal_start);
    (void)next_len;
    const size_t nal_len = next_sc - nal_start;
    pos = next_sc;
    if (nal_len < 2) continue;
    const uint8_t ntype = static_cast<uint8_t>((au[nal_start] >> 1) & 0x3F);
    const uint8_t tid = static_cast<uint8_t>(au[nal_start + 1] & 0x07);
    if (ntype == 33) {
      Sps s{};
      if (!ParseSps(au + nal_start, nal_len, s, rbsp_scratch_)) return E_NOINTERFACE;
      sps_map_[s.id] = s;
    } else if (ntype == 34) {
      Pps p{};
      if (!ParsePps(au + nal_start, nal_len, p, rbsp_scratch_)) return E_NOINTERFACE;
      pps_map_[p.id] = p;
    } else if (ntype <= 21) {
      slices_scratch_.push_back({au + nal_start, nal_len, ntype, tid});
    }
  }
  if (slices_scratch_.empty()) return S_FALSE;

  const auto& s0 = slices_scratch_[0];
  if (s0.len <= 2) return E_FAIL;
  NalToRbsp(s0.ptr + 2, std::min<size_t>(s0.len - 2, 256), rbsp_scratch_);
  BitReader br{rbsp_scratch_.data(), rbsp_scratch_.size(), 0, true};
  if (!br.ReadBit()) return E_FAIL;  // first_slice_segment_in_pic_flag
  const bool irap = (s0.type >= 16 && s0.type <= 23);
  const bool idr = (s0.type == 19 || s0.type == 20);
  const bool cra = (s0.type == 21);
  const bool is_rasl = (s0.type == 8 || s0.type == 9);
  const bool is_radl = (s0.type == 6 || s0.type == 7);
  if (irap) br.ReadBit();  // no_output_of_prior_pics_flag
  const uint32_t pps_id = br.ReadUE();
  if (!br.ok || pps_id >= 64 || !pps_map_[pps_id].valid) return E_FAIL;
  const Pps& pps = pps_map_[pps_id];
  if (pps.sps_id >= 16 || !sps_map_[pps.sps_id].valid) return E_FAIL;
  const Sps& sps = sps_map_[pps.sps_id];

  HRESULT hr = EnsureDecoder(sps);
  if (FAILED(hr)) return hr;

  const bool cra_random_access = cra && !have_sync_;
  if (!idr && !cra_random_access && !have_sync_) {
    return E_FAIL;
  }
  if (cra_skip_rasl_) {
    if (is_rasl) return S_FALSE;
    if (!is_radl) cra_skip_rasl_ = false;
  }

  if (pps.num_extra_slice_header_bits > 0) {
    br.SkipBits(pps.num_extra_slice_header_bits);
  }
  const uint32_t slice_type = br.ReadUE();  // 0=B, 1=P, 2=I
  if (pps.output_flag_present_flag) br.ReadBit();
  if (sps.separate_colour_plane_flag) br.SkipBits(2);
  if (!br.ok) return E_FAIL;

  int32_t poc = 0;
  ShortTermRps active_rps{};
  uint16_t num_bits_st_rps_in_slice = 0;
  uint8_t num_delta_pocs_of_ref_rps = 0;
  int32_t lt_pocs[16]{};
  bool lt_used[16]{};
  size_t lt_count = 0;

  if (!idr) {
    if (cra_random_access) {
      prev_tid0_poc_lsb_ = 0;
      prev_tid0_poc_msb_ = 0;
      for (auto& e : dpb_) e = {};
    }
    const int poc_bits = sps.log2_max_pic_order_cnt_lsb_minus4 + 4;
    const int32_t max_poc_lsb = 1 << poc_bits;
    const int32_t poc_lsb = static_cast<int32_t>(br.ReadBits(poc_bits));
    int32_t poc_msb = prev_tid0_poc_msb_;
    if (poc_lsb < prev_tid0_poc_lsb_ &&
        (prev_tid0_poc_lsb_ - poc_lsb) >= max_poc_lsb / 2) {
      poc_msb = prev_tid0_poc_msb_ + max_poc_lsb;
    } else if (poc_lsb > prev_tid0_poc_lsb_ &&
               (poc_lsb - prev_tid0_poc_lsb_) > max_poc_lsb / 2) {
      poc_msb = prev_tid0_poc_msb_ - max_poc_lsb;
    }
    poc = poc_msb + poc_lsb;

    const uint32_t st_rps_sps_flag = br.ReadBit();
    if (!st_rps_sps_flag) {
      const size_t b0 = br.bit_pos;
      ShortTermRps tmp[65]{};
      for (int i = 0; i < sps.num_short_term_ref_pic_sets; ++i) {
        tmp[i] = sps.st_rps[i];
      }
      if (!ParseShortTermRps(br, tmp, sps.num_short_term_ref_pic_sets,
                             sps.num_short_term_ref_pic_sets,
                             &num_delta_pocs_of_ref_rps)) {
        return E_FAIL;
      }
      num_bits_st_rps_in_slice = static_cast<uint16_t>(br.bit_pos - b0);
      active_rps = tmp[sps.num_short_term_ref_pic_sets];
    } else {
      uint32_t ridx = 0;
      if (sps.num_short_term_ref_pic_sets > 1) {
        int bits = 0;
        while ((1u << bits) < sps.num_short_term_ref_pic_sets) ++bits;
        ridx = br.ReadBits(bits);
      }
      if (ridx >= sps.num_short_term_ref_pic_sets) return E_FAIL;
      active_rps = sps.st_rps[ridx];
    }

    if (sps.long_term_ref_pics_present_flag) {
      const uint32_t n_lt_sps =
          (sps.num_long_term_ref_pics_sps > 0) ? br.ReadUE() : 0;
      const uint32_t n_lt_pics = br.ReadUE();
      if (n_lt_sps > 16 || n_lt_pics > 16 || n_lt_sps + n_lt_pics > 16)
        return E_FAIL;
      int32_t prev_delta_msb = 0;
      for (uint32_t i = 0; i < n_lt_sps + n_lt_pics; ++i) {
        uint32_t lsb = 0;
        bool used = false;
        if (i < n_lt_sps) {
          uint32_t idx = 0;
          if (sps.num_long_term_ref_pics_sps > 1) {
            int bits = 0;
            while ((1u << bits) < sps.num_long_term_ref_pics_sps) ++bits;
            idx = br.ReadBits(bits);
          }
          if (idx >= sps.num_long_term_ref_pics_sps) return E_FAIL;
          lsb = sps.lt_ref_pic_poc_lsb_sps[idx];
          used = sps.used_by_curr_pic_lt_sps_flag[idx] != 0;
        } else {
          lsb = br.ReadBits(poc_bits);
          used = br.ReadBit() != 0;
        }
        const uint32_t delta_msb_present = br.ReadBit();
        int32_t lt_poc = static_cast<int32_t>(lsb);
        if (delta_msb_present) {
          int32_t d = static_cast<int32_t>(br.ReadUE());
          if (i > 0 && i != n_lt_sps) d += prev_delta_msb;
          prev_delta_msb = d;
          lt_poc = poc - d * max_poc_lsb - poc_lsb + static_cast<int32_t>(lsb);
        } else {
          for (const auto& e : dpb_) {
            if (e.in_use &&
                (e.poc & (max_poc_lsb - 1)) == static_cast<int32_t>(lsb)) {
              lt_poc = e.poc;
              break;
            }
          }
        }
        if (lt_count < 16) {
          lt_pocs[lt_count] = lt_poc;
          lt_used[lt_count] = used;
          ++lt_count;
        }
      }
    }
    if (!br.ok) return E_FAIL;

    const bool is_slnr_or_rasl_radl =
        (s0.type == 0 || s0.type == 2 || s0.type == 4 ||
         (s0.type >= 6 && s0.type <= 9));
    if (s0.tid == 1 && !is_slnr_or_rasl_radl) {
      prev_tid0_poc_lsb_ = poc_lsb;
      prev_tid0_poc_msb_ = poc_msb;
    }
  } else {
    prev_tid0_poc_lsb_ = 0;
    prev_tid0_poc_msb_ = 0;
    for (auto& e : dpb_) e = {};
  }

  // Match active RPS against DPB and retire unreferenced entries.
  bool keep[16]{};
  auto find_dpb_by_poc = [&](int32_t target_poc) -> int {
    for (int i = 0; i < 16; ++i) {
      if (dpb_[i].in_use && dpb_[i].poc == target_poc) return i;
    }
    return -1;
  };

  int st_before_dpb[8]{};
  int st_after_dpb[8]{};
  int lt_curr_dpb[8]{};
  size_t st_before_cnt = 0;
  size_t st_after_cnt = 0;
  size_t lt_curr_cnt = 0;
  bool missing_required_ref = false;

  for (int i = 0; i < active_rps.num_negative_pics; ++i) {
    const int idx = find_dpb_by_poc(poc + active_rps.delta_poc[i]);
    if (idx >= 0) {
      keep[idx] = true;
      dpb_[idx].is_long_term = false;
      if (active_rps.used[i] && st_before_cnt < 8) {
        st_before_dpb[st_before_cnt++] = idx;
      }
    } else if (active_rps.used[i]) {
      missing_required_ref = true;
    }
  }
  for (int i = 0; i < active_rps.num_positive_pics; ++i) {
    const int idx =
        find_dpb_by_poc(poc + active_rps.delta_poc[active_rps.num_negative_pics + i]);
    if (idx >= 0) {
      keep[idx] = true;
      dpb_[idx].is_long_term = false;
      if (active_rps.used[active_rps.num_negative_pics + i] &&
          st_after_cnt < 8) {
        st_after_dpb[st_after_cnt++] = idx;
      }
    } else if (active_rps.used[active_rps.num_negative_pics + i]) {
      missing_required_ref = true;
    }
  }
  for (size_t i = 0; i < lt_count; ++i) {
    const int idx = find_dpb_by_poc(lt_pocs[i]);
    if (idx >= 0) {
      keep[idx] = true;
      dpb_[idx].is_long_term = true;
      if (lt_used[i] && lt_curr_cnt < 8) {
        lt_curr_dpb[lt_curr_cnt++] = idx;
      }
    } else if (lt_used[i]) {
      missing_required_ref = true;
    }
  }
  const bool cra_recover = cra && (cra_random_access || missing_required_ref);
  if (cra_recover) {
    for (auto& e : dpb_) e = {};
    for (int i = 0; i < 16; ++i) keep[i] = false;
    st_before_cnt = 0;
    st_after_cnt = 0;
    lt_curr_cnt = 0;
    missing_required_ref = false;
  }
  if (missing_required_ref) {
    // Missing reference indicates dropped frame; force caller to request IDR.
    have_sync_ = false;
    return E_FAIL;
  }
  for (int i = 0; i < 16; ++i) {
    if (dpb_[i].in_use && !keep[i]) dpb_[i] = {};
  }

  // Pick a free output surface not currently held in DPB.
  bool surf_used[32]{};
  for (int i = 0; i < 16; ++i) {
    if (dpb_[i].in_use && dpb_[i].surface_idx < surface_count_) {
      surf_used[dpb_[i].surface_idx] = true;
    }
  }
  uint8_t curr_surf = 0xFF;
  for (uint8_t k = 0; k < surface_count_; ++k) {
    const uint8_t cand =
        static_cast<uint8_t>((frame_out_count_ + k) % surface_count_);
    if (!surf_used[cand]) {
      curr_surf = cand;
      break;
    }
  }
  if (curr_surf == 0xFF) return E_FAIL;

  DXVA_PicParams_HEVC pp{};
  const uint32_t min_cb_log2 = sps.log2_min_luma_coding_block_size_minus3 + 3;
  pp.PicWidthInMinCbsY =
      static_cast<USHORT>(sps.pic_width_in_luma_samples >> min_cb_log2);
  pp.PicHeightInMinCbsY =
      static_cast<USHORT>(sps.pic_height_in_luma_samples >> min_cb_log2);
  pp.chroma_format_idc = sps.chroma_format_idc;
  pp.separate_colour_plane_flag = sps.separate_colour_plane_flag;
  pp.bit_depth_luma_minus8 = sps.bit_depth_luma_minus8;
  pp.bit_depth_chroma_minus8 = sps.bit_depth_chroma_minus8;
  pp.log2_max_pic_order_cnt_lsb_minus4 = sps.log2_max_pic_order_cnt_lsb_minus4;
  pp.NoPicReorderingFlag = (sps.max_num_reorder_pics == 0) ? 1 : 0;
  pp.NoBiPredFlag = 0;
  pp.CurrPic.Index7Bits = curr_surf;
  pp.CurrPic.AssociatedFlag = 0;

  for (int i = 0; i < 15; ++i) {
    pp.RefPicList[i].bPicEntry = 0xFF;
    pp.PicOrderCntValList[i] = 0;
  }
  for (int i = 0; i < 8; ++i) {
    pp.RefPicSetStCurrBefore[i] = 0xFF;
    pp.RefPicSetStCurrAfter[i] = 0xFF;
    pp.RefPicSetLtCurr[i] = 0xFF;
  }
  int dpb_to_ref[16];
  for (int i = 0; i < 16; ++i) dpb_to_ref[i] = -1;
  int ref_cnt = 0;
  for (int i = 0; i < 16 && ref_cnt < 15; ++i) {
    if (!dpb_[i].in_use) continue;
    dpb_to_ref[i] = ref_cnt;
    pp.RefPicList[ref_cnt].Index7Bits = dpb_[i].surface_idx;
    pp.RefPicList[ref_cnt].AssociatedFlag = dpb_[i].is_long_term ? 1 : 0;
    pp.PicOrderCntValList[ref_cnt] = dpb_[i].poc;
    ++ref_cnt;
  }
  for (size_t i = 0; i < st_before_cnt; ++i) {
    pp.RefPicSetStCurrBefore[i] =
        static_cast<UCHAR>(dpb_to_ref[st_before_dpb[i]]);
  }
  for (size_t i = 0; i < st_after_cnt; ++i) {
    pp.RefPicSetStCurrAfter[i] =
        static_cast<UCHAR>(dpb_to_ref[st_after_dpb[i]]);
  }
  for (size_t i = 0; i < lt_curr_cnt; ++i) {
    pp.RefPicSetLtCurr[i] = static_cast<UCHAR>(dpb_to_ref[lt_curr_dpb[i]]);
  }

  pp.sps_max_dec_pic_buffering_minus1 = sps.max_dec_pic_buffering_minus1;
  pp.log2_min_luma_coding_block_size_minus3 =
      sps.log2_min_luma_coding_block_size_minus3;
  pp.log2_diff_max_min_luma_coding_block_size =
      sps.log2_diff_max_min_luma_coding_block_size;
  pp.log2_min_transform_block_size_minus2 =
      sps.log2_min_transform_block_size_minus2;
  pp.log2_diff_max_min_transform_block_size =
      sps.log2_diff_max_min_transform_block_size;
  pp.max_transform_hierarchy_depth_inter =
      sps.max_transform_hierarchy_depth_inter;
  pp.max_transform_hierarchy_depth_intra =
      sps.max_transform_hierarchy_depth_intra;
  pp.num_short_term_ref_pic_sets = sps.num_short_term_ref_pic_sets;
  pp.num_long_term_ref_pics_sps = sps.num_long_term_ref_pics_sps;
  pp.num_ref_idx_l0_default_active_minus1 =
      pps.num_ref_idx_l0_default_active_minus1;
  pp.num_ref_idx_l1_default_active_minus1 =
      pps.num_ref_idx_l1_default_active_minus1;
  pp.init_qp_minus26 = pps.init_qp_minus26;
  pp.ucNumDeltaPocsOfRefRpsIdx = num_delta_pocs_of_ref_rps;
  pp.wNumBitsForShortTermRPSInSlice = num_bits_st_rps_in_slice;

  pp.scaling_list_enabled_flag = sps.scaling_list_enabled_flag;
  pp.amp_enabled_flag = sps.amp_enabled_flag;
  pp.sample_adaptive_offset_enabled_flag =
      sps.sample_adaptive_offset_enabled_flag;
  pp.pcm_enabled_flag = sps.pcm_enabled_flag;
  pp.pcm_sample_bit_depth_luma_minus1 = sps.pcm_sample_bit_depth_luma_minus1;
  pp.pcm_sample_bit_depth_chroma_minus1 =
      sps.pcm_sample_bit_depth_chroma_minus1;
  pp.log2_min_pcm_luma_coding_block_size_minus3 =
      sps.log2_min_pcm_luma_coding_block_size_minus3;
  pp.log2_diff_max_min_pcm_luma_coding_block_size =
      sps.log2_diff_max_min_pcm_luma_coding_block_size;
  pp.pcm_loop_filter_disabled_flag = sps.pcm_loop_filter_disabled_flag;
  pp.long_term_ref_pics_present_flag = sps.long_term_ref_pics_present_flag;
  pp.sps_temporal_mvp_enabled_flag = sps.sps_temporal_mvp_enabled_flag;
  pp.strong_intra_smoothing_enabled_flag =
      sps.strong_intra_smoothing_enabled_flag;
  pp.dependent_slice_segments_enabled_flag =
      pps.dependent_slice_segments_enabled_flag;
  pp.output_flag_present_flag = pps.output_flag_present_flag;
  pp.num_extra_slice_header_bits = pps.num_extra_slice_header_bits;
  pp.sign_data_hiding_enabled_flag = pps.sign_data_hiding_enabled_flag;
  pp.cabac_init_present_flag = pps.cabac_init_present_flag;

  pp.constrained_intra_pred_flag = pps.constrained_intra_pred_flag;
  pp.transform_skip_enabled_flag = pps.transform_skip_enabled_flag;
  pp.cu_qp_delta_enabled_flag = pps.cu_qp_delta_enabled_flag;
  pp.pps_slice_chroma_qp_offsets_present_flag =
      pps.pps_slice_chroma_qp_offsets_present_flag;
  pp.weighted_pred_flag = pps.weighted_pred_flag;
  pp.weighted_bipred_flag = pps.weighted_bipred_flag;
  pp.transquant_bypass_enabled_flag = pps.transquant_bypass_enabled_flag;
  pp.tiles_enabled_flag = pps.tiles_enabled_flag;
  pp.entropy_coding_sync_enabled_flag = pps.entropy_coding_sync_enabled_flag;
  pp.uniform_spacing_flag = pps.uniform_spacing_flag;
  pp.loop_filter_across_tiles_enabled_flag =
      pps.loop_filter_across_tiles_enabled_flag;
  pp.pps_loop_filter_across_slices_enabled_flag =
      pps.pps_loop_filter_across_slices_enabled_flag;
  pp.deblocking_filter_override_enabled_flag =
      pps.deblocking_filter_override_enabled_flag;
  pp.pps_deblocking_filter_disabled_flag =
      pps.pps_deblocking_filter_disabled_flag;
  pp.lists_modification_present_flag = pps.lists_modification_present_flag;
  pp.slice_segment_header_extension_present_flag =
      pps.slice_segment_header_extension_present_flag;
  pp.IrapPicFlag = irap ? 1 : 0;
  pp.IdrPicFlag = idr ? 1 : 0;
  pp.IntraPicFlag = (slice_type == 2) ? 1 : 0;

  pp.pps_cb_qp_offset = pps.pps_cb_qp_offset;
  pp.pps_cr_qp_offset = pps.pps_cr_qp_offset;
  pp.num_tile_columns_minus1 = pps.num_tile_columns_minus1;
  pp.num_tile_rows_minus1 = pps.num_tile_rows_minus1;
  if (pps.tiles_enabled_flag) {
    const uint32_t ctb_log2 =
        min_cb_log2 + sps.log2_diff_max_min_luma_coding_block_size;
    const uint32_t ctb_size = 1u << ctb_log2;
    const uint32_t w_ctbs =
        (sps.pic_width_in_luma_samples + ctb_size - 1) / ctb_size;
    const uint32_t h_ctbs =
        (sps.pic_height_in_luma_samples + ctb_size - 1) / ctb_size;
    if (pps.uniform_spacing_flag) {
      const uint32_t nc = static_cast<uint32_t>(pps.num_tile_columns_minus1) + 1;
      const uint32_t nr = static_cast<uint32_t>(pps.num_tile_rows_minus1) + 1;
      for (uint32_t i = 0; i < pps.num_tile_columns_minus1 && i < 19; ++i) {
        pp.column_width_minus1[i] = static_cast<USHORT>(
            ((i + 1) * w_ctbs) / nc - (i * w_ctbs) / nc - 1);
      }
      for (uint32_t i = 0; i < pps.num_tile_rows_minus1 && i < 21; ++i) {
        pp.row_height_minus1[i] = static_cast<USHORT>(
            ((i + 1) * h_ctbs) / nr - (i * h_ctbs) / nr - 1);
      }
    } else {
      for (int i = 0; i < pps.num_tile_columns_minus1 && i < 19; ++i) {
        pp.column_width_minus1[i] = pps.column_width_minus1[i];
      }
      for (int i = 0; i < pps.num_tile_rows_minus1 && i < 21; ++i) {
        pp.row_height_minus1[i] = pps.row_height_minus1[i];
      }
    }
  }
  pp.diff_cu_qp_delta_depth = pps.diff_cu_qp_delta_depth;
  pp.pps_beta_offset_div2 = pps.pps_beta_offset_div2;
  pp.pps_tc_offset_div2 = pps.pps_tc_offset_div2;
  pp.log2_parallel_merge_level_minus2 = pps.log2_parallel_merge_level_minus2;
  pp.CurrPicOrderCntVal = poc;
  status_feedback_ = (status_feedback_ + 1u) & 0xFFFFu;
  if (status_feedback_ == 0) status_feedback_ = 1;
  pp.StatusReportFeedbackNumber = status_feedback_;

  hr = E_PENDING;
  for (int retry = 0; retry < 50; ++retry) {
    hr = video_context_->DecoderBeginFrame(decoder_.Get(),
                                           out_views_[curr_surf].Get(), 0,
                                           nullptr);
    if (hr != E_PENDING) break;
    YieldProcessor();
  }
  if (FAILED(hr)) return hr;

  D3D11_VIDEO_DECODER_BUFFER_DESC bufs[4]{};
  UINT num_bufs = 0;
  void* buf_ptr = nullptr;
  UINT buf_sz = 0;

  // 1. Picture parameters.
  const bool rext = sps.chroma_format_idc == 3;
  const UINT params_size = static_cast<UINT>(sizeof(pp) + (rext ? sizeof(RangeExtension) : 0u));
  hr = video_context_->GetDecoderBuffer(
      decoder_.Get(), D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS, &buf_sz,
      &buf_ptr);
  if (FAILED(hr) || buf_sz < params_size) {
    if (SUCCEEDED(hr)) {
      video_context_->ReleaseDecoderBuffer(
          decoder_.Get(), D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS);
    }
    video_context_->DecoderEndFrame(decoder_.Get());
    return FAILED(hr) ? hr : E_FAIL;
  }
  std::memcpy(buf_ptr, &pp, sizeof(pp));
  if (rext) {
    auto ext = pps.range;
    ext.flags |= sps.range_flags;
    std::memcpy(static_cast<uint8_t*>(buf_ptr) + sizeof(pp), &ext, sizeof(ext));
  }
  video_context_->ReleaseDecoderBuffer(
      decoder_.Get(), D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS);
  bufs[num_bufs].BufferType = D3D11_VIDEO_DECODER_BUFFER_PICTURE_PARAMETERS;
  bufs[num_bufs].DataSize = params_size;
  ++num_bufs;

  // 2. Inverse quantization matrix (scaling list) when enabled.
  if (sps.scaling_list_enabled_flag) {
    const ScalingList& sl =
        pps.scaling_list.present ? pps.scaling_list : sps.scaling_list;
    DXVA_Qmatrix_HEVC qm{};
    if (sl.present) {
      std::memcpy(qm.ucScalingLists0, sl.sl0, sizeof(qm.ucScalingLists0));
      std::memcpy(qm.ucScalingLists1, sl.sl1, sizeof(qm.ucScalingLists1));
      std::memcpy(qm.ucScalingLists2, sl.sl2, sizeof(qm.ucScalingLists2));
      std::memcpy(qm.ucScalingLists3, sl.sl3, sizeof(qm.ucScalingLists3));
      std::memcpy(qm.ucScalingListDCCoefSizeID2, sl.dc2,
                  sizeof(qm.ucScalingListDCCoefSizeID2));
      std::memcpy(qm.ucScalingListDCCoefSizeID3, sl.dc3,
                  sizeof(qm.ucScalingListDCCoefSizeID3));
    } else {
      FillDefaultScalingMatrices(qm);
    }
    hr = video_context_->GetDecoderBuffer(
        decoder_.Get(), D3D11_VIDEO_DECODER_BUFFER_INVERSE_QUANTIZATION_MATRIX,
        &buf_sz, &buf_ptr);
    if (SUCCEEDED(hr) && buf_sz >= sizeof(qm)) {
      std::memcpy(buf_ptr, &qm, sizeof(qm));
      video_context_->ReleaseDecoderBuffer(
          decoder_.Get(),
          D3D11_VIDEO_DECODER_BUFFER_INVERSE_QUANTIZATION_MATRIX);
      bufs[num_bufs].BufferType =
          D3D11_VIDEO_DECODER_BUFFER_INVERSE_QUANTIZATION_MATRIX;
      bufs[num_bufs].DataSize = sizeof(qm);
      ++num_bufs;
    } else if (SUCCEEDED(hr)) {
      video_context_->ReleaseDecoderBuffer(
          decoder_.Get(),
          D3D11_VIDEO_DECODER_BUFFER_INVERSE_QUANTIZATION_MATRIX);
    }
  }

  // 3. Slice control (short format).
  slice_ctrl_scratch_.resize(slices_scratch_.size());
  size_t total_bs = 0;
  for (size_t i = 0; i < slices_scratch_.size(); ++i) {
    slice_ctrl_scratch_[i].BSNALunitDataLocation = static_cast<UINT>(total_bs);
    slice_ctrl_scratch_[i].SliceBytesInBuffer =
        static_cast<UINT>(3 + slices_scratch_[i].len);
    slice_ctrl_scratch_[i].wBadSliceChopping = 0;
    total_bs += 3 + slices_scratch_[i].len;
  }
  const size_t padded_bs = (total_bs + 127u) & ~size_t(127);
  if (padded_bs > total_bs) {
    slice_ctrl_scratch_.back().SliceBytesInBuffer +=
        static_cast<UINT>(padded_bs - total_bs);
  }
  const size_t slice_ctrl_bytes =
      slice_ctrl_scratch_.size() * sizeof(DXVA_Slice_HEVC_Short);

  hr = video_context_->GetDecoderBuffer(
      decoder_.Get(), D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL, &buf_sz,
      &buf_ptr);
  if (FAILED(hr) || buf_sz < slice_ctrl_bytes) {
    if (SUCCEEDED(hr)) {
      video_context_->ReleaseDecoderBuffer(
          decoder_.Get(), D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL);
    }
    video_context_->DecoderEndFrame(decoder_.Get());
    return FAILED(hr) ? hr : E_FAIL;
  }
  std::memcpy(buf_ptr, slice_ctrl_scratch_.data(), slice_ctrl_bytes);
  video_context_->ReleaseDecoderBuffer(
      decoder_.Get(), D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL);
  bufs[num_bufs].BufferType = D3D11_VIDEO_DECODER_BUFFER_SLICE_CONTROL;
  bufs[num_bufs].DataSize = static_cast<UINT>(slice_ctrl_bytes);
  bufs[num_bufs].NumMBsInBuffer = static_cast<UINT>(slices_scratch_.size());
  ++num_bufs;

  // 4. Bitstream buffer (each slice prefixed by 00 00 01, 128-byte padded).
  hr = video_context_->GetDecoderBuffer(
      decoder_.Get(), D3D11_VIDEO_DECODER_BUFFER_BITSTREAM, &buf_sz, &buf_ptr);
  if (FAILED(hr) || buf_sz < padded_bs) {
    if (SUCCEEDED(hr)) {
      video_context_->ReleaseDecoderBuffer(
          decoder_.Get(), D3D11_VIDEO_DECODER_BUFFER_BITSTREAM);
    }
    video_context_->DecoderEndFrame(decoder_.Get());
    return FAILED(hr) ? hr : E_OUTOFMEMORY;
  }
  uint8_t* dst = static_cast<uint8_t*>(buf_ptr);
  for (size_t i = 0; i < slices_scratch_.size(); ++i) {
    dst[0] = 0;
    dst[1] = 0;
    dst[2] = 1;
    std::memcpy(dst + 3, slices_scratch_[i].ptr, slices_scratch_[i].len);
    dst += 3 + slices_scratch_[i].len;
  }
  if (padded_bs > total_bs) {
    std::memset(dst, 0, padded_bs - total_bs);
  }
  video_context_->ReleaseDecoderBuffer(decoder_.Get(),
                                       D3D11_VIDEO_DECODER_BUFFER_BITSTREAM);
  bufs[num_bufs].BufferType = D3D11_VIDEO_DECODER_BUFFER_BITSTREAM;
  bufs[num_bufs].DataSize = static_cast<UINT>(padded_bs);
  ++num_bufs;

  hr = video_context_->SubmitDecoderBuffers(decoder_.Get(), num_bufs, bufs);
  const HRESULT hr_end = video_context_->DecoderEndFrame(decoder_.Get());
  if (FAILED(hr)) return hr;
  if (FAILED(hr_end)) return hr_end;

  for (int i = 0; i < 16; ++i) {
    if (!dpb_[i].in_use) {
      dpb_[i] = {true, false, poc, curr_surf};
      break;
    }
  }
  have_sync_ = true;
  if (cra_recover) {
    cra_skip_rasl_ = true;
  } else if (idr) {
    cra_skip_rasl_ = false;
  }
  ++frame_out_count_;

  out.texture = dec_array_.Get();
  out.subresource = curr_surf;
  out.width = sps.DisplayWidth();
  out.height = sps.DisplayHeight();
  out.crop_x = sps.CropX();
  out.crop_y = sps.CropY();
  out.color = sps.color;
  return S_OK;
}

HRESULT NativeD3D11HevcDecoder::Read444(const DecodedSurface& surface,
                                        uint8_t* const planes[], const int strides[]) {
  if (!staging_444_) {
    D3D11_TEXTURE2D_DESC desc{};
    surface.texture->GetDesc(&desc);
    desc.ArraySize = 1;
    desc.Usage = D3D11_USAGE_STAGING;
    desc.BindFlags = 0;
    desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
    HRESULT hr = device_->CreateTexture2D(&desc, nullptr, &staging_444_);
    if (FAILED(hr)) return hr;
  }
  context_->CopySubresourceRegion(staging_444_.Get(), 0, 0, 0, 0, surface.texture,
                                  surface.subresource, nullptr);
  D3D11_MAPPED_SUBRESOURCE map{};
  const HRESULT hr = context_->Map(staging_444_.Get(), 0, D3D11_MAP_READ, 0, &map);
  if (FAILED(hr)) return hr;
  const auto* pixels = static_cast<const uint8_t*>(map.pData) +
                       size_t(surface.crop_y) * map.RowPitch + surface.crop_x * 4;
  const int width = static_cast<int>(surface.width);
  i444_detail::ForRows(width, static_cast<int>(surface.height), [&](int begin, int end) {
    for (int row = begin; row < end; ++row) {
      const auto* src = pixels + size_t(row) * map.RowPitch;
      auto* y = planes[0] + row * strides[0];
      auto* u = planes[1] + row * strides[1];
      auto* v = planes[2] + row * strides[2];
      if (format_ == DXGI_FORMAT_AYUV) {
        // DXGI AYUV is stored V,U,Y,A in little-endian byte order.
        for (int x = 0; x < width; ++x) {
          y[x] = src[4 * x + 2];
          u[x] = src[4 * x + 1];
          v[x] = src[4 * x];
        }
      } else {
        // Y410 is U:10, Y:10, V:10, A:2 from least to most significant.
        for (int x = 0; x < width; ++x) {
          uint32_t pixel;
          std::memcpy(&pixel, src + x * 4, sizeof(pixel));
          reinterpret_cast<uint16_t*>(y)[x] = static_cast<uint16_t>((pixel >> 10) & 1023);
          reinterpret_cast<uint16_t*>(u)[x] = static_cast<uint16_t>(pixel & 1023);
          reinterpret_cast<uint16_t*>(v)[x] = static_cast<uint16_t>((pixel >> 20) & 1023);
        }
      }
    }
  });
  context_->Unmap(staging_444_.Get(), 0);
  return S_OK;
}

}  // namespace minirtc

#endif  // _WIN32
