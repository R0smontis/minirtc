#ifndef _D3D11_HEVC_DECODER_H_
#define _D3D11_HEVC_DECODER_H_

#ifdef _WIN32

#include <d3d11.h>
#include <dxva.h>
#include <wrl/client.h>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "sdr_color.h"

struct MiniRtcNativeVideoFrame;

namespace minirtc {

// Native D3D11VA HEVC Main and Range Extensions decoder operating directly on
// ID3D11VideoDevice / ID3D11VideoContext. Requires no Microsoft Store HEVC
// Video Extension, no Media Foundation apartment, and no vendor SDK.
class NativeD3D11HevcDecoder {
 public:
  struct DecodedSurface {
    ID3D11Texture2D* texture = nullptr;
    UINT subresource = 0;
    UINT width = 0;
    UINT height = 0;
    UINT crop_x = 0;
    UINT crop_y = 0;
    SdrColor color{};
  };

  NativeD3D11HevcDecoder() = default;
  ~NativeD3D11HevcDecoder();

  NativeD3D11HevcDecoder(const NativeD3D11HevcDecoder&) = delete;
  NativeD3D11HevcDecoder& operator=(const NativeD3D11HevcDecoder&) = delete;

  // Verifies the device exposes D3D11_DECODER_PROFILE_HEVC_VLD_MAIN with NV12
  // output and raw-bitstream DXVA config (ConfigBitstreamRaw == 2 or 1).
  static bool IsDeviceSupported(ID3D11Device* device);

  HRESULT Init(ID3D11Device* device, ID3D11DeviceContext* context);
  // RExt uses a separate device/session so the Main decoder and its NV12
  // presentation resources survive a temporary full-chroma stream.
  HRESULT Init444(int bit_depth, UINT width, UINT height);
  HRESULT Read444(const DecodedSurface& surface, uint8_t* const planes[], const int strides[]);
  // Borrowed until the next decode. Retaining pins the output, never the DPB.
  const MiniRtcNativeVideoFrame* Convert444(const DecodedSurface& surface);
  void Reset();
  bool HasSynced() const { return have_sync_; }

  // Returns true if decoding this access unit would require creating or
  // resizing the ID3D11VideoDecoder (slow GPU allocation; callers on an RTP
  // thread should hand off to the decode worker queue).
  bool NeedsRebuild(const uint8_t* au, size_t au_size) const;

  // Decodes one Annex-B HEVC access unit into an internal DPB texture array
  // slice. The returned surface remains valid until the next Decode() or
  // Reset() call (callers immediately copy or VideoProcessorBlt out of it).
  // Returns S_OK when a frame was produced (out.texture != nullptr),
  // S_FALSE if the AU carried only parameter sets / non-VCL NALUs, or an
  // error HRESULT on invalid stream / missing reference / D3D11 failure.
  HRESULT Decode(const uint8_t* au, size_t au_size, DecodedSurface& out);
  struct ShortTermRps {
    uint8_t num_negative_pics = 0;
    uint8_t num_positive_pics = 0;
    uint8_t num_delta_pocs = 0;
    int32_t delta_poc[16]{};
    uint8_t used[16]{};
  };

  struct ScalingList {
    bool present = false;
    uint8_t sl0[6][16]{};
    uint8_t sl1[6][64]{};
    uint8_t sl2[6][64]{};
    uint8_t sl3[2][64]{};
    uint8_t dc2[6]{};
    uint8_t dc3[2]{};
  };

 private:
  struct Sps {
    bool valid = false;
    uint8_t id = 0;
    uint8_t max_sub_layers_minus1 = 0;
    uint8_t chroma_format_idc = 1;
    uint8_t separate_colour_plane_flag = 0;
    uint32_t pic_width_in_luma_samples = 0;
    uint32_t pic_height_in_luma_samples = 0;
    uint32_t conf_win_left = 0;
    uint32_t conf_win_right = 0;
    uint32_t conf_win_top = 0;
    uint32_t conf_win_bottom = 0;
    uint8_t bit_depth_luma_minus8 = 0;
    uint8_t bit_depth_chroma_minus8 = 0;
    uint8_t log2_max_pic_order_cnt_lsb_minus4 = 0;
    uint8_t max_dec_pic_buffering_minus1 = 0;
    uint8_t max_num_reorder_pics = 0;
    uint8_t log2_min_luma_coding_block_size_minus3 = 0;
    uint8_t log2_diff_max_min_luma_coding_block_size = 0;
    uint8_t log2_min_transform_block_size_minus2 = 0;
    uint8_t log2_diff_max_min_transform_block_size = 0;
    uint8_t max_transform_hierarchy_depth_inter = 0;
    uint8_t max_transform_hierarchy_depth_intra = 0;
    uint8_t scaling_list_enabled_flag = 0;
    ScalingList scaling_list{};
    uint8_t amp_enabled_flag = 0;
    uint8_t sample_adaptive_offset_enabled_flag = 0;
    uint8_t pcm_enabled_flag = 0;
    uint8_t pcm_sample_bit_depth_luma_minus1 = 0;
    uint8_t pcm_sample_bit_depth_chroma_minus1 = 0;
    uint8_t log2_min_pcm_luma_coding_block_size_minus3 = 0;
    uint8_t log2_diff_max_min_pcm_luma_coding_block_size = 0;
    uint8_t pcm_loop_filter_disabled_flag = 0;
    uint8_t num_short_term_ref_pic_sets = 0;
    ShortTermRps st_rps[65]{};
    uint8_t long_term_ref_pics_present_flag = 0;
    uint8_t num_long_term_ref_pics_sps = 0;
    uint32_t lt_ref_pic_poc_lsb_sps[32]{};
    uint8_t used_by_curr_pic_lt_sps_flag[32]{};
    uint8_t sps_temporal_mvp_enabled_flag = 0;
    uint8_t strong_intra_smoothing_enabled_flag = 0;
    uint16_t range_flags = 0;
    SdrColor color{};

    uint32_t CropX() const;
    uint32_t CropY() const;
    uint32_t DisplayWidth() const;
    uint32_t DisplayHeight() const;
  };

  // Packed suffix of DXVA_PicParams_HEVC_RangeExt. Some SDKs have the
  // original HEVC structs but omit this extension and the two profile GUIDs.
#pragma pack(push, 1)
  struct RangeExtension {
    uint16_t flags;
    uint8_t diff_cu_chroma_qp_offset_depth;
    uint8_t log2_sao_offset_scale_luma;
    uint8_t log2_sao_offset_scale_chroma;
    uint8_t log2_max_transform_skip_block_size_minus2;
    int8_t cb_qp_offset_list[6];
    int8_t cr_qp_offset_list[6];
    uint8_t chroma_qp_offset_list_len_minus1;
    uint16_t reserved;
  };
#pragma pack(pop)
  static_assert(sizeof(RangeExtension) == 21);

  struct Pps {
    bool valid = false;
    uint8_t id = 0;
    uint8_t sps_id = 0;
    uint8_t dependent_slice_segments_enabled_flag = 0;
    uint8_t output_flag_present_flag = 0;
    uint8_t num_extra_slice_header_bits = 0;
    uint8_t sign_data_hiding_enabled_flag = 0;
    uint8_t cabac_init_present_flag = 0;
    uint8_t num_ref_idx_l0_default_active_minus1 = 0;
    uint8_t num_ref_idx_l1_default_active_minus1 = 0;
    int8_t init_qp_minus26 = 0;
    uint8_t constrained_intra_pred_flag = 0;
    uint8_t transform_skip_enabled_flag = 0;
    uint8_t cu_qp_delta_enabled_flag = 0;
    uint8_t diff_cu_qp_delta_depth = 0;
    int8_t pps_cb_qp_offset = 0;
    int8_t pps_cr_qp_offset = 0;
    uint8_t pps_slice_chroma_qp_offsets_present_flag = 0;
    uint8_t weighted_pred_flag = 0;
    uint8_t weighted_bipred_flag = 0;
    uint8_t transquant_bypass_enabled_flag = 0;
    uint8_t tiles_enabled_flag = 0;
    uint8_t entropy_coding_sync_enabled_flag = 0;
    uint8_t num_tile_columns_minus1 = 0;
    uint8_t num_tile_rows_minus1 = 0;
    uint8_t uniform_spacing_flag = 1;
    uint16_t column_width_minus1[19]{};
    uint16_t row_height_minus1[21]{};
    uint8_t loop_filter_across_tiles_enabled_flag = 1;
    uint8_t pps_loop_filter_across_slices_enabled_flag = 0;
    uint8_t deblocking_filter_override_enabled_flag = 0;
    uint8_t pps_deblocking_filter_disabled_flag = 0;
    int8_t pps_beta_offset_div2 = 0;
    int8_t pps_tc_offset_div2 = 0;
    ScalingList scaling_list{};
    uint8_t lists_modification_present_flag = 0;
    uint8_t log2_parallel_merge_level_minus2 = 0;
    uint8_t slice_segment_header_extension_present_flag = 0;
    RangeExtension range{};
  };

  struct DpbEntry {
    bool in_use = false;
    bool is_long_term = false;
    int32_t poc = 0;
    uint8_t surface_idx = 0xFF;
  };

  struct NalSpan {
    const uint8_t* ptr = nullptr;
    size_t len = 0;
    uint8_t type = 0;
    uint8_t tid = 0;
  };

  static bool ParseSps(const uint8_t* nal, size_t len, Sps& out,
                       std::vector<uint8_t>& rbsp);
  static bool ParsePps(const uint8_t* nal, size_t len, Pps& out,
                       std::vector<uint8_t>& rbsp);

  HRESULT EnsureDecoder(const Sps& sps);

  Microsoft::WRL::ComPtr<ID3D11Device> device_;
  Microsoft::WRL::ComPtr<ID3D11DeviceContext> context_;
  Microsoft::WRL::ComPtr<ID3D11VideoDevice> video_device_;
  Microsoft::WRL::ComPtr<ID3D11VideoContext> video_context_;
  Microsoft::WRL::ComPtr<ID3D11VideoDecoder> decoder_;
  Microsoft::WRL::ComPtr<ID3D11Texture2D> dec_array_;
  Microsoft::WRL::ComPtr<ID3D11Texture2D> staging_444_;
  struct Output444;
  std::shared_ptr<Output444> output_444_;
  bool gpu_444_disabled_ = false;
  GUID profile_ = D3D11_DECODER_PROFILE_HEVC_VLD_MAIN;
  DXGI_FORMAT format_ = DXGI_FORMAT_NV12;
  std::vector<Microsoft::WRL::ComPtr<ID3D11VideoDecoderOutputView>> out_views_;

  Sps sps_map_[16]{};
  Pps pps_map_[64]{};
  DpbEntry dpb_[16]{};
  int32_t prev_tid0_poc_lsb_ = 0;
  int32_t prev_tid0_poc_msb_ = 0;
  bool have_sync_ = false;
  bool cra_skip_rasl_ = false;
  uint32_t coded_w_ = 0;
  uint32_t coded_h_ = 0;
  uint32_t status_feedback_ = 0;
  uint32_t frame_out_count_ = 0;
  uint8_t surface_count_ = 16;

  // Reusable scratch buffers to keep hot-path Decode() allocation-free.
  std::vector<uint8_t> rbsp_scratch_;
  std::vector<NalSpan> slices_scratch_;
  std::vector<DXVA_Slice_HEVC_Short> slice_ctrl_scratch_;
};

}  // namespace minirtc

#endif  // _WIN32
#endif  // _D3D11_HEVC_DECODER_H_
