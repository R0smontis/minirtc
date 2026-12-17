#include "nvidia_video_encoder.h"

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <limits>

#include "hevc_sps_chroma.h"
#include "log.h"
#include "video_encoder_factory.h"
#if USE_CUDA
#include "nvcodec_common.h"
#include "video/hevc/desktop_hevc.h"
#endif
#ifdef _WIN32
#include "nv_encoder_d3d11.h"
#endif

// #define SAVE_RECEIVED_NV12_STREAM
// #define SAVE_ENCODED_H264_STREAM

namespace minirtc {
namespace {
uint32_t EnvUintOrDefault(const char* name, uint32_t fallback) {
#ifdef _MSC_VER
  char* buf = nullptr;
  size_t len = 0;
  if (_dupenv_s(&buf, &len, name) != 0 || !buf) return fallback;
  char* end = nullptr;
  const unsigned long val = std::strtoul(buf, &end, 10);
  const bool valid = end != buf;
  std::free(buf);
  return valid ? static_cast<uint32_t>(val) : fallback;
#else
  const char* v = std::getenv(name);
  if (!v) return fallback;
  char* end = nullptr;
  const unsigned long val = std::strtoul(v, &end, 10);
  return end != v ? static_cast<uint32_t>(val) : fallback;
#endif
}

uint32_t ComputeVbvBits(uint32_t bitrate_bps, uint32_t fps, uint32_t vbv_ms) {
  if (vbv_ms == 0 || bitrate_bps == 0) return 0;
  const uint64_t per_frame = fps > 0 ? (bitrate_bps / fps) : bitrate_bps;
  const uint64_t window = (static_cast<uint64_t>(bitrate_bps) * vbv_ms) / 1000u;
  const uint64_t vbv = std::max(per_frame, window);
  return static_cast<uint32_t>(
      std::min<uint64_t>(vbv, std::numeric_limits<uint32_t>::max()));
}

void ApplyDefaultQpBounds(NV_ENC_RC_PARAMS& rc, bool crisp_refresh) {
  rc.enableMinQP = 1;
  rc.enableMaxQP = 1;
  rc.minQP.qpIntra = 12;
  rc.minQP.qpInterP = 14;
  rc.minQP.qpInterB = 16;
  if (crisp_refresh) {
    rc.maxQP.qpIntra = 24;
    rc.maxQP.qpInterP = 26;
    rc.maxQP.qpInterB = 28;
  } else {
    rc.maxQP.qpIntra = 40;
    rc.maxQP.qpInterP = 42;
    rc.maxQP.qpInterB = 45;
  }
}
}  // namespace

#if defined(MINIRTC_HEVC_CUDA_INPUT)
std::shared_ptr<MediaCodec> OpenCudaHevc444Encoder(std::shared_ptr<SystemClock> clock,
                                                   const MediaCodecConfig& config) {
  auto encoder = std::make_shared<NvidiaVideoEncoder>(std::move(clock), VideoCodecType::H265);
  if (encoder->Init(config) != 0) return nullptr;
  return encoder;
}
#endif

std::string NvidiaVideoEncoder::GetEncoderName() const {
#ifdef _WIN32
  if (auto fallback = std::atomic_load(&fallback_)) return fallback->GetEncoderName();
#endif
  if (buffer_format_ == NV_ENC_BUFFER_FORMAT_YUV444) return "NVENC (H.265 4:4:4)";
  return codec_guid_ == NV_ENC_CODEC_HEVC_GUID ? "NVENC (H.265)" : "NVENC (H.264)";
}

bool NvidiaVideoEncoder::IsSupported(VideoCodecType codec) {
  const auto probe = [](VideoCodecType type) {
#ifdef _WIN32
    try {
      auto encoder = NvEncoderD3D11::Create(1920, 1080);
      const auto guid = type == VideoCodecType::H265 ? NV_ENC_CODEC_HEVC_GUID
                                                     : NV_ENC_CODEC_H264_GUID;
      if (encoder && encoder->GetCapabilityValue(guid, NV_ENC_CAPS_WIDTH_MAX) >= 1920 &&
          encoder->GetCapabilityValue(guid, NV_ENC_CAPS_HEIGHT_MAX) >= 1080)
        return true;
    } catch (const NVENCException& error) {
      LOG_DEBUG("D3D11 NVENC capability query failed: {}", error.what());
    }
#endif
#if USE_CUDA
    return type == VideoCodecType::H265 ? CheckIsCudaHevcEncodeSupported()
                                        : CheckIsCudaEncodeSupported();
#else
    return false;
#endif
  };
  if (codec == VideoCodecType::H264) {
    static const bool h264 = probe(VideoCodecType::H264);
    return h264;
  }
  if (codec == VideoCodecType::H265) {
    static const bool hevc = probe(VideoCodecType::H265);
    return hevc;
  }
  return false;
}

NvidiaVideoEncoder::NvidiaVideoEncoder(std::shared_ptr<SystemClock> clock,
                                     VideoCodecType codec)
    : clock_(std::move(clock)),
      codec_guid_(codec == VideoCodecType::H265 ? NV_ENC_CODEC_HEVC_GUID
                                                : NV_ENC_CODEC_H264_GUID) {}
NvidiaVideoEncoder::~NvidiaVideoEncoder() {
#ifdef SAVE_RECEIVED_NV12_STREAM
  if (file_nv12_) {
    fflush(file_nv12_);
    fclose(file_nv12_);
    file_nv12_ = nullptr;
  }
#endif

#ifdef SAVE_ENCODED_H264_STREAM
  if (file_h264_) {
    fflush(file_h264_);
    fclose(file_h264_);
    file_h264_ = nullptr;
  }
#endif

  if (nv12_data_) {
    free(nv12_data_);
    nv12_data_ = nullptr;
  }

  ReleaseEncoderResources();
}

void NvidiaVideoEncoder::ReleaseEncoderResources() {
#if SPDLOG_ACTIVE_LEVEL <= SPDLOG_LEVEL_DEBUG
  last_upload_us_.store(-1, std::memory_order_relaxed);
#endif
  if (encoder_) {
    encoder_->DestroyEncoder();
    delete encoder_;
    encoder_ = nullptr;
#ifdef _WIN32
    directx_ = nullptr;
#endif
  }

#if USE_CUDA
  if (cuda_context_) {
    cuCtxDestroy_ld(cuda_context_);
    cuda_context_ = nullptr;
  }
#endif
}

int NvidiaVideoEncoder::Init(const MediaCodecConfig& config) {
  initial_config_ = config;
  if (codec_guid_ == NV_ENC_CODEC_HEVC_GUID &&
      config.video_chroma_format == MiniRtcVideoChromaFormat::Yuv444) {
    // D3D11 only registers NV12 textures. Native planar input is a CUDA
    // resource; desktop HEVC retains the FFmpeg path on SDK-free builds.
    buffer_format_ = NV_ENC_BUFFER_FORMAT_YUV444;
    return InitBackend(config, false);
  }
#ifdef _WIN32
  const int directx = InitBackend(config, true);
  if (directx == 0 || !USE_CUDA) return directx;
#endif
  return InitBackend(config, false);
}

int NvidiaVideoEncoder::InitBackend(const MediaCodecConfig& config,
                                    [[maybe_unused]] bool use_directx) {
  frame_width_ = config.init_width;
  frame_height_ = config.init_height;
  key_frame_interval_ = config.key_frame_interval;
  max_bitrate_ = config.max_bitrate;
  average_bitrate_ = ClampEncoderTargetBitrate(
      config.average_bitrate, static_cast<int>(max_bitrate_));
  max_fps_ = config.max_frame_rate;
  min_fps_ = config.min_frame_rate;
  // Always the fastest preset with the ultra-low-latency tuning. The preset is
  // not a latency/quality dial we can afford to move: P7 (the tier that a
  // resolution-preferring degradation setting used to select) is tuned for
  // offline transcoding and measured 19 ms inside EncodeFrame for a single 4K
  // frame on an RTX 3070, against a 16.7 ms budget at 60 fps, which cost a
  // quarter of the captured frames at encode-queue admission. Quality is traded
  // through bitrate and QP instead, which is the knob that matches the real
  // constraint, and screen content gains little from the slower tiers anyway.
  preset_guid_ = NV_ENC_PRESET_P1_GUID;
  tuning_info_ = NV_ENC_TUNING_INFO::NV_ENC_TUNING_INFO_ULTRA_LOW_LATENCY;

  try {
#ifdef _WIN32
    if (use_directx) {
      directx_ = NvEncoderD3D11::Create(frame_width_, frame_height_).release();
      if (!directx_) return -1;
      encoder_ = directx_;
    } else
#endif
    {
#if USE_CUDA
      if (LoadNvEncodeApi() != 0) return -1;
      if (!CudaInitializer::Init()) return -1;
      int num_of_gpu = 0;
      if (cuDeviceGetCount_ld(&num_of_gpu) != CUDA_SUCCESS) return -1;
      if (index_of_gpu_ < 0 || index_of_gpu_ >= num_of_gpu) {
        LOG_ERROR("CUDA device {} unavailable ({} devices)", index_of_gpu_, num_of_gpu);
        return -1;
      }

      if (cuDeviceGet_ld(&cuda_device_, index_of_gpu_) != CUDA_SUCCESS) return -1;
      char device_name[80]{};
      cuDeviceGetName_ld(device_name, sizeof(device_name), cuda_device_);
      LOG_INFO("{} using [{}], preset P1, ultra-low latency", GetEncoderName(), device_name);
      // Use CU_CTX_SCHED_YIELD (0x02) so the CUDA encoder context does not
      // busy-spin CPU cores needed by DXGI capture and 3D games under load.
      if (cuCtxCreate_ld(&cuda_context_, 0x02, cuda_device_) != CUDA_SUCCESS) return -1;
#ifdef _WIN32
      SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);
#endif

      encoder_ = new NvEncoderCuda(cuda_context_, frame_width_, frame_height_,
                                   buffer_format_, 0, false, false);
#else
      return -1;
#endif
    }

    NV_ENC_INITIALIZE_PARAMS init_params = {};
    NV_ENC_CONFIG encodeConfig = {};
    init_params.version = encoder_->InitializeParamsStructVersion();
    encodeConfig.version = encoder_->ConfigStructVersion();
    init_params.encodeConfig = &encodeConfig;
    encoder_->CreateDefaultEncoderParams(&init_params, codec_guid_,
                                         preset_guid_, tuning_info_);

    frame_width_max_ = encoder_->GetCapabilityValue(codec_guid_,
                                                    NV_ENC_CAPS_WIDTH_MAX);
    frame_height_max_ = encoder_->GetCapabilityValue(codec_guid_,
                                                     NV_ENC_CAPS_HEIGHT_MAX);
    // frame_width_min_ = encoder_->GetCapabilityValue(codec_guid_,
    //                                                 NV_ENC_CAPS_WIDTH_MIN);
    // frame_height_min_ = encoder_->GetCapabilityValue(codec_guid_,
    //                                                  NV_ENC_CAPS_HEIGHT_MIN);
    encode_level_max_ = encoder_->GetCapabilityValue(codec_guid_,
                                                     NV_ENC_CAPS_LEVEL_MAX);
    encode_level_min_ = encoder_->GetCapabilityValue(codec_guid_,
                                                     NV_ENC_CAPS_LEVEL_MIN);
    support_dynamic_resolution_ = encoder_->GetCapabilityValue(
        codec_guid_, NV_ENC_CAPS_SUPPORT_DYN_RES_CHANGE);
    support_dynamic_bitrate_ = encoder_->GetCapabilityValue(
        codec_guid_, NV_ENC_CAPS_SUPPORT_DYN_BITRATE_CHANGE);

    init_params.encodeWidth = frame_width_;
    init_params.encodeHeight = frame_height_;
    init_params.frameRateNum = max_fps_;
    init_params.frameRateDen = 1;
    // must set max encode width and height otherwise will get crash when try to
    // reconfigure the resolution
    init_params.maxEncodeWidth = frame_width_max_;
    init_params.maxEncodeHeight = frame_height_max_;
    const bool planar = buffer_format_ == NV_ENC_BUFFER_FORMAT_YUV444;
    if (planar) {
      if (!encoder_->GetCapabilityValue(codec_guid_, NV_ENC_CAPS_SUPPORT_YUV444_ENCODE)) {
        ReleaseEncoderResources();
        return -1;
      }
      // DesktopHevcEncoder reopens on resize. Avoid reserving three full
      // planes at the device maximum dimensions for every peer.
      init_params.maxEncodeWidth = frame_width_;
      init_params.maxEncodeHeight = frame_height_;
    }
#ifdef _WIN32
    if (directx_) {
      // NVENC reserves driver surfaces for this envelope, irrespective of the
      // size of the registered input texture. Grow it only for a larger source.
      init_params.maxEncodeWidth = frame_width_;
      init_params.maxEncodeHeight = frame_height_;
    }
      // Keep NVIDIA's native Windows D3D11 async completion event enabled by
      // default (RTX 5080 benchmark measured lower avg/p95 vs sync lock).
      // MINIRTC_NVENC_ASYNC=0 forces synchronous nvEncLockBitstream for A/B.
      if (EnvUintOrDefault("MINIRTC_NVENC_ASYNC", 1) == 0) {
        init_params.enableEncodeAsync = 0;
      }
      diag_enabled_ = EnvUintOrDefault("FARLINK_FRAME_DIAGNOSTICS", 0) != 0;
      diag_frames_ = 0;
      diag_upload_us_sum_ = 0;
      diag_encode_us_sum_ = 0;
      diag_bytes_sum_ = 0;
      diag_last_log_ms_ = clock_ ? clock_->CurrentTimeMs() : 0;
#endif
    // init_params.darWidth = init_params.encodeWidth;
    // init_params.darHeight = init_params.encodeHeight;

    const bool desktop = initial_config_.video_content_type ==
                         MiniRtcVideoContentType::ScreenContent;
    vbv_ms_ = desktop ? EnvUintOrDefault("MINIRTC_NVENC_VBV_MS", 50) : 0;
    refresh_frames_remaining_ = 0;
    refresh_pending_.store(false, std::memory_order_relaxed);
    encodeConfig.gopLength =
        desktop ? NVENC_INFINITE_GOPLENGTH : key_frame_interval_;
    encodeConfig.frameIntervalP = 1;
    encodeConfig.rcParams.rateControlMode = NV_ENC_PARAMS_RC_CBR;
    const bool single_pass = planar || initial_config_.UseDesktopRealtimeRateControl();
    if (desktop) {
      encodeConfig.rcParams.multiPass = single_pass ? NV_ENC_MULTI_PASS_DISABLED
                                                   : NV_ENC_TWO_PASS_QUARTER_RESOLUTION;
      LOG_INFO("{}: {} for desktop {}x{} at {} fps (vbv={}ms)", GetEncoderName(),
               single_pass ? "single-pass CBR" : "two-pass CBR (quarter resolution)",
               frame_width_, frame_height_, max_fps_, vbv_ms_);
    }
    encodeConfig.rcParams.enableAQ = single_pass ? 0 : 1;
    encodeConfig.rcParams.aqStrength = single_pass ? 0 : 8;
    encodeConfig.rcParams.enableTemporalAQ = !single_pass &&
        encoder_->GetCapabilityValue(codec_guid_, NV_ENC_CAPS_SUPPORT_TEMPORAL_AQ) != 0;
    ApplyDefaultQpBounds(encodeConfig.rcParams, false);

    encodeConfig.rcParams.averageBitRate = average_bitrate_;
    encodeConfig.rcParams.maxBitRate = average_bitrate_;
    const uint32_t vbv_bits =
        ComputeVbvBits(average_bitrate_, max_fps_, vbv_ms_);
    encodeConfig.rcParams.vbvBufferSize = vbv_bits;
    encodeConfig.rcParams.vbvInitialDelay = vbv_bits;
    encodeConfig.rcParams.enableLookahead = 0;
    if (codec_guid_ == NV_ENC_CODEC_HEVC_GUID) {
      auto& hevc = encodeConfig.encodeCodecConfig.hevcConfig;
      encodeConfig.profileGUID = planar ? NV_ENC_HEVC_PROFILE_FREXT_GUID : NV_ENC_HEVC_PROFILE_MAIN_GUID;
      hevc.chromaFormatIDC = planar ? 3 : 1;
      if (encoder_->SupportsSplitEncode()) {
        hevc.reserved3 = 0;
        hevc.inputBitDepth = NV_ENC_BIT_DEPTH_8;
        hevc.outputBitDepth = NV_ENC_BIT_DEPTH_8;
        const int num_engines = encoder_->GetCapabilityValue(
            codec_guid_, NV_ENC_CAPS_NUM_ENCODER_ENGINES);
        if (!planar && num_engines >= 2 &&
            EnvUintOrDefault("MINIRTC_NVENC_SPLIT_ENCODE", 1) != 0) {
          init_params.splitEncodeMode = NV_ENC_SPLIT_AUTO_FORCED_MODE;
          LOG_INFO(
              "{}: multi-NVENC split-frame enabled (engines={}, mode=AUTO_FORCED)",
              GetEncoderName(), num_engines);
        }
      } else {
        hevc.reserved3 = 0;
        hevc.inputBitDepth = NV_ENC_BIT_DEPTH_INVALID;
        hevc.outputBitDepth = NV_ENC_BIT_DEPTH_INVALID;
      }
      hevc.idrPeriod = encodeConfig.gopLength;
      hevc.disableSPSPPS = 0;
      hevc.repeatSPSPPS = 1;
      hevc.outputAUD = 1;
      // I444 is full-range BT.709, NV12 is limited-range BT.601.
      auto& vui = hevc.hevcVUIParameters;
      vui.videoSignalTypePresentFlag = 1;
      vui.videoFormat = NV_ENC_VUI_VIDEO_FORMAT_UNSPECIFIED;
      vui.videoFullRangeFlag = planar ? 1 : 0;
      vui.colourDescriptionPresentFlag = 1;
      vui.colourPrimaries = NV_ENC_VUI_COLOR_PRIMARIES_BT709;
      vui.transferCharacteristics = NV_ENC_VUI_TRANSFER_CHARACTERISTIC_BT709;
      vui.colourMatrix = planar ? NV_ENC_VUI_MATRIX_COEFFS_BT709 : NV_ENC_VUI_MATRIX_COEFFS_SMPTE170M;
    } else {
      auto& h264 = encodeConfig.encodeCodecConfig.h264Config;
      h264.idrPeriod = encodeConfig.gopLength;
      h264.level = NV_ENC_LEVEL_AUTOSELECT;
      h264.disableSPSPPS = 0;
      h264.repeatSPSPPS = 1;
      h264.outputAUD = 1;
      auto& vui = h264.h264VUIParameters;
      vui.videoSignalTypePresentFlag = 1;
      vui.videoFormat = NV_ENC_VUI_VIDEO_FORMAT_UNSPECIFIED;
      vui.videoFullRangeFlag = 0;
      vui.colourDescriptionPresentFlag = 1;
      vui.colourPrimaries = NV_ENC_VUI_COLOR_PRIMARIES_BT709;
      vui.transferCharacteristics = NV_ENC_VUI_TRANSFER_CHARACTERISTIC_BT709;
      vui.colourMatrix = NV_ENC_VUI_MATRIX_COEFFS_SMPTE170M;
      vui.bitstreamRestrictionFlag = 1;
    }
    encoder_->CreateEncoder(&init_params);
  } catch (const NVENCException& exception) {
    LOG_ERROR("NVENC encoder init failed, status=[{}]: {}",
              static_cast<int>(exception.getErrorCode()), exception.what());
    ReleaseEncoderResources();
    return -1;
  } catch (const std::exception& exception) {
    LOG_ERROR("NVENC encoder init failed: {}", exception.what());
    ReleaseEncoderResources();
    return -1;
  } catch (...) {
    LOG_ERROR("NVENC encoder init failed with an unknown exception");
    ReleaseEncoderResources();
    return -1;
  }

#ifdef SAVE_RECEIVED_NV12_STREAM
  nv12_file_name_ = "received_nv12_stream_" +
                    std::to_string(reinterpret_cast<uintptr_t>(this)) + ".yuv";
  file_nv12_ = fopen(nv12_file_name_.c_str(), "w+b");
  if (!file_nv12_) {
    LOG_WARN("Fail to open {}", nv12_file_name_.c_str());
  }

#endif

#ifdef SAVE_ENCODED_H264_STREAM
  h264_file_name_ = "encoded_h264_stream_" +
                    std::to_string(reinterpret_cast<uintptr_t>(this)) + ".h264";
  file_h264_ = fopen(h264_file_name_.c_str(), "w+b");
  if (!file_h264_) {
    LOG_WARN("Fail to open {}", h264_file_name_.c_str());
  }
#endif

  return 0;
}

int NvidiaVideoEncoder::Encode(
    const RawFrame& raw_frame,
    std::function<int(const EncodedFrame& encoded_frame)> on_encoded_image) {
  if (buffer_format_ == NV_ENC_BUFFER_FORMAT_YUV444) {
    const auto* input = raw_frame.NativeFrame();
    if (!input || !ValidI444(*input) || input->payload.cpu_i444.bit_depth != 8 ||
        input->payload.cpu_i444.video_range || input->width != frame_width_ ||
        input->height != frame_height_) return -1;
  }
  // The encode queue owns backend transitions. Only complete, initialized
  // replacements are published to the statistics reader.
  if (const auto* native = raw_frame.NativeFrame();
      native && !SupportsNativeFrameInput(native->type)) {
    RawFrame cpu(*native);
    cpu.SetCapturedTimestamp(raw_frame.CapturedTimestamp());
    if (!cpu.MaterializeNativeFrame()) return -1;
    return Encode(cpu, std::move(on_encoded_image));
  }
  if (encoder_) {
#ifdef _WIN32
    struct ReleaseTexture {
      NvEncoderD3D11*& encoder;
      ~ReleaseTexture() { if (encoder) encoder->Finish(); }
    } release_texture{directx_};
    const bool was_directx = directx_ != nullptr;
#endif
    try {
      return EncodeHardware(raw_frame, on_encoded_image);
    } catch (const NVENCException& error) {
      LOG_WARN("NVENC failed while encoding {}x{}: {}", raw_frame.Width(),
               raw_frame.Height(), error.what());
      // Replay through desktop HEVC, never the WMF NV12-only fallback.
      if (buffer_format_ == NV_ENC_BUFFER_FORMAT_YUV444) return -1;
#ifdef _WIN32
      const auto config = CurrentConfig(raw_frame.Width(), raw_frame.Height());
      ReleaseEncoderResources();
      seq_ = 0;
      next_frame_is_key_ = true;
      if (USE_CUDA && was_directx && InitBackend(config, false) == 0)
        return Encode(raw_frame, std::move(on_encoded_image));
#else
      return -1;
#endif
    }
  }
#ifdef _WIN32
  if (!fallback_) {
    if (clock_->CurrentTimeMs() < retry_backend_at_ms_) return -1;
    const auto config = CurrentConfig(raw_frame.Width(), raw_frame.Height());
    const auto codec = codec_guid_ == NV_ENC_CODEC_HEVC_GUID ? VideoCodecType::H265
                                                             : VideoCodecType::H264;
    std::shared_ptr<MediaCodec> replacement =
        VideoEncoderFactory::CreateWindowsFallbackEncoder(clock_, config, codec);
    if (!replacement) {
      // A device reset can temporarily take down both NVENC and Media Foundation.
      const bool retry_hardware = retry_backend_at_ms_ != 0;
      retry_backend_at_ms_ = clock_->CurrentTimeMs() + 1000;
      if (retry_hardware && Init(config) == 0)
        return Encode(raw_frame, std::move(on_encoded_image));
      return -1;
    }
    LOG_WARN("NVENC unavailable; continuing with {}",
             replacement->GetEncoderName());
    std::atomic_store(&fallback_, std::move(replacement));
    // Re-enter to materialize the failed hardware input for the new encoder.
    return Encode(raw_frame, std::move(on_encoded_image));
  }
  return fallback_->Encode(raw_frame, std::move(on_encoded_image));
#else
  return -1;
#endif
}

int NvidiaVideoEncoder::EncodeHardware(
    const RawFrame& raw_frame,
    const std::function<int(const EncodedFrame&)>& on_encoded_image) {

#ifdef SAVE_RECEIVED_NV12_STREAM
  if (const auto* native = raw_frame.NativeFrame()) {
    std::vector<uint8_t> packed(raw_frame.Size());
    if (native->copy_to_nv12(native->owner, packed.data(), packed.size()) == 0)
      fwrite(packed.data(), 1, packed.size(), file_nv12_);
  } else {
    fwrite(raw_frame.Buffer(), 1, raw_frame.Size(), file_nv12_);
  }
#endif

  if (raw_frame.Width() != frame_width_ ||
      raw_frame.Height() != frame_height_) {
    if (ResetEncodeResolution(raw_frame.Width(), raw_frame.Height()) != 0) return -1;
  }

  const bool desktop = initial_config_.video_content_type ==
                       MiniRtcVideoContentType::ScreenContent;
  const bool periodic_key_frame =
      !desktop && key_frame_interval_ > 0 && seq_ % key_frame_interval_ == 0;
  const bool key_frame = next_frame_is_key_ || seq_ == 0 || periodic_key_frame;
  const VideoFrameType frame_type =
      key_frame ? VideoFrameType::kVideoFrameKey : VideoFrameType::kVideoFrameDelta;

#ifdef SHOW_SUBMODULE_TIME_COST
  auto start = std::chrono::steady_clock::now();
#endif

  using StageClock = std::chrono::steady_clock;
#if SPDLOG_ACTIVE_LEVEL <= SPDLOG_LEVEL_DEBUG
  const bool sample_timings = get_logger()->should_log(spdlog::level::debug);
#else
  const bool sample_timings = false;
#endif
#ifdef _WIN32
  const bool measure_stages = sample_timings || diag_enabled_;
#else
  const bool measure_stages = sample_timings;
#endif
  const auto upload_start = measure_stages ? StageClock::now() : StageClock::time_point{};
#ifdef _WIN32
  if (directx_) {
    // An unreadable capture surface is a dropped input, not a failed encoder.
    if (!directx_->Prepare(raw_frame)) return -1;
  } else
#endif
  {
#if USE_CUDA
    const auto* native_frame = raw_frame.NativeFrame();
    const NvEncInputFrame* encoder_inputframe = encoder_->GetNextInputFrame();
    if (buffer_format_ == NV_ENC_BUFFER_FORMAT_YUV444) {
      const auto& p = native_frame->payload.cpu_i444;
      NvEncoderCuda::CopyHostI444PlanesToDeviceFrame(
          cuda_context_, p.planes, p.strides, *encoder_inputframe, frame_width_, frame_height_);
    } else if (native_frame && native_frame->type == MiniRtcNativeVideoFrameCpuNv12) {
      const auto& nv12 = native_frame->payload.cpu_nv12;
      NvEncoderCuda::CopyHostNv12PlanesToDeviceFrame(
          cuda_context_, nv12.y_plane, nv12.y_stride, nv12.uv_plane,
          nv12.uv_stride,
          reinterpret_cast<CUdeviceptr>(encoder_inputframe->inputPtr),
          encoder_inputframe->pitch, encoder_->GetEncodeWidth(),
          encoder_->GetEncodeHeight(), encoder_inputframe->chromaOffsets);
    } else {
      NvEncoderCuda::CopyToDeviceFrame(
          cuda_context_,
          (void*)raw_frame.Buffer(),  // NOLINT
          0, reinterpret_cast<CUdeviceptr>(encoder_inputframe->inputPtr),
          encoder_inputframe->pitch, encoder_->GetEncodeWidth(),
          encoder_->GetEncodeHeight(), CU_MEMORYTYPE_HOST,
          encoder_inputframe->bufferFormat, encoder_inputframe->chromaOffsets,
          encoder_inputframe->numChromaPlanes);
    }
#else
    return -1;
#endif
  }
  const auto submit_start = measure_stages ? StageClock::now() : StageClock::time_point{};
  const auto apply_rate_control = [&](bool crisp_refresh) {
    NV_ENC_RECONFIGURE_PARAMS reconfig_params{};
    reconfig_params.version = encoder_->ReconfigureParamsStructVersion();
    NV_ENC_INITIALIZE_PARAMS init_params{};
    NV_ENC_CONFIG encode_config{};
    encode_config.version = encoder_->ConfigStructVersion();
    init_params.encodeConfig = &encode_config;
    encoder_->GetInitializeParams(&init_params);
    init_params.frameRateDen = 1;
    init_params.frameRateNum = max_fps_ > 0 ? max_fps_ : 1;
    const uint32_t target_bps =
        crisp_refresh
            ? std::min<uint32_t>(
                  max_bitrate_,
                  average_bitrate_ <= (std::numeric_limits<uint32_t>::max() / 2)
                      ? average_bitrate_ * 2
                      : max_bitrate_)
            : average_bitrate_;
    const uint32_t vbv_bits =
        ComputeVbvBits(target_bps, max_fps_, crisp_refresh ? vbv_ms_ * 2 : vbv_ms_);
    init_params.encodeConfig->rcParams.averageBitRate = target_bps;
    init_params.encodeConfig->rcParams.maxBitRate = target_bps;
    init_params.encodeConfig->rcParams.vbvBufferSize = vbv_bits;
    init_params.encodeConfig->rcParams.vbvInitialDelay = vbv_bits;
    ApplyDefaultQpBounds(init_params.encodeConfig->rcParams, crisp_refresh);
    reconfig_params.reInitEncodeParams = init_params;
    reconfig_params.forceIDR = 0;
    try {
      return encoder_->Reconfigure(&reconfig_params);
    } catch (const NVENCException& error) {
      LOG_WARN("NVENC crisp-refresh reconfiguration failed: {}", error.what());
      return false;
    }
  };
  if (refresh_pending_.exchange(false, std::memory_order_acq_rel) &&
      !key_frame && refresh_frames_remaining_ == 0 && apply_rate_control(true)) {
    refresh_frames_remaining_ = 2;
  }

  NV_ENC_PIC_PARAMS picture{};
  if (key_frame)
    picture.encodePicFlags = NV_ENC_PIC_FLAG_FORCEIDR | NV_ENC_PIC_FLAG_OUTPUT_SPSPPS;
  const uint32_t encode_w = static_cast<uint32_t>(encoder_->GetEncodeWidth());
  const uint32_t encode_h = static_cast<uint32_t>(encoder_->GetEncodeHeight());
  std::vector<EncodedFrame> encoded_frames;
  encoded_frames.reserve(1);
  encoder_->EncodeFrameCallback(
      [&](const uint8_t* data, uint32_t size, uint32_t avg_qp) {
        // Copy directly from NVENC's locked bitstream into the final COW
        // EncodedFrame once, eliminating intermediate std::vector<uint8_t>
        // staging and invoking downstream callbacks after unlock.
        EncodedFrame frame(data, size, encode_w, encode_h);
        frame.SetFrameType(frame_type);
        frame.SetEncodedWidth(encode_w);
        frame.SetEncodedHeight(encode_h);
        frame.SetCapturedTimestamp(raw_frame.CapturedTimestamp());
        frame.SetEncodedTimestamp(clock_->CurrentTime());
        frame.SetQp(static_cast<int>(avg_qp), 0, 51, true);
        encoded_frames.push_back(std::move(frame));
      },
      &picture);
  if (refresh_frames_remaining_ > 0 && --refresh_frames_remaining_ == 0) {
    if (!apply_rate_control(false)) {
      // Retry restoring baseline RC on the next frame instead of remaining
      // stuck at the crisp-refresh boost.
      refresh_frames_remaining_ = 1;
    }
  }
#ifdef _WIN32
  if (directx_) directx_->Finish();
#endif
  if (measure_stages) {
    const auto submit_end = StageClock::now();
    const int64_t up_us = std::chrono::duration_cast<std::chrono::microseconds>(
                              submit_start - upload_start).count();
    const int64_t enc_us = std::chrono::duration_cast<std::chrono::microseconds>(
                               submit_end - submit_start).count();
#if SPDLOG_ACTIVE_LEVEL <= SPDLOG_LEVEL_DEBUG
    if (sample_timings) {
      last_upload_us_.store(up_us, std::memory_order_relaxed);
      last_submit_us_.store(enc_us, std::memory_order_relaxed);
    } else {
      last_upload_us_.store(-1, std::memory_order_relaxed);
    }
#endif
#ifdef _WIN32
    if (diag_enabled_ && !encoded_frames.empty()) {
      ++diag_frames_;
      diag_upload_us_sum_ += up_us;
      diag_encode_us_sum_ += enc_us;
      diag_bytes_sum_ += static_cast<int64_t>(encoded_frames[0].Size());
      const int64_t now_ms = clock_ ? clock_->CurrentTimeMs() : 0;
      if (now_ms - diag_last_log_ms_ >= 5000 && diag_frames_ > 0) {
        LOG_INFO(
            "NVENC stage diag: frames={} upload_mean={:.2f}ms encode_mean={:.2f}ms "
            "bytes_mean={} ({}x{})",
            diag_frames_,
            static_cast<double>(diag_upload_us_sum_) / diag_frames_ / 1000.0,
            static_cast<double>(diag_encode_us_sum_) / diag_frames_ / 1000.0,
            diag_bytes_sum_ / static_cast<int64_t>(diag_frames_),
            encode_w, encode_h);
        diag_frames_ = 0;
        diag_upload_us_sum_ = 0;
        diag_encode_us_sum_ = 0;
        diag_bytes_sum_ = 0;
        diag_last_log_ms_ = now_ms;
      }
    }
#endif
  } else {
#if SPDLOG_ACTIVE_LEVEL <= SPDLOG_LEVEL_DEBUG
    last_upload_us_.store(-1, std::memory_order_relaxed);
#endif
  }

  if (encoded_frames.empty()) {
    return -1;
  }

  if (key_frame && buffer_format_ == NV_ENC_BUFFER_FORMAT_YUV444) {
    const auto& frame = encoded_frames.front();
    const auto sps = HevcAccessUnitChroma(frame.Buffer(), frame.Size());
    if (!sps || sps->chroma_format_idc != 3 || sps->bit_depth_luma_minus8 != 0)
      return -1;
  }
  next_frame_is_key_ = false;
  ++seq_;
  for (const auto& encoded_frame : encoded_frames) {
    if (on_encoded_image) {
      on_encoded_image(encoded_frame);
#ifdef SAVE_ENCODED_H264_STREAM
      fwrite(encoded_frame.Buffer(), 1, encoded_frame.Size(), file_h264_);
#endif
    }
  }

#ifdef SHOW_SUBMODULE_TIME_COST
  auto encode_time_cost = std::chrono::duration_cast<std::chrono::milliseconds>(
                              std::chrono::steady_clock::now() - start)
                              .count();
  LOG_DEBUG("Encode time cost {}ms", encode_time_cost);
#endif

  return 0;
}

int NvidiaVideoEncoder::ForceIdr() {
#ifdef _WIN32
  if (fallback_) return fallback_->ForceIdr();
#endif
  next_frame_is_key_ = true;

  return 0;
}

void NvidiaVideoEncoder::RequestQualityRefresh() {
#ifdef _WIN32
  if (auto fallback = std::atomic_load(&fallback_)) {
    fallback->RequestQualityRefresh();
    return;
  }
#endif
  refresh_pending_.store(true, std::memory_order_release);
}

int NvidiaVideoEncoder::SetTargetBitrate(int bitrate) {
#ifdef _WIN32
  if (fallback_) return fallback_->SetTargetBitrate(bitrate);
#endif
  if (!encoder_ || bitrate <= 0) {
    return -1;
  }

  const int target_bitrate =
      ClampEncoderTargetBitrate(bitrate, static_cast<int>(max_bitrate_));
  if (target_bitrate != bitrate) {
    LOG_WARN("NVENC target bitrate clamped: requested={} max={}", bitrate,
             max_bitrate_);
  }
  if (target_bitrate == static_cast<int>(average_bitrate_)) return 0;

  NV_ENC_RECONFIGURE_PARAMS reconfig_params;
  memset(&reconfig_params, 0, sizeof(reconfig_params));
  reconfig_params.version = encoder_->ReconfigureParamsStructVersion();
  NV_ENC_INITIALIZE_PARAMS init_params{};
  NV_ENC_CONFIG encode_config{};
  encode_config.version = encoder_->ConfigStructVersion();
  init_params.encodeConfig = &encode_config;
  encoder_->GetInitializeParams(&init_params);
  // The driver's frame-rate fields must match the latest effective target:
  // NVENC derives the per-frame bitrate budget from frameRateNum/Den.
  init_params.frameRateDen = 1;
  init_params.frameRateNum = max_fps_ > 0 ? max_fps_ : 1;
  init_params.encodeConfig->rcParams.averageBitRate = target_bitrate;
  init_params.encodeConfig->rcParams.maxBitRate = target_bitrate;
  const uint32_t vbv_bits = ComputeVbvBits(
      static_cast<uint32_t>(target_bitrate), max_fps_, vbv_ms_);
  init_params.encodeConfig->rcParams.vbvBufferSize = vbv_bits;
  init_params.encodeConfig->rcParams.vbvInitialDelay = vbv_bits;
  ApplyDefaultQpBounds(init_params.encodeConfig->rcParams, false);
  reconfig_params.reInitEncodeParams = init_params;
  reconfig_params.forceIDR = 0;
  try {
    if (!encoder_->Reconfigure(&reconfig_params)) return -1;
  } catch (const NVENCException& error) {
    LOG_WARN("NVENC bitrate reconfiguration failed: {}", error.what());
    return -1;
  }
  // Publish only after the driver accepted the new configuration.
  average_bitrate_ = target_bitrate;
  refresh_frames_remaining_ = 0;
  return 0;
}

void NvidiaVideoEncoder::SetMaxBitrate(int max_bitrate) {
  if (max_bitrate <= 0) return;
  const int clamped = std::clamp(max_bitrate, 1'000'000, kMaxCustomBitrateBps);
  max_bitrate_ = static_cast<uint32_t>(clamped);
#ifdef _WIN32
  if (fallback_) fallback_->SetMaxBitrate(clamped);
#endif
}

#ifdef _WIN32
bool NvidiaVideoEncoder::SupportsInputFrameRateUpdates() const {
  return fallback_ && fallback_->SupportsInputFrameRateUpdates();
}
int NvidiaVideoEncoder::SetInputFrameRate(int fps) {
  return fallback_ ? fallback_->SetInputFrameRate(fps) : -1;
}
int NvidiaVideoEncoder::SetTargetFrameRate(int fps) {
  if (fallback_) return fallback_->SetTargetFrameRate(fps);
  if (!encoder_ || fps <= 0) return -1;
  const uint32_t requested = static_cast<uint32_t>(fps);
  const uint32_t lower = std::max<uint32_t>(1, min_fps_);
  const uint32_t upper =
      std::max<uint32_t>(lower, initial_config_.max_frame_rate);
  const uint32_t effective = std::min(std::max(requested, lower), upper);
  if (effective == max_fps_) return 0;

  NV_ENC_RECONFIGURE_PARAMS reconfig_params;
  memset(&reconfig_params, 0, sizeof(reconfig_params));
  reconfig_params.version = encoder_->ReconfigureParamsStructVersion();
  NV_ENC_INITIALIZE_PARAMS init_params{};
  NV_ENC_CONFIG encode_config{};
  encode_config.version = encoder_->ConfigStructVersion();
  init_params.encodeConfig = &encode_config;
  encoder_->GetInitializeParams(&init_params);
  init_params.frameRateDen = 1;
  init_params.frameRateNum = effective;
  const uint32_t vbv_bits = ComputeVbvBits(average_bitrate_, effective, vbv_ms_);
  init_params.encodeConfig->rcParams.vbvBufferSize = vbv_bits;
  init_params.encodeConfig->rcParams.vbvInitialDelay = vbv_bits;
  reconfig_params.reInitEncodeParams = init_params;
  // No forced IDR here: the caller's key-frame schedule still owns IDR cadence.
  reconfig_params.forceIDR = 0;
  try {
    if (!encoder_->Reconfigure(&reconfig_params)) return -1;
  } catch (const NVENCException& error) {
    LOG_WARN("NVENC frame-rate reconfiguration failed: {}", error.what());
    return -1;
  }
  max_fps_ = effective;
  return 0;
}
#endif

MediaCodecConfig NvidiaVideoEncoder::CurrentConfig(unsigned width, unsigned height) const {
  auto config = initial_config_;
  config.init_width = width;
  config.init_height = height;
  config.init_bitrate = config.average_bitrate = average_bitrate_;
  // Reopen/fallback/retry must keep the last effective frame rate, not the
  // original negotiated maximum. max_fps_ is published only after a successful
  // reconfiguration.
  config.min_frame_rate = static_cast<int>(min_fps_);
  config.max_frame_rate = static_cast<int>(max_fps_);
  return config;
}

int NvidiaVideoEncoder::ResetEncodeResolution(unsigned int width,
                                              unsigned int height) {
  if (!encoder_) {
    return -1;
  }

  if (width > frame_width_max_ || height > frame_height_max_) {
    LOG_ERROR(
        "Target resolution is too large for this hardware encoder, which "
        "[{}x{}] and support max resolution is [{}x{}]",
        width, height, frame_width_max_, frame_height_max_);
    NVENC_THROW_ERROR("Requested resolution exceeds NVENC capabilities",
                      NV_ENC_ERR_UNSUPPORTED_PARAM);
  }

#ifdef _WIN32
  if (directx_ && (!support_dynamic_resolution_ || !directx_->Fits(width, height))) {
    auto config = CurrentConfig(width, height);
    // All DirectX submissions are synchronous. Retire the old session first
    // so a resolution switch also works at the driver's concurrent-session cap.
    ReleaseEncoderResources();
    if (InitBackend(config, true) != 0)
      NVENC_THROW_ERROR("Could not reopen Direct3D encoder at the requested size",
                        NV_ENC_ERR_ENCODER_NOT_INITIALIZED);
    seq_ = 0;
    next_frame_is_key_ = true;
    return 0;
  }
#endif

  if (!support_dynamic_resolution_)
    NVENC_THROW_ERROR("NVENC does not support dynamic resolution", NV_ENC_ERR_UNSUPPORTED_PARAM);
  NV_ENC_RECONFIGURE_PARAMS reconfig_params;
  memset(&reconfig_params, 0, sizeof(reconfig_params));
  reconfig_params.version = encoder_->ReconfigureParamsStructVersion();
  NV_ENC_INITIALIZE_PARAMS init_params{};
  init_params.version = encoder_->InitializeParamsStructVersion();
  NV_ENC_CONFIG encode_config{};
  encode_config.version = encoder_->ConfigStructVersion();
  init_params.encodeConfig = &encode_config;
  encoder_->GetInitializeParams(&init_params);

  reconfig_params.reInitEncodeParams = init_params;
  reconfig_params.reInitEncodeParams.encodeWidth = width;
  reconfig_params.reInitEncodeParams.encodeHeight = height;
  reconfig_params.reInitEncodeParams.darWidth = width;
  reconfig_params.reInitEncodeParams.darHeight = height;
  reconfig_params.forceIDR = 1;

  if (!encoder_->Reconfigure(&reconfig_params)) {
    LOG_ERROR("Failed to reset resolution");
    return -1;
  }

  frame_width_ = width;
  frame_height_ = height;
  // The resolution reconfigure itself requests an IDR. Record that guarantee
  // so the first packet at the new dimensions is labelled as a key frame.
  next_frame_is_key_ = true;
  seq_ = 1;

  return 0;
}
}  // namespace minirtc
