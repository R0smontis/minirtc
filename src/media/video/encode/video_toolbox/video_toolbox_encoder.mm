#include "video_toolbox_encoder.h"
#import <CoreVideo/CoreVideo.h>
#import <Foundation/Foundation.h>
#import <VideoToolbox/VideoToolbox.h>
#include <TargetConditionals.h>
#include <algorithm>
#include <array>
#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iterator>
#include <mutex>
#include <unordered_map>
#include <vector>
#include "h264_bitstream_parser.h"
#include "hevc_sps_chroma.h"
#include "log.h"

// #define SAVE_RECEIVED_NV12_STREAM
// #define SAVE_ENCODED_H264_STREAM

namespace {
// Escape hatch for the DataRateLimits clamp on the standard (non-low-
// latency) rate-control path. Low-latency RC never receives the clamp at
// all — see ApplyBitrateProperties — this toggle exists purely so an A/B
// measurement can remove the clamp on the fallback path too.
bool DataRateLimitsDisabledFromEnv() {
  static const bool disabled = [] {
    if (const char* v = std::getenv("MINIRTC_VT_DISABLE_DATA_RATE_LIMITS")) {
      return v[0] == '1' && v[1] == '\0';
    }
    return false;
  }();
  return disabled;
}
}  // namespace

namespace minirtc {

using namespace std;

class VideoToolboxEncoder::Impl {
 public:
  Impl(std::shared_ptr<SystemClock> clock, VideoCodecType codec);
  ~Impl();

  int Init(const MediaCodecConfig& config);
  int Encode(const RawFrame& raw_frame, function<int(const EncodedFrame&)> on_encoded_image);
  int ForceIdr();
  // Arm the one-shot crisp refresh. The capture thread calls this when the
  // zero-Hz detector reports that motion has just settled; Encode() picks
  // the request up on the encode queue and applies it to the next frame.
  void RequestQualityRefresh() {
    quality_refresh_pending_.store(1, std::memory_order_release);
  }
  int SetTargetBitrate(int bitrate);
  void SetMaxBitrate(int max_bitrate);
  int SetTargetFrameRate(int frame_rate);
  bool SupportsDynamicEncodingSpeedPriority() const {
    return speed_priority_supported_.load();
  }
  int SetPrioritizeEncodingSpeedOverQuality(bool prioritize_speed);
  void NotifyEncoderOverload() { overload_requested_.store(true, std::memory_order_relaxed); }
  int GetResolution(int* width, int* height);
  // Number of frames submitted to VideoToolbox whose output callback has not
  // fired yet. This is exactly the size of the pending-callback map: a frame
  // is registered just before submission and removed exactly once, either when
  // its output callback runs or when teardown cancels it. Lock-free readers
  // (the capture thread) use this to bound how deep frames may pile inside the
  // asynchronous hardware pipeline.
  int FramesInFlight() const {
    return frames_in_flight_.load(std::memory_order_acquire);
  }
  std::string GetEncoderName() const {
    return hevc_ ? "VideoToolbox (H.265)" : "VideoToolbox (H.264)";
  }
  // Read back the live session configuration for the throughput-anomaly
  // investigation: the request strings are identical across resolutions, so
  // any divergence here is applied by VideoToolbox itself.
  std::string DumpSessionConfiguration() const;

 private:
  struct FrameCallbackContext {
    function<int(const EncodedFrame&)> callback;
    uint64_t generation = 0;
  };

  int CreateCompressionSession(int width, int height, bool try_realtime_options,
                               VTCompressionSessionRef* session_out, bool require_speed = false);
  int TryCompressionSession(int width, int height, CFDictionaryRef encoder_spec,
                            bool low_latency, bool try_spatial_aq,
                            VTCompressionSessionRef* session_out, bool require_speed = false);
  int ResetEncodeResolution(int width, int height);
  void TryThroughputSession();
  int ApplyBitrateProperties(VTCompressionSessionRef session, int bitrate, bool low_latency);
  int ApplyEncodingSpeedPriority(VTCompressionSessionRef session,
                                 bool prioritize_speed);
  void ResetCodecState();
  // Apply or release the crisp-refresh quality/bitrate pulse. Only ever
  // invoked on the encode queue (inside Encode), never on the output
  // callback — VTSessionSetProperty is documented as safe against a live
  // encoding session, but keeping it on the submission thread mirrors
  // SetTargetBitrate/SetTargetFrameRate and avoids re-entrancy.
  void ApplyRefreshPropertiesLocked(VTCompressionSessionRef session,
                                    bool active);
  // Propagate the input pixel buffer's color matrix onto the compression
  // session so the encoder writes correct color_description into the SPS
  // VUI — the ONLY carrier of color truth across the wire. Hardware-verified
  // on macOS 27: input CVBuffer attachments are not propagated into the
  // bitstream (matrix stays 2/unspecified and the decoder then guesses
  // BT.601), whereas the session-level ColorPrimaries/TransferFunction/
  // YCbCrMatrix properties emit primaries=transfer=matrix=1 for BT.709.
  // Runs on the encode queue under lock_; applied_color_matrix_ makes it
  // a no-op in steady state, so there is zero per-frame VTSessionSetProperty
  // cost. Returns nothing: a rejected property must never drop the frame,
  // the stream simply falls back to unspecified VUI as before.
  void ApplyInputColorPropertiesLocked(VTCompressionSessionRef session,
                                       CVPixelBufferRef pixel_buffer);


  static void CompressionOutputCallback(void* outputCallbackRefCon, void* sourceFrameRefCon,
                                        OSStatus status, VTEncodeInfoFlags infoFlags,
                                        CMSampleBufferRef sampleBuffer);
  void* RegisterFrameCallback(
      function<int(const EncodedFrame&)> callback);
  bool TakeFrameCallback(void* source_frame_ref_con, bool has_output,
                         bool dropped, FrameCallbackContext* context);
  void CancelFrameCallback(void* context);
  void CancelPendingFrameCallbacks();
  void FinishActiveCallback();
  void WaitForActiveCallbacks();
  void RecordSessionFailure(OSStatus status, uint64_t generation);

 private:
  std::shared_ptr<SystemClock> clock_;
  const bool hevc_;
  int width_ = 2880;
  int height_ = 1800;
  int max_fps_ = 60;
  // Negotiated chroma mode from MediaCodecConfig. Yuv444 changes the accepted
  // input formats, the requested profile and (indirectly) the capture pixel
  // format. The mode itself is not proof: hardware verification below is.
  MiniRtcVideoChromaFormat chroma_format_ = MiniRtcVideoChromaFormat::Yuv420;
  // Runtime ground truth from the first emitted keyframe's SPS. latched once
  // per session generation; -1 = not yet verified, otherwise the parsed
  // chroma_format_idc. Verification failure is sticky per session so a brief
  // profile fallthrough is never misreported as true color.
  std::atomic<int> verified_chroma_idc_{-1};
  std::atomic<bool> chroma_verification_logged_{false};
  int average_bitrate_ = MINIRTC_AVERAGE_BITRATE;
  int applied_bitrate_ = 0;
  int max_bitrate_ = MaxEncoderBitrateCap();
  int keyframe_interval_ = 30;
  // Screen content switches the encoder to demand-driven keyframes: with
  // the zero-Hz heartbeat keeping the decoder fed and FIR/PLI covering
  // loss recovery, periodic IDRs are pure bitrate waste — every one is a
  // multi-hundred-kilobyte spike the pacer then has to drain, causing the
  // exact periodic quality dips Sunshine documented when they moved to
  // infinite-GOP streaming. The initial frame and every FIR/PLI still
  // encode as IDR; only the periodic timer-driven ones are suppressed.
  bool screen_content_ = false;
  int seq_ = 0;
  bool prioritize_encoding_speed_ = false;
  bool low_latency_active_ = false;
  std::atomic<bool> overload_requested_{false};
  bool throughput_trial_attempted_ = false;
#if TARGET_OS_OSX && __MAC_OS_X_VERSION_MAX_ALLOWED >= 150000
  bool desktop_realtime_rate_control_ = false;
#endif
  std::atomic<bool> speed_priority_supported_{false};
  std::atomic<bool> force_idr_ = false;
  std::atomic<bool> native_input_logged_ = false;
  // Color-matrix state last applied to the live compression session by
  // ApplyInputColorPropertiesLocked: 0 = not yet applied on this session
  // (or matrix absent/unknown), 601 / 709 = the applied matrix family.
  // Reset to 0 in ResetEncodeResolution so every new session is tagged
  // before its first frame. Only ever touched on the encode queue.
  int applied_color_matrix_ = 0;
  bool pq_input_ = false;

  // The capture thread requests a refresh. The encode queue owns the active
  // pulse: positive counts submissions left, zero restores before the next
  // submission, and -1 means the hardware is using its normal budget.
  std::atomic<int> quality_refresh_pending_{0};
  int refresh_frames_remaining_ = -1;
  // Cooldown between crisp-refresh pulses. Firing VTSessionSetProperty every
  // 200-500 ms during intermittent interactive motion stalls Apple Silicon
  // VideoToolbox's hardware rate controller and produces bursty stutter.
  int64_t last_refresh_ms_ = 0;
  static constexpr int64_t kRefreshCooldownMs = 3000;
  // Encode one frame boosted, then one follow-up frame at elevated budget
  // so the refinement propagates through the short GOP before restoring.
  static constexpr int kRefreshFrameCount = 2;

  VTCompressionSessionRef session_ = nullptr;
  CVPixelBufferPoolRef upload_pool_ = nullptr;  // CPU NV12 input at the session's current size.
  mutex lock_;
  atomic<uint64_t> session_generation_{0};
  // Readers in transport/adaptation must never wait for a VideoToolbox call.
  // Publish both dimensions together so a resize cannot expose a mixed pair.
  atomic<uint64_t> resolution_snapshot_{0};
  atomic<uint64_t> failed_generation_{0};
  // Protected by callback_lock_, reset before submission to each new session.
  int consecutive_dropped_outputs_ = 0;
  bool awaiting_first_realtime_output_ = false;
  int64_t next_recovery_attempt_ms_ = 0;

  mutex callback_lock_;
  condition_variable callback_cv_;
  static constexpr size_t kCallbackSlotCount = 64;
  static constexpr uintptr_t kCallbackSlotMask = kCallbackSlotCount - 1;
  static constexpr unsigned kCallbackSlotBits = 6;
  struct CallbackSlot {
    uintptr_t token = 0;
    bool in_use = false;
    FrameCallbackContext context;
  };
  std::array<CallbackSlot, kCallbackSlotCount> callback_slots_{};
  unordered_map<uintptr_t, FrameCallbackContext> pending_callbacks_overflow_;
  size_t next_callback_slot_ = 0;
  uintptr_t next_frame_callback_gen_ = 1;
  // Tracks pending frame callbacks readable without callback_lock_.
  // Incremented when a frame callback is registered, decremented when that
  // registration is consumed (output callback, cancel, or teardown). Because
  // every registration is consumed exactly once, this never leaks regardless of
  // how the frame resolves.
  atomic<int> frames_in_flight_{0};
  size_t active_callbacks_ = 0;
  bool shutting_down_ = false;

  mutex h264_parser_lock_;
  H264BitstreamParser h264_bitstream_parser_;
  uint64_t h264_parser_generation_ = 0;

  FILE* file_h264_ = nullptr;
  FILE* file_nv12_ = nullptr;

  std::string h264_file_name_;
  std::string nv12_file_name_;

  void HandleEncodedSampleBuffer(CMSampleBufferRef sampleBuffer,
                                 FrameCallbackContext context);
};

#pragma mark - Impl 实现

VideoToolboxEncoder::Impl::Impl(std::shared_ptr<SystemClock> clock, VideoCodecType codec)
    : clock_(std::move(clock)), hevc_(codec == VideoCodecType::H265) {}

VideoToolboxEncoder::Impl::~Impl() {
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
  {
    lock_guard<mutex> callback_guard(callback_lock_);
    shutting_down_ = true;
    session_generation_.fetch_add(1);
  }

  {
    lock_guard<mutex> guard(lock_);
    if (session_) {
      VTCompressionSessionInvalidate(session_);
      CFRelease(session_);
      session_ = nullptr;
    }
    if (upload_pool_) CVPixelBufferPoolRelease(upload_pool_);
  }

  CancelPendingFrameCallbacks();
  WaitForActiveCallbacks();
}

int VideoToolboxEncoder::Impl::Init(const MediaCodecConfig& config) {
  lock_guard<mutex> guard(lock_);
#if TARGET_OS_OSX && __MAC_OS_X_VERSION_MAX_ALLOWED >= 150000
  desktop_realtime_rate_control_ = config.UseDesktopRealtimeRateControl();
#endif
  max_fps_ = config.max_frame_rate;
  chroma_format_ = hevc_ ? config.video_chroma_format
                         : MiniRtcVideoChromaFormat::Yuv420;
  if (chroma_format_ == MiniRtcVideoChromaFormat::Yuv444) {
    LOG_INFO("VideoToolbox HEVC true-color 4:4:4 requested");
  }
  max_bitrate_ = config.max_bitrate;
  prioritize_encoding_speed_ =
      config.video_degradation_preference ==
      MiniRtcVideoDegradationPreference::MaintainFrameRate;
  average_bitrate_ =
      ClampEncoderTargetBitrate(config.average_bitrate, max_bitrate_);
  keyframe_interval_ = config.key_frame_interval;
  screen_content_ = config.video_content_type ==
                    MiniRtcVideoContentType::ScreenContent;

  if (ResetEncodeResolution(config.init_width, config.init_height) != 0) {
    return -1;
  }

#ifdef SAVE_RECEIVED_NV12_STREAM
  nv12_file_name_ =
      "received_nv12_stream_" + std::to_string(reinterpret_cast<uintptr_t>(this)) + ".yuv";
  file_nv12_ = fopen(nv12_file_name_.c_str(), "w+b");
  if (!file_nv12_) {
    LOG_WARN("Fail to open {}", nv12_file_name_.c_str());
  }
#endif

#ifdef SAVE_ENCODED_H264_STREAM
  if (!hevc_) {
    h264_file_name_ =
        "encoded_h264_stream_" + std::to_string(reinterpret_cast<uintptr_t>(this)) + ".h264";
    file_h264_ = fopen(h264_file_name_.c_str(), "w+b");
    if (!file_h264_) {
      LOG_WARN("Fail to open {}", h264_file_name_.c_str());
    }
  }
#endif

  return 0;
}

int VideoToolboxEncoder::Impl::CreateCompressionSession(
    int width, int height, bool try_realtime_options, VTCompressionSessionRef* session_out,
    bool require_speed) {
  if (!session_out || width <= 0 || height <= 0 || width % 2 != 0 || height % 2 != 0) {
    LOG_ERROR("Invalid VideoToolbox encoder resolution [{}x{}]", width, height);
    return -1;
  }

  *session_out = nullptr;

  CFMutableDictionaryRef encoder_spec = CFDictionaryCreateMutable(
      nullptr, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);

  if (!encoder_spec) {
    LOG_ERROR("Failed to create VideoToolbox encoder specification");
    return -1;
  }

#if TARGET_OS_IOS
  if (@available(iOS 17.4, *)) {
    CFDictionarySetValue(
        encoder_spec,
        kVTVideoEncoderSpecification_EnableHardwareAcceleratedVideoEncoder,
        kCFBooleanTrue);
  }
#else
  CFDictionarySetValue(encoder_spec, (hevc_ || require_speed)
      ? kVTVideoEncoderSpecification_RequireHardwareAcceleratedVideoEncoder
      : kVTVideoEncoderSpecification_EnableHardwareAcceleratedVideoEncoder, kCFBooleanTrue);
#endif

#if TARGET_OS_OSX && __MAC_OS_X_VERSION_MAX_ALLOWED >= 110300
  if (@available(macOS 11.3, *)) {
    if (try_realtime_options) {
      CFDictionarySetValue(encoder_spec, kVTVideoEncoderSpecification_EnableLowLatencyRateControl,
                           kCFBooleanTrue);
      if (TryCompressionSession(width, height, encoder_spec, true, true, session_out) == 0) {
        CFRelease(encoder_spec);
        return 0;
      }
      CFDictionaryRemoveValue(encoder_spec, kVTVideoEncoderSpecification_EnableLowLatencyRateControl);
      LOG_WARN("Retrying {} with standard rate control at {}x{}", GetEncoderName(), width, height);
    }
  }
#endif
  const int result = TryCompressionSession(width, height, encoder_spec, false,
                                           try_realtime_options, session_out, require_speed);
  CFRelease(encoder_spec);
  return result;
}

int VideoToolboxEncoder::Impl::TryCompressionSession(
    int width, int height, CFDictionaryRef encoder_spec, bool low_latency,
    [[maybe_unused]] bool try_spatial_aq, VTCompressionSessionRef* session_out, bool require_speed) {
  VTCompressionSessionRef new_session = nullptr;
  const CMVideoCodecType codec = hevc_ ? kCMVideoCodecType_HEVC : kCMVideoCodecType_H264;
  OSStatus status = VTCompressionSessionCreate(nullptr, width, height, codec, encoder_spec,
                                               nullptr, nullptr, CompressionOutputCallback,
                                               this, &new_session);
  if (status != noErr || new_session == nullptr) {
    LOG_ERROR("Failed to create VideoToolbox encoder session [{}x{}]: {}", width, height, status);
    return -1;
  }

  // High-pixel-rate Retina desktop capture (e.g. 3024x1964) needs VideoToolbox's
  // fast real-time encoding path to stay under frame budgets and avoid
  // kVTEncodeInfo_FrameDropped cascades on Apple Silicon.
  const bool high_load_screen =
      screen_content_ &&
      (static_cast<int64_t>(width) * height >= 2560LL * 1440LL || max_fps_ >= 60);
  const bool want_speed_priority =
      require_speed || prioritize_encoding_speed_ || high_load_screen;
  const bool speed_priority_supported =
      ApplyEncodingSpeedPriority(new_session, want_speed_priority) == 0;
  if (require_speed && !speed_priority_supported) {
    VTCompressionSessionInvalidate(new_session);
    CFRelease(new_session);
    return -1;
  }
  VTSessionSetProperty(new_session, kVTCompressionPropertyKey_RealTime, kCFBooleanTrue);
  VTSessionSetProperty(new_session, kVTCompressionPropertyKey_MoreFramesBeforeStart,
                       kCFBooleanFalse);
  VTSessionSetProperty(new_session, kVTCompressionPropertyKey_AllowFrameReordering,
                       kCFBooleanFalse);
  CFStringRef profile = kVTProfileLevel_H264_High_AutoLevel;
  if (hevc_) {
    profile = pq_input_ ? kVTProfileLevel_HEVC_Main10_AutoLevel : kVTProfileLevel_HEVC_Main_AutoLevel;
    VTSessionSetProperty(new_session, kVTCompressionPropertyKey_AllowOpenGOP, kCFBooleanFalse);
  }
  const bool want_444 =
      hevc_ && chroma_format_ == MiniRtcVideoChromaFormat::Yuv444;
  if (want_444) {
    // Undocumented but hardware-verified on macOS 27 (D10-G3 PoC): produces
    // SPS chroma_format_idc=3, 10-bit, in the Apple hardware encoder. If the
    // string is rejected on an older/newer macOS, leave the profile unset —
    // VideoToolbox then selects the Rext profile from the xf44 input format,
    // which the same PoC verified as a second path to chroma_format_idc=3.
    CFStringRef profile444 = CFSTR("HEVC_Main44410_AutoLevel");
    status = VTSessionSetProperty(new_session,
                                  kVTCompressionPropertyKey_ProfileLevel, profile444);
    if (status != noErr) {
      LOG_WARN(
          "{} rejected HEVC_Main44410 ({}); falling back to unset profile "
          "with xf44 input (public-API 4:4:4 path)",
          GetEncoderName(), status);
    }
  } else {
    status = VTSessionSetProperty(new_session, kVTCompressionPropertyKey_ProfileLevel, profile);
  }
  if ((low_latency || hevc_) && status != noErr && !want_444) {
    LOG_WARN("{} rejected the requested profile: {}", GetEncoderName(), status);
    VTCompressionSessionInvalidate(new_session);
    CFRelease(new_session);
    return -1;
  }

  // Keyframe cadence. Screen content runs an effectively infinite GOP:
  // the zero-Hz heartbeat keeps the decoder fed on static content, loss
  // recovery is demand-driven through FIR/PLI (FullIntraRequest), and the
  // first frame of every session is unconditionally forced IDR in
  // ResetCodecState — so a timer-driven IDR cadence is pure waste. Sunshine
  // (src/platform/macos/vt_encoder.mm) documented the same design after
  // measuring the periodic multi-hundred-kilobyte IDR spike plus the
  // quality dip while the pacer drains it. MAX_INT inside VideoToolbox
  // means "never insert a keyframe on your own"; explicit ForceKeyFrame
  // frame options still produce IDRs on demand. Camera content keeps the
  // configured interval because its decoder population may join mid-GOP
  // without a FIR round-trip budget.
  const int max_keyframe_interval =
      screen_content_ ? INT32_MAX : std::max(1, keyframe_interval_);
  CFNumberRef frameIntervalRef =
      CFNumberCreate(nullptr, kCFNumberIntType, &max_keyframe_interval);
  VTSessionSetProperty(new_session, kVTCompressionPropertyKey_MaxKeyFrameInterval,
                       frameIntervalRef);
  CFRelease(frameIntervalRef);

  if (!hevc_) {
    // H.264 LTR on macOS VideoToolbox has a documented long-term-reference
    // decode bug (Sunshine vt_encoder.mm): referenced frames can be evicted
    // while still marked long-term, producing corrupt decode after loss.
    // MiniRTC's recovery path is FIR/PLI-based and never configures LTR
    // intentionally, so disabling it is strictly protective.
    VTSessionSetProperty(new_session, kVTCompressionPropertyKey_EnableLTR,
                         kCFBooleanFalse);
  }

  CFNumberRef fpsRef = CFNumberCreate(nullptr, kCFNumberIntType, &max_fps_);
  VTSessionSetProperty(new_session, kVTCompressionPropertyKey_ExpectedFrameRate, fpsRef);
  CFRelease(fpsRef);

  // Do not combine kVTCompressionPropertyKey_Quality with bitrate-targeted /
  // low-latency rate control: on Apple Silicon VideoToolbox, Quality is
  // rejected under EnableLowLatencyRateControl and conflicts with bitrate
  // targets on standard RC (causing oversized frames and frame drops).
  if (ApplyBitrateProperties(new_session, average_bitrate_, low_latency) != 0) {
    VTCompressionSessionInvalidate(new_session);
    CFRelease(new_session);
    return -1;
  }

  int maxFrameDelayCount = 1;
  CFNumberRef maxFrameDelayCountRef =
      CFNumberCreate(nullptr, kCFNumberIntType, &maxFrameDelayCount);
  VTSessionSetProperty(new_session, kVTCompressionPropertyKey_MaxFrameDelayCount,
                       maxFrameDelayCountRef);
  CFRelease(maxFrameDelayCountRef);

  bool applied_aq = false;
#if TARGET_OS_OSX && __MAC_OS_X_VERSION_MAX_ALLOWED >= 150000
  if (@available(macOS 15.0, *)) {
    if (try_spatial_aq && desktop_realtime_rate_control_) {
      const int level = kVTQPModulationLevel_Disable;
      CFNumberRef value = CFNumberCreate(nullptr, kCFNumberIntType, &level);
      if (value) {
        applied_aq = VTSessionSetProperty(
            new_session, kVTCompressionPropertyKey_SpatialAdaptiveQPLevel, value) == noErr;
        CFRelease(value);
      }
    }
  }
#endif
  status = VTCompressionSessionPrepareToEncodeFrames(new_session);
  if (status != noErr) {
    LOG_ERROR("Failed to prepare VideoToolbox encoder session [{}x{}]: {}", width, height, status);
    VTCompressionSessionInvalidate(new_session);
    CFRelease(new_session);
    if (applied_aq) {
      return TryCompressionSession(width, height, encoder_spec, low_latency, false, session_out,
                                   require_speed);
    }
    return -1;
  }

  low_latency_active_ = low_latency;
  applied_bitrate_ = average_bitrate_;
  speed_priority_supported_.store(speed_priority_supported);
  *session_out = new_session;
  LOG_INFO("{} session {}x{}: low_latency={} speed_priority={}",
           GetEncoderName(), width, height, low_latency,
           speed_priority_supported && want_speed_priority);
  return 0;
}

int VideoToolboxEncoder::Impl::ResetEncodeResolution(int width, int height) {
  const int previous_width = width_;
  const int previous_height = height_;
  const bool retry_failed_session =
      session_ && failed_generation_.load() == session_generation_.load() &&
      width == previous_width && height == previous_height;
  throughput_trial_attempted_ = false;
  // Revoke pending output before invalidation so it cannot be delivered as
  // frames from the replacement session.
  session_generation_.fetch_add(1);
  speed_priority_supported_.store(false);
  CancelPendingFrameCallbacks();
  if (session_) {
    VTCompressionSessionInvalidate(session_);
    CFRelease(session_);
    session_ = nullptr;
  }
  if (upload_pool_ && (width != previous_width || height != previous_height)) {
    CVPixelBufferPoolRelease(upload_pool_);
    upload_pool_ = nullptr;
  }

  VTCompressionSessionRef new_session = nullptr;
  // Always prefer EnableLowLatencyRateControl on first attempt (with
  // PrioritizeEncodingSpeedOverQuality already enabled for high-res/high-fps
  // screen content). Disabling low-latency RC causes internal frame buffering,
  // bursty output, and SCStream IOSurface pool starvation.
  if (CreateCompressionSession(width, height, !retry_failed_session, &new_session) != 0) {
    next_recovery_attempt_ms_ = clock_->CurrentTimeMs() + 1000;
    return -1;
  }

  session_ = new_session;
  width_ = width;
  height_ = height;
  applied_color_matrix_ = 0;
  ResetCodecState();
  resolution_snapshot_.store((static_cast<uint64_t>(width) << 32) |
                             static_cast<uint32_t>(height));
  next_recovery_attempt_ms_ = 0;

  LOG_INFO("VideoToolbox encoder resolution changed: {}x{} -> {}x{}", previous_width,
           previous_height, width_, height_);
  return 0;
}

void VideoToolboxEncoder::Impl::TryThroughputSession() {
  if (!low_latency_active_ || throughput_trial_attempted_) return;
  throughput_trial_attempted_ = true;
  // First try enabling encoding speed priority in-place on the live
  // low-latency session without tearing down EnableLowLatencyRateControl.
  if (session_ && speed_priority_supported_.load() && !prioritize_encoding_speed_) {
    if (ApplyEncodingSpeedPriority(session_, true) == 0) {
      prioritize_encoding_speed_ = true;
      LOG_INFO("{} enabled speed priority in-place after encoder overload at {}x{}@{}",
               GetEncoderName(), width_, height_, max_fps_);
      return;
    }
  }
  // For screen content, never downgrade from EnableLowLatencyRateControl to
  // standard buffered rate control: standard RC buffers frames internally,
  // starves ScreenCaptureKit's IOSurface pool, and produces severe bursty
  // stutter. Let transport resolution/FPS adaptation handle sustained load.
  if (screen_content_) {
    LOG_INFO("{} keeping low-latency rate control under overload at {}x{}@{}",
             GetEncoderName(), width_, height_, max_fps_);
    return;
  }
  VTCompressionSessionRef replacement = nullptr;
  if (CreateCompressionSession(width_, height_, false, &replacement, /*require_speed=*/true) != 0)
    return;
  session_generation_.fetch_add(1);
  CancelPendingFrameCallbacks();
  VTCompressionSessionInvalidate(session_);
  CFRelease(session_);
  session_ = replacement;
  applied_color_matrix_ = 0;
  ResetCodecState();  // New codec configuration and IDR; never a delta from the old session.
  LOG_INFO("{} switched to standard rate control after encoder overload at {}x{}@{}",
           GetEncoderName(), width_, height_, max_fps_);
}

int VideoToolboxEncoder::Impl::ApplyBitrateProperties(VTCompressionSessionRef session,
                                                      int bitrate, bool low_latency) {
  if (!session || bitrate <= 0) {
    LOG_ERROR("Invalid VideoToolbox bitrate [{}]", bitrate);
    return -1;
  }

#if __MAC_OS_X_VERSION_MAX_ALLOWED >= 130000
  // A desktop bitrate target is a budget, not an instruction to pad simple
  // motion up to link capacity. Reserve strict CBR for non-screen sources.
  if (!low_latency && !screen_content_) {
    if (@available(macOS 13.0, *)) {
      CFNumberRef bit_rate_ref =
          CFNumberCreate(nullptr, kCFNumberSInt32Type, &bitrate);
      OSStatus cbr_status = VTSessionSetProperty(
          session, kVTCompressionPropertyKey_ConstantBitRate, bit_rate_ref);
      CFRelease(bit_rate_ref);
      if (cbr_status == noErr) {
        return 0;
      }
      LOG_WARN(
          "VideoToolbox CBR is unavailable; falling back to a constrained "
          "bitrate: status={}",
          cbr_status);
    }
  }
#endif

  CFNumberRef bit_rate_ref = CFNumberCreate(nullptr, kCFNumberSInt32Type, &bitrate);
  OSStatus average_status =
      VTSessionSetProperty(session, kVTCompressionPropertyKey_AverageBitRate, bit_rate_ref);
  CFRelease(bit_rate_ref);

  // DataRateLimits policy depends on the active rate-control mode.
  //
  // Low-latency rate control (kVTVideoEncoderSpecification_EnableLowLatency
  // RateControl): OMIT DataRateLimits entirely. Sunshine's macOS encoder
  // (src/platform/macos/vt_encoder.mm) documented — and our own measurements
  // confirm — that under low-latency RC a DataRateLimits clamp makes the
  // hardware encoder aggressively crush QP or drop frames on full-screen
  // transitions, exactly the transient where screen content needs bits.
  // AverageBitRate ALONE steers low-latency RC cleanly, so the burst
  // headroom is inherent to the controller rather than clamped by us.
  //
  // Standard rate control (the fallback path): keep the 1.5x/0.5s burst
  // window. The legacy rigid cap — exactly bitrate/8 bytes over 1.0 s —
  // clamped the encoder to the long-term average in EVERY one-second
  // slice, so a fast scroll or window drag that legitimately needs 2-3x
  // the average for 100-300 ms was crushed into blocky QP precisely when
  // the eye is tracking motion, with the damage lingering into the settled
  // frame. The 1.5x/0.5s window keeps the long-term budget governed by
  // AverageBitRate but lets short transients spend up to 1.5x average for
  // half a second. MINIRTC_VT_DISABLE_DATA_RATE_LIMITS=1 provides an
  // escape hatch that omits the clamp on this path too, for A/B checks.
  OSStatus limit_status = noErr;
  const bool omit_data_rate_limits =
      low_latency || screen_content_ || DataRateLimitsDisabledFromEnv();
  if (!omit_data_rate_limits) {
    // 1.5x average bitrate over a 0.5 s window = (bitrate / 8) * 1.5 * 0.5 = bitrate * 3 / 32.
    int data_rate_bytes = static_cast<int>(std::max<int64_t>(1, int64_t{bitrate} * 3 / 32));
    double data_rate_seconds = 0.5;
    CFNumberRef data_rate_bytes_number =
        CFNumberCreate(nullptr, kCFNumberIntType, &data_rate_bytes);
    CFNumberRef data_rate_seconds_number =
        CFNumberCreate(nullptr, kCFNumberDoubleType, &data_rate_seconds);
    const void* data_rate_limit_values[2] = {data_rate_bytes_number,
                                             data_rate_seconds_number};
    CFArrayRef data_rate_limits =
        CFArrayCreate(nullptr, data_rate_limit_values, 2, &kCFTypeArrayCallBacks);
    limit_status =
        VTSessionSetProperty(session, kVTCompressionPropertyKey_DataRateLimits, data_rate_limits);
    CFRelease(data_rate_bytes_number);
    CFRelease(data_rate_seconds_number);
    CFRelease(data_rate_limits);
  }

  if (average_status != noErr || limit_status != noErr) {
    LOG_ERROR("Failed to set VideoToolbox bitrate [{}]: average={}, limit={}", bitrate,
              average_status, limit_status);
    return -1;
  }

  return 0;
}

int VideoToolboxEncoder::Impl::ApplyEncodingSpeedPriority(
    VTCompressionSessionRef session, bool prioritize_speed) {
  if (!session) {
    return -1;
  }

  OSStatus status = VTSessionSetProperty(
      session, kVTCompressionPropertyKey_PrioritizeEncodingSpeedOverQuality,
      prioritize_speed ? kCFBooleanTrue : kCFBooleanFalse);
  if (status == kVTPropertyNotSupportedErr) return -1;
  if (status != noErr) {
    LOG_WARN(
        "Failed to set VideoToolbox encoding speed priority: enabled={} status={}",
        prioritize_speed, status);
    return -1;
  }
  return 0;
}

void VideoToolboxEncoder::Impl::ApplyInputColorPropertiesLocked(
    VTCompressionSessionRef session, CVPixelBufferRef pixel_buffer) {
  if (!session || !pixel_buffer) return;
  // The untagged NV12 API contract is BT.601 (sdr_color.h), and
  // the CPU NV12 upload tags its buffers 601 explicitly. An
  // absent attachment on native input therefore means 601 as well. Only
  // an explicit ITU_R_709_2 attachment (Wave 6C SCK native capture)
  // selects the 709 family.
  int matrix = chroma_format_ == MiniRtcVideoChromaFormat::Yuv444 ? 709 : 601;
  if (CFTypeRef attachment = CVBufferCopyAttachment(
          pixel_buffer, kCVImageBufferYCbCrMatrixKey, nullptr)) {
    if (CFEqual(attachment, kCVImageBufferYCbCrMatrix_ITU_R_709_2)) {
      matrix = 709;
    }
    CFRelease(attachment);
  }
  if (pq_input_) matrix = 2020;
  if (matrix == applied_color_matrix_) return;
  CFStringRef primaries = pq_input_ ? kCVImageBufferColorPrimaries_ITU_R_2020 : matrix == 709
                              ? kCVImageBufferColorPrimaries_ITU_R_709_2
                              : kCVImageBufferColorPrimaries_SMPTE_C;
  CFStringRef matrix_value = pq_input_ ? kCVImageBufferYCbCrMatrix_ITU_R_2020 : matrix == 709
                                 ? kCVImageBufferYCbCrMatrix_ITU_R_709_2
                                 : kCVImageBufferYCbCrMatrix_ITU_R_601_4;
  // BT.709 and sRGB share the ITU_R_709_2 transfer function; Apple's 601
  // decode default pairs with it as well (hardware-verified matrix/pri/
  // transfer triple on unsignaled streams: 601/SMPTE_C/709).
  const OSStatus s1 = VTSessionSetProperty(
      session, kVTCompressionPropertyKey_ColorPrimaries, primaries);
  const OSStatus s2 = VTSessionSetProperty(
      session, kVTCompressionPropertyKey_TransferFunction,
      pq_input_ ? kCVImageBufferTransferFunction_SMPTE_ST_2084_PQ : kCVImageBufferTransferFunction_ITU_R_709_2);
  const OSStatus s3 = VTSessionSetProperty(
      session, kVTCompressionPropertyKey_YCbCrMatrix, matrix_value);
  if (s1 != noErr || s2 != noErr || s3 != noErr) {
    LOG_WARN("VideoToolbox color session properties rejected: {}/{}/{} "
             "(bitstream VUI stays unspecified)", (int)s1, (int)s2, (int)s3);
    return;
  }
  LOG_INFO("VideoToolbox bitstream color signaling: BT.{} "
           "(VUI color_description)", matrix);
  applied_color_matrix_ = matrix;
}

void VideoToolboxEncoder::Impl::ApplyRefreshPropertiesLocked(
    VTCompressionSessionRef session, bool active) {
  // Two frames at 1.5x spend at most one extra frame's target budget.
  // Use the current transport target even when it changed during the pulse.
  // Never mutate kVTCompressionPropertyKey_Quality mid-stream on VideoToolbox:
  // it causes frame-size spikes and hardware pipeline stalls on Apple Silicon.
  const int bitrate = active ? static_cast<int>(std::min<int64_t>(
      max_bitrate_, int64_t{average_bitrate_} * 3 / 2)) : average_bitrate_;
  if (bitrate == applied_bitrate_) return;
  if (ApplyBitrateProperties(session, bitrate, low_latency_active_) == 0) {
    applied_bitrate_ = bitrate;
  }
}

void VideoToolboxEncoder::Impl::ResetCodecState() {
  // A newly created compression session must emit a key frame before any
  // delta frame at the new resolution.
  seq_ = 0;
  force_idr_ = true;
  refresh_frames_remaining_ = -1;
  last_refresh_ms_ = 0;
  {
    lock_guard<mutex> guard(callback_lock_);
    consecutive_dropped_outputs_ = 0;
    awaiting_first_realtime_output_ = low_latency_active_;
  }
  // Chroma truth belongs to the session generation: a rebuilt session
  // re-verifies from its own first emitted keyframe SPS.
  verified_chroma_idc_.store(-1);
  if (!hevc_) {
    lock_guard<mutex> parser_guard(h264_parser_lock_);
    h264_bitstream_parser_.Reset();
    h264_parser_generation_ = session_generation_.load();
  }
}

static CVPixelBufferRef CopyNV12ToPixelBuffer(const uint8_t* source, size_t width,
                                             size_t height, CVPixelBufferPoolRef& pool) {
  if (!pool) {
    NSDictionary* attributes = @{
      (id)kCVPixelBufferWidthKey : @(width),
      (id)kCVPixelBufferHeightKey : @(height),
      (id)kCVPixelBufferPixelFormatTypeKey : @(kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange),
      (id)kCVPixelBufferIOSurfacePropertiesKey : @{}
    };
    if (CVPixelBufferPoolCreate(nullptr, nullptr, (__bridge CFDictionaryRef)attributes,
                                &pool) != kCVReturnSuccess) return nullptr;
  }
  CVPixelBufferRef pixelBuffer = nullptr;
  if (CVPixelBufferPoolCreatePixelBuffer(nullptr, pool, &pixelBuffer) != kCVReturnSuccess)
    return nullptr;
  if (CVPixelBufferLockBaseAddress(pixelBuffer, 0) != kCVReturnSuccess) {
    CVPixelBufferRelease(pixelBuffer);
    return nullptr;
  }
  for (size_t plane = 0; plane < 2; ++plane) {
    auto* destination = static_cast<uint8_t*>(CVPixelBufferGetBaseAddressOfPlane(pixelBuffer, plane));
    const size_t stride = CVPixelBufferGetBytesPerRowOfPlane(pixelBuffer, plane);
    const size_t rows = plane == 0 ? height : height / 2;
    if (width == stride) {
      std::memcpy(destination, source, width * rows);
    } else {
      for (size_t row = 0; row < rows; ++row)
        std::memcpy(destination + row * stride, source + row * width, width);
    }
    source += width * rows;
  }

  // Tag the BT.601 matrix explicitly so the encoder cannot guess BT.709
  // from the resolution. The MiniRTC wire contract (src/api/sdr_color.h)
  // is BT.601 limited-range NV12 end-to-end: the decoder's PixelColor()
  // reads this same attachment on output and only normalizes when the
  // matrix disagrees, so encode-side tagging and decode-side reading must
  // match exactly. Without the tag, VideoToolbox on a 1080p+ upload can
  // silently assume BT.709, and the remote decode then applies a 709->601
  // matrix shift on already-601 content — a visible color shift on skin
  // tones and saturated UI accents.
  CVBufferSetAttachment(pixelBuffer, kCVImageBufferYCbCrMatrixKey,
                        kCVImageBufferYCbCrMatrix_ITU_R_601_4,
                        kCVAttachmentMode_ShouldPropagate);

  CVPixelBufferUnlockBaseAddress(pixelBuffer, 0);
  return pixelBuffer;
}

int VideoToolboxEncoder::Impl::Encode(const RawFrame& raw_frame,
                                      function<int(const EncodedFrame&)> on_encoded_image) {
  lock_guard<mutex> guard(lock_);

  const int raw_width = static_cast<int>(raw_frame.Width());
  const int raw_height = static_cast<int>(raw_frame.Height());
  const uint64_t expected_size =
      static_cast<uint64_t>(raw_frame.Width()) * raw_frame.Height() * 3 / 2;
  const MiniRtcNativeVideoFrame* native_frame = raw_frame.NativeFrame();
  const bool has_native_pixel_buffer =
      native_frame &&
      native_frame->type == MiniRtcNativeVideoFrameCVPixelBuffer &&
      native_frame->payload.cv_pixel_buffer;
  if (raw_width <= 0 || raw_height <= 0 || raw_width % 2 != 0 ||
      raw_height % 2 != 0 ||
      (!has_native_pixel_buffer &&
       (!raw_frame.Buffer() || raw_frame.Size() < expected_size))) {
    LOG_ERROR("Invalid NV12 frame for VideoToolbox: {}x{}, size={}",
              raw_width, raw_height, raw_frame.Size());
    return -1;
  }

  CVPixelBufferRef pixel_buffer = nullptr;
  if (has_native_pixel_buffer) {
    pixel_buffer = static_cast<CVPixelBufferRef>(
        native_frame->payload.cv_pixel_buffer);
    const OSType pixel_format = CVPixelBufferGetPixelFormatType(pixel_buffer);
    // 4:4:4 input is accepted unconditionally: the bitstream chroma follows
    // the encoder profile, not the input format. Shared capture can feed the
    // same xf44 buffers to mixed peers — 444-negotiated sessions encode true
    // color, 420-negotiated sessions let VideoToolbox decimate internally.
    const bool format_ok =
        pixel_format == kCVPixelFormatType_420YpCbCr8BiPlanarVideoRange ||
        pixel_format == kCVPixelFormatType_420YpCbCr8BiPlanarFullRange ||
        pixel_format == kCVPixelFormatType_444YpCbCr10BiPlanarFullRange ||
        pixel_format == kCVPixelFormatType_444YpCbCr10BiPlanarVideoRange ||
        pixel_format == kCVPixelFormatType_444YpCbCr8BiPlanarVideoRange ||
        pixel_format == kCVPixelFormatType_444YpCbCr8BiPlanarFullRange;
    if (CVPixelBufferGetWidth(pixel_buffer) != raw_frame.Width() ||
        CVPixelBufferGetHeight(pixel_buffer) != raw_frame.Height() ||
        !CVPixelBufferIsPlanar(pixel_buffer) ||
        CVPixelBufferGetPlaneCount(pixel_buffer) < 2 || !format_ok) {
      LOG_ERROR(
          "Invalid native CVPixelBuffer for VideoToolbox: {}x{}, format={}",
          CVPixelBufferGetWidth(pixel_buffer),
          CVPixelBufferGetHeight(pixel_buffer), pixel_format);
      return -1;
    }
  }

  bool pq = false;
  if (hevc_ && pixel_buffer) {
    const auto fmt = CVPixelBufferGetPixelFormatType(pixel_buffer);
    if (fmt == kCVPixelFormatType_444YpCbCr10BiPlanarFullRange ||
        fmt == kCVPixelFormatType_444YpCbCr10BiPlanarVideoRange) {
      if (const auto tf = CVBufferCopyAttachment(pixel_buffer, kCVImageBufferTransferFunctionKey, nullptr)) {
        pq = CFEqual(tf, kCVImageBufferTransferFunction_SMPTE_ST_2084_PQ);
        CFRelease(tf);
      }
    }
  }
  const bool changed_transfer = pq != pq_input_;
  pq_input_ = pq;
  const bool recovering =
      !session_ || failed_generation_.load() == session_generation_.load();
  if (recovering && clock_->CurrentTimeMs() < next_recovery_attempt_ms_) {
    return -1;
  }
  if (recovering || changed_transfer || raw_width != width_ || raw_height != height_) {
    if (ResetEncodeResolution(raw_width, raw_height) != 0) {
      LOG_ERROR("Failed to reset VideoToolbox encoder resolution to {}x{}",
                raw_width, raw_height);
      return -1;
    }
    if (recovering) {
      next_recovery_attempt_ms_ = clock_->CurrentTimeMs() + 1000;
      LOG_INFO("VideoToolbox encoder session recovered at {}x{}", raw_width,
               raw_height);
    }
    overload_requested_.store(false, std::memory_order_relaxed);
  } else if (overload_requested_.exchange(false, std::memory_order_relaxed)) {
    TryThroughputSession();
  }
  if (has_native_pixel_buffer) {
    CVPixelBufferRetain(pixel_buffer);
  } else {
    pixel_buffer = CopyNV12ToPixelBuffer(raw_frame.Buffer(), raw_width, raw_height, upload_pool_);
    if (!pixel_buffer) {
      LOG_ERROR("Failed to upload VideoToolbox pixel buffer [{}x{}]", raw_width, raw_height);
      return -1;
    }
  }

  // Crisp-refresh pulse: cooldown-gated so intermittent interactive motion
  // never thrashes VTSessionSetProperty every 200-500 ms. Also skip boosting
  // if the encoder recently dropped frames. Always restore a completed pulse
  // before evaluating a new request so a cooldown-suppressed request can never
  // leave the boosted bitrate stuck.
  if (refresh_frames_remaining_ == 0 && session_) {
    ApplyRefreshPropertiesLocked(session_, false);
    refresh_frames_remaining_ = -1;
  }
  if (quality_refresh_pending_.exchange(0, std::memory_order_acq_rel) != 0 &&
      session_) {
    const int64_t now_ms = clock_->CurrentTimeMs();
    int dropped_streak = 0;
    {
      lock_guard<mutex> cb_guard(callback_lock_);
      dropped_streak = consecutive_dropped_outputs_;
    }
    const bool cooldown_elapsed =
        last_refresh_ms_ == 0 || (now_ms - last_refresh_ms_) >= kRefreshCooldownMs;
    if (cooldown_elapsed && dropped_streak == 0 && refresh_frames_remaining_ < 0) {
      last_refresh_ms_ = now_ms;
      ApplyRefreshPropertiesLocked(session_, true);
      refresh_frames_remaining_ = kRefreshFrameCount;
      LOG_INFO("{} crisp refresh pulse: boosted budget for {} frames",
               GetEncoderName(), kRefreshFrameCount);
    }
  }

#ifdef SAVE_RECEIVED_NV12_STREAM
  if (raw_frame.Buffer()) {
    fwrite(raw_frame.Buffer(), 1, raw_frame.Size(), file_nv12_);
  } else if (native_frame) {
    vector<uint8_t> packed_nv12(expected_size);
    if (native_frame->copy_to_nv12(native_frame->owner, packed_nv12.data(),
                                   packed_nv12.size()) == 0) {
      fwrite(packed_nv12.data(), 1, packed_nv12.size(), file_nv12_);
    }
  }
#endif

  // Stamp the session color properties from the input matrix before the
  // first frame of every session (applied_color_matrix_ resets in
  // ResetEncodeResolution) and whenever the input matrix family changes.
  ApplyInputColorPropertiesLocked(session_, pixel_buffer);

  CMTime pts = CMTimeMake(raw_frame.CapturedTimestamp(), 1000000);
  // Timer-driven periodic IDR is disabled for screen content (infinite GOP,
  // demand-driven keyframes only — see the MaxKeyFrameInterval comment in
  // TryCompressionSession). The sequence counter still advances so camera
  // content keeps its configured cadence, and force_idr_ continues to cover
  // the first frame of every session plus every FIR/PLI.
  const int seq = seq_++;
  const int keyframe_interval = std::max(1, keyframe_interval_);
  const bool periodic_keyframe =
      !screen_content_ && seq % keyframe_interval == 0;
  const bool force_idr_requested = force_idr_.exchange(false);
  const bool force_keyframe = periodic_keyframe || force_idr_requested;
  const auto restore_force_idr_request = [this, force_idr_requested] {
    if (force_idr_requested) {
      force_idr_.store(true);
    }
  };
  CFDictionaryRef frame_options = nullptr;
  if (force_keyframe) {
    const void* keys[] = {kVTEncodeFrameOptionKey_ForceKeyFrame};
    const void* values[] = {kCFBooleanTrue};
    frame_options = CFDictionaryCreate(nullptr, keys, values, 1, &kCFTypeDictionaryKeyCallBacks,
                                       &kCFTypeDictionaryValueCallBacks);
    if (!frame_options) {
      CFRelease(pixel_buffer);
      restore_force_idr_request();
      LOG_ERROR("Failed to create VideoToolbox keyframe options");
      return -1;
    }
  }

  void* frame_callback =
      RegisterFrameCallback(std::move(on_encoded_image));
  if (!frame_callback) {
    CFRelease(pixel_buffer);
    if (frame_options) {
      CFRelease(frame_options);
    }
    restore_force_idr_request();
    return -1;
  }

  OSStatus status = VTCompressionSessionEncodeFrame(
      session_, pixel_buffer, pts, kCMTimeInvalid, frame_options,
      frame_callback, nullptr);
  CFRelease(pixel_buffer);
  if (frame_options) {
    CFRelease(frame_options);
  }
  if (status != noErr) {
    CancelFrameCallback(frame_callback);
    restore_force_idr_request();
    RecordSessionFailure(status, session_generation_.load());
    LOG_ERROR("VTCompressionSessionEncodeFrame failed: {}", status);
    return -2;
  }

  // Gate the first IDR of each session generation. A driver may accept the
  // RExt profile and emit Main anyway. Finish this one submission before
  // returning so the desktop fallback can retry the same source frame.
  if (chroma_format_ == MiniRtcVideoChromaFormat::Yuv444 && force_keyframe) {
    if (VTCompressionSessionCompleteFrames(session_, pts) != noErr ||
        verified_chroma_idc_.load() != 3) return -1;
  }

  // VT accepts frames asynchronously. Restoring here can change the budget
  // while the final refresh frame is still being processed by the driver.
  if (refresh_frames_remaining_ > 0) --refresh_frames_remaining_;

  if (has_native_pixel_buffer && !native_input_logged_.exchange(true)) {
    LOG_INFO(
        "macOS ScreenCaptureKit-to-VideoToolbox native NV12 path enabled");
  }

  return 0;
}

void* VideoToolboxEncoder::Impl::RegisterFrameCallback(
    function<int(const EncodedFrame&)> callback) {
  if (!callback) {
    return nullptr;
  }

  FrameCallbackContext context{std::move(callback),
                               session_generation_.load()};

  lock_guard<mutex> guard(callback_lock_);
  if (shutting_down_) {
    return nullptr;
  }

  uintptr_t gen = next_frame_callback_gen_++;
  if (gen == 0) gen = next_frame_callback_gen_++;
  uintptr_t token = 0;
  bool inserted = false;
  for (size_t probe = 0; probe < kCallbackSlotCount; ++probe) {
    const size_t idx = (next_callback_slot_ + probe) & kCallbackSlotMask;
    if (!callback_slots_[idx].in_use) {
      token = (gen << kCallbackSlotBits) | static_cast<uintptr_t>(idx);
      if (token == 0) token = (static_cast<uintptr_t>(1) << kCallbackSlotBits) | static_cast<uintptr_t>(idx);
      callback_slots_[idx].token = token;
      callback_slots_[idx].in_use = true;
      callback_slots_[idx].context = std::move(context);
      next_callback_slot_ = (idx + 1) & kCallbackSlotMask;
      inserted = true;
      break;
    }
  }
  if (!inserted) {
    do {
      token = (gen << kCallbackSlotBits) | kCallbackSlotMask;
      ++gen;
      next_frame_callback_gen_ = gen;
    } while (token == 0 ||
             pending_callbacks_overflow_.find(token) !=
                 pending_callbacks_overflow_.end());
    pending_callbacks_overflow_.emplace(token, std::move(context));
  }
  frames_in_flight_.fetch_add(1, std::memory_order_acq_rel);
  return reinterpret_cast<void*>(token);
}

bool VideoToolboxEncoder::Impl::TakeFrameCallback(
    void* source_frame_ref_con, bool has_output, bool dropped, FrameCallbackContext* context) {
  if (!source_frame_ref_con || !context) {
    return false;
  }

  lock_guard<mutex> guard(callback_lock_);
  const uintptr_t token = reinterpret_cast<uintptr_t>(source_frame_ref_con);
  CallbackSlot& slot = callback_slots_[token & kCallbackSlotMask];
  if (slot.in_use && slot.token == token) {
    *context = std::move(slot.context);
    slot.context = {};
    slot.token = 0;
    slot.in_use = false;
  } else if (!pending_callbacks_overflow_.empty()) {
    auto it = pending_callbacks_overflow_.find(token);
    if (it == pending_callbacks_overflow_.end()) {
      return false;
    }
    *context = std::move(it->second);
    pending_callbacks_overflow_.erase(it);
  } else {
    return false;
  }
  frames_in_flight_.fetch_sub(1, std::memory_order_acq_rel);
  if (shutting_down_ || context->generation != session_generation_.load()) {
    return false;
  }
  if (has_output) {
    consecutive_dropped_outputs_ = 0;
    awaiting_first_realtime_output_ = false;
  } else if (dropped && ++consecutive_dropped_outputs_ == 8) {
    if (awaiting_first_realtime_output_) {
      // RTVC can accept the configuration and drop every input. Let the encode
      // queue open standard rate control once at the same size and frame rate.
      failed_generation_.store(context->generation);
      LOG_WARN("{} dropped its first 8 frames; retrying with standard rate control", GetEncoderName());
    } else {
      LOG_WARN("{} dropped 8 consecutive frames at generation {}", GetEncoderName(), context->generation);
    }
  }
  ++active_callbacks_;
  return true;
}

void VideoToolboxEncoder::Impl::CancelFrameCallback(void* context) {
  if (!context) {
    return;
  }
  lock_guard<mutex> guard(callback_lock_);
  const uintptr_t token = reinterpret_cast<uintptr_t>(context);
  CallbackSlot& slot = callback_slots_[token & kCallbackSlotMask];
  bool erased = false;
  if (slot.in_use && slot.token == token) {
    slot.context = {};
    slot.token = 0;
    slot.in_use = false;
    erased = true;
  } else if (!pending_callbacks_overflow_.empty()) {
    erased = pending_callbacks_overflow_.erase(token) != 0;
  }
  if (erased) {
    frames_in_flight_.fetch_sub(1, std::memory_order_acq_rel);
  }
}

void VideoToolboxEncoder::Impl::CancelPendingFrameCallbacks() {
  lock_guard<mutex> guard(callback_lock_);
  // Frames still pending here were submitted but will never produce output:
  // the session is being torn down. Each one is a consumed in-flight
  // registration, so the count drops by however many were outstanding.
  size_t pending_count = pending_callbacks_overflow_.size();
  pending_callbacks_overflow_.clear();
  for (auto& slot : callback_slots_) {
    if (slot.in_use) {
      ++pending_count;
      slot.context = {};
      slot.token = 0;
      slot.in_use = false;
    }
  }
  frames_in_flight_.fetch_sub(static_cast<int>(pending_count),
                              std::memory_order_acq_rel);
}

void VideoToolboxEncoder::Impl::FinishActiveCallback() {
  lock_guard<mutex> guard(callback_lock_);
  if (active_callbacks_ > 0) {
    --active_callbacks_;
  }
  if (active_callbacks_ == 0) {
    callback_cv_.notify_all();
  }
}

void VideoToolboxEncoder::Impl::WaitForActiveCallbacks() {
  unique_lock<mutex> lock(callback_lock_);
  callback_cv_.wait(lock, [this] { return active_callbacks_ == 0; });
}

void VideoToolboxEncoder::Impl::RecordSessionFailure(OSStatus status,
                                                    uint64_t generation) {
  if (generation != session_generation_.load()) return;
  auto failed = failed_generation_.load();
  while (failed < generation) {
    if (failed_generation_.compare_exchange_weak(failed, generation)) {
      LOG_ERROR("VideoToolbox encoder session failed: status={}, generation={}; "
                "recreating on the encode queue", status, generation);
      return;
    }
  }
}




namespace {
// Render one CF property value compactly: booleans/numbers as literals,
// strings inline, arrays joined, everything else as its type description.
std::string DescribeCFValue(CFTypeRef value) {
  if (!value) return "<null>";
  const CFTypeID type = CFGetTypeID(value);
  if (type == CFBooleanGetTypeID()) {
    return CFBooleanGetValue((CFBooleanRef)value) ? "true" : "false";
  }
  if (type == CFNumberGetTypeID()) {
    double d = 0;
    CFNumberGetValue((CFNumberRef)value, kCFNumberDoubleType, &d);
    char buf[64];
    if (d == static_cast<double>(static_cast<long long>(d))) {
      snprintf(buf, sizeof(buf), "%lld", static_cast<long long>(d));
    } else {
      snprintf(buf, sizeof(buf), "%.4g", d);
    }
    return buf;
  }
  if (type == CFStringGetTypeID()) {
    char buf[256];
    if (CFStringGetCString((CFStringRef)value, buf, sizeof(buf),
                           kCFStringEncodingUTF8)) {
      return buf;
    }
    return "<string>";
  }
  if (type == CFArrayGetTypeID()) {
    std::string out = "[";
    const CFIndex count = CFArrayGetCount((CFArrayRef)value);
    for (CFIndex i = 0; i < count; ++i) {
      if (i) out += ",";
      out += DescribeCFValue(CFArrayGetValueAtIndex((CFArrayRef)value, i));
    }
    out += "]";
    return out;
  }
  CFStringRef desc = CFCopyTypeIDDescription(type);
  std::string out = "<cf:";
  if (desc) {
    char buf[128];
    if (CFStringGetCString(desc, buf, sizeof(buf), kCFStringEncodingUTF8))
      out += buf;
    CFRelease(desc);
  }
  out += ">";
  return out;
}

std::string ReadSessionProperty(VTCompressionSessionRef session,
                                CFStringRef key, const char* name) {
  CFTypeRef value = nullptr;
  const OSStatus status =
      VTSessionCopyProperty(session, key, nullptr, &value);
  std::string out = name;
  out += "=";
  if (status != noErr) {
    out += "<err:";
    out += std::to_string(static_cast<int>(status));
    out += ">";
  } else {
    out += DescribeCFValue(value);
  }
  if (value) CFRelease(value);
  return out;
}
}  // namespace

std::string VideoToolboxEncoder::Impl::DumpSessionConfiguration() const {
  // Encode() is the only writer of session_ and it runs on the encode queue;
  // this diagnostic is invoked from probe tooling between submissions, so a
  // const read without lock_ is race-free there.
  VTCompressionSessionRef session = session_;
  if (!session) return "";
  std::string out;
  auto append = [&](const std::string& field) {
    if (!out.empty()) out += " ";
    out += field;
  };
  append(ReadSessionProperty(session, kVTCompressionPropertyKey_ProfileLevel,
                             "profile"));
  append(ReadSessionProperty(session, kVTCompressionPropertyKey_RealTime,
                             "realtime"));
  append(ReadSessionProperty(session,
                             kVTCompressionPropertyKey_ExpectedFrameRate,
                             "expected_fps"));
  append(ReadSessionProperty(session,
                             kVTCompressionPropertyKey_MaxFrameDelayCount,
                             "max_frame_delay"));
  append(ReadSessionProperty(session,
                             kVTCompressionPropertyKey_AllowFrameReordering,
                             "frame_reorder"));
  append(ReadSessionProperty(session, kVTCompressionPropertyKey_AverageBitRate,
                             "avg_bitrate"));
  append(ReadSessionProperty(session, kVTCompressionPropertyKey_DataRateLimits,
                             "data_rate_limits"));
  append(ReadSessionProperty(
      session, kVTCompressionPropertyKey_PrioritizeEncodingSpeedOverQuality,
      "speed_over_quality"));
  append(ReadSessionProperty(session,
                             kVTCompressionPropertyKey_MaxKeyFrameInterval,
                             "max_keyframe_interval"));
  append(ReadSessionProperty(session,
                             kVTCompressionPropertyKey_MoreFramesBeforeStart,
                             "more_frames_before_start"));
#if __MAC_OS_X_VERSION_MAX_ALLOWED >= 130000
  append(ReadSessionProperty(session, kVTCompressionPropertyKey_ConstantBitRate,
                             "constant_bitrate"));
#endif
#if TARGET_OS_OSX && __MAC_OS_X_VERSION_MAX_ALLOWED >= 150000
  if (@available(macOS 15.0, *)) {
    append(ReadSessionProperty(session,
                               kVTCompressionPropertyKey_SpatialAdaptiveQPLevel,
                               "spatial_aq"));
  }
#endif
  append("low_latency_rc=" +
         std::string(low_latency_active_ ? "requested" : "not_requested"));
  // Encoder identity: which concrete encoder instance VideoToolbox selected.
  append(ReadSessionProperty(session, kVTCompressionPropertyKey_EncoderID,
                             "encoder_id"));
  append(ReadSessionProperty(
      session, kVTCompressionPropertyKey_UsingHardwareAcceleratedVideoEncoder,
      "hardware_accelerated"));
  return out;
}

int VideoToolboxEncoder::Impl::ForceIdr() {
  force_idr_ = true;
  return 0;
}

int VideoToolboxEncoder::Impl::SetTargetBitrate(int bitrate) {
  lock_guard<mutex> guard(lock_);
  if (bitrate <= 0) return -1;

  average_bitrate_ = ClampEncoderTargetBitrate(bitrate, max_bitrate_);
  if (average_bitrate_ != bitrate) {
    LOG_WARN("VideoToolbox target bitrate clamped: requested={} max={}",
             bitrate, max_bitrate_);
  }
  if (!session_) return -1;
  // If a crisp-refresh pulse is active, defer applying the new baseline until
  // the pulse restores so we don't thrash VTSessionSetProperty mid-pulse.
  if (refresh_frames_remaining_ >= 0) return 0;
  // Skip tiny (<5%) BWE jitter updates to avoid perturbing Apple Silicon's
  // hardware rate controller with redundant VTSessionSetProperty calls.
  if (applied_bitrate_ > 0 &&
      std::abs(int64_t{average_bitrate_} - int64_t{applied_bitrate_}) * 20 <
          int64_t{applied_bitrate_}) {
    return 0;
  }
  if (ApplyBitrateProperties(session_, average_bitrate_, low_latency_active_) != 0) {
    return -1;
  }
  applied_bitrate_ = average_bitrate_;
  return 0;
}

void VideoToolboxEncoder::Impl::SetMaxBitrate(int max_bitrate) {
  if (max_bitrate <= 0) return;
  lock_guard<mutex> guard(lock_);
  max_bitrate_ = std::clamp(max_bitrate, 1'000'000, kMaxCustomBitrateBps);
}

int VideoToolboxEncoder::Impl::SetTargetFrameRate(int frame_rate) {
  lock_guard<mutex> guard(lock_);
  if (!session_ || frame_rate < 1 || frame_rate > 144) return -1;
  if (frame_rate == max_fps_) return 0;
  CFNumberRef fps = CFNumberCreate(nullptr, kCFNumberIntType, &frame_rate);
  const OSStatus status = VTSessionSetProperty(
      session_, kVTCompressionPropertyKey_ExpectedFrameRate, fps);
  CFRelease(fps);
  if (status != noErr) return -1;
  max_fps_ = frame_rate;
  return 0;
}

int VideoToolboxEncoder::Impl::SetPrioritizeEncodingSpeedOverQuality(
    bool prioritize_speed) {
  lock_guard<mutex> guard(lock_);
  if (!session_ || !SupportsDynamicEncodingSpeedPriority()) {
    return -1;
  }
  if (ApplyEncodingSpeedPriority(session_, prioritize_speed) != 0) {
    return -1;
  }

  prioritize_encoding_speed_ = prioritize_speed;
  LOG_INFO("VideoToolbox encoding speed priority [{}]",
           prioritize_speed ? "ON" : "OFF");
  return 0;
}

int VideoToolboxEncoder::Impl::GetResolution(int* width, int* height) {
  const uint64_t resolution = resolution_snapshot_.load();
  if (width) *width = static_cast<int>(resolution >> 32);
  if (height) *height = static_cast<int>(resolution & 0xffffffffU);
  return resolution != 0 ? 0 : -1;
}

void VideoToolboxEncoder::Impl::CompressionOutputCallback(void* outputCallbackRefCon,
                                                          void* sourceFrameRefCon, OSStatus status,
                                                          VTEncodeInfoFlags infoFlags,
                                                          CMSampleBufferRef sampleBuffer) {
  VideoToolboxEncoder::Impl* encoder =
      static_cast<VideoToolboxEncoder::Impl*>(outputCallbackRefCon);
  if (!encoder) {
    return;
  }

  FrameCallbackContext context;
  const bool has_output = status == noErr && sampleBuffer && CMSampleBufferDataIsReady(sampleBuffer);
  const bool dropped = status == noErr && (infoFlags & kVTEncodeInfo_FrameDropped) != 0;
  if (!encoder->TakeFrameCallback(sourceFrameRefCon, has_output, dropped, &context)) {
    return;
  }

  struct ActiveCallbackGuard {
    VideoToolboxEncoder::Impl* encoder;
    ~ActiveCallbackGuard() { encoder->FinishActiveCallback(); }
  } callback_guard{encoder};

  if (status != noErr) {
    // Never rebuild or acquire lock_ from an output callback: EncodeFrame and
    // session invalidation can be waiting for this callback to return.
    encoder->RecordSessionFailure(status, context.generation);
    return;
  }
  if (!has_output) return;
  encoder->HandleEncodedSampleBuffer(sampleBuffer, std::move(context));
}

void VideoToolboxEncoder::Impl::HandleEncodedSampleBuffer(
    CMSampleBufferRef sampleBuffer, FrameCallbackContext context) {
  CMFormatDescriptionRef formatDesc = CMSampleBufferGetFormatDescription(sampleBuffer);
  if (!formatDesc) {
    LOG_ERROR("VideoToolbox sample has no format description");
    return;
  }

  CFArrayRef attachments = CMSampleBufferGetSampleAttachmentsArray(sampleBuffer, true);
  if (!attachments || CFArrayGetCount(attachments) == 0) {
    LOG_ERROR("VideoToolbox sample has no attachments");
    return;
  }

  CFDictionaryRef dict = (CFDictionaryRef)CFArrayGetValueAtIndex(attachments, 0);
  const bool isKeyframe =
      CFDictionaryGetValue(dict, kCMSampleAttachmentKey_NotSync) != kCFBooleanTrue;
  auto get_parameter_set = hevc_ ? CMVideoFormatDescriptionGetHEVCParameterSetAtIndex
                                 : CMVideoFormatDescriptionGetH264ParameterSetAtIndex;
  int length_bytes = 0;
  size_t set_count = 0;
  OSStatus status = get_parameter_set(formatDesc, 0, nullptr, nullptr, &set_count, &length_bytes);
  if (status != noErr || (length_bytes != 1 && length_bytes != 2 && length_bytes != 4)) {
    LOG_ERROR("Invalid VideoToolbox NAL length field: status={}, bytes={}", status, length_bytes);
    return;
  }

  CMBlockBufferRef dataBuffer = CMSampleBufferGetDataBuffer(sampleBuffer);
  const size_t totalLength = dataBuffer ? CMBlockBufferGetDataLength(dataBuffer) : 0;
  if (!totalLength) {
    LOG_ERROR("VideoToolbox sample has no encoded data");
    return;
  }
  constexpr uint8_t startCode[4] = {0, 0, 0, 1};

  if (isKeyframe && hevc_ && verified_chroma_idc_.load() < 0) {
    // Hardware ground truth: parse the SPS the encoder ACTUALLY emitted. A
    // successfully-applied profile string is not evidence — VideoToolbox
    // accepts Main_AutoLevel with 4:4:4 input and silently emits 4:2:0. The
    // SPS is the only trustworthy signal (D10-G3 PoC methodology).
    for (size_t i = 0; i < set_count; ++i) {
      const uint8_t* ps = nullptr;
      size_t ps_size = 0;
      if (get_parameter_set(formatDesc, i, &ps, &ps_size, nullptr, nullptr) != noErr ||
          !ps || ps_size < 4)
        continue;
      const unsigned nalu_type = (ps[0] >> 1) & 0x3f;
      if (nalu_type != 33) continue;  // SPS only
      const auto parsed = ParseHevcSpsChroma(ps, ps_size);
      if (!parsed) {
        LOG_WARN("{} emitted an unparseable SPS; chroma verification impossible",
                 GetEncoderName());
        verified_chroma_idc_.store(0);  // unknown, never claim 444
        break;
      }
      verified_chroma_idc_.store(parsed->chroma_format_idc);
      const bool true_color_active = parsed->chroma_format_idc == 3;
      if (chroma_format_ == MiniRtcVideoChromaFormat::Yuv444) {
        if (true_color_active) {
          LOG_INFO(
              "VT HEVC true-color ACTIVE: chroma_format_idc=3, "
              "bit_depth_luma={}, bit_depth_chroma={}, profile_idc={}",
              parsed->bit_depth_luma_minus8 + 8, parsed->bit_depth_chroma_minus8 + 8,
              parsed->general_profile_idc);
        } else {
          LOG_WARN("VideoToolbox did not produce 4:4:4 (chroma_format_idc={})",
                   parsed->chroma_format_idc);
        }
      } else if (!chroma_verification_logged_.exchange(true)) {
        LOG_INFO("VT HEVC encoder active chroma_format_idc={} bit_depth={} profile_idc={}",
                 parsed->chroma_format_idc, parsed->bit_depth_luma_minus8 + 8,
                 parsed->general_profile_idc);
      }
      break;
    }
  }

  if (chroma_format_ == MiniRtcVideoChromaFormat::Yuv444 && verified_chroma_idc_.load() != 3)
    return;

  size_t annexb_total_size = 0;
  if (isKeyframe) {
    for (size_t i = 0; i < set_count; ++i) {
      const uint8_t* data = nullptr;
      size_t size = 0;
      status = get_parameter_set(formatDesc, i, &data, &size, nullptr, nullptr);
      if (status != noErr || !data || !size) {
        LOG_ERROR("Failed to get VideoToolbox parameter set {}: {}", i, status);
        return;
      }
      annexb_total_size += sizeof(startCode) + size;
    }
  }

  const size_t header_size = static_cast<size_t>(length_bytes);
  char* contiguous_ptr = nullptr;
  size_t contiguous_len = 0;
  const bool is_contiguous =
      CMBlockBufferIsRangeContiguous(dataBuffer, 0, totalLength) &&
      CMBlockBufferGetDataPointer(dataBuffer, 0, &contiguous_len, nullptr,
                                  &contiguous_ptr) == noErr &&
      contiguous_ptr != nullptr && contiguous_len >= totalLength;
  const auto* contiguous_bytes =
      reinterpret_cast<const uint8_t*>(contiguous_ptr);

  // First pass: validate NAL length fields and compute the exact Annex-B size
  // so we allocate the final COW EncodedFrame once with zero intermediate copy.
  for (size_t offset = 0; offset < totalLength;) {
    uint8_t header[4];
    if (header_size > totalLength - offset) {
      LOG_ERROR("Failed to read VideoToolbox NAL length");
      return;
    }
    const uint8_t* hdr = nullptr;
    if (is_contiguous) {
      hdr = contiguous_bytes + offset;
    } else {
      if (CMBlockBufferCopyDataBytes(dataBuffer, offset, header_size, header) !=
          noErr) {
        LOG_ERROR("Failed to read VideoToolbox NAL length");
        return;
      }
      hdr = header;
    }
    size_t nal_size = 0;
    for (size_t i = 0; i < header_size; ++i) nal_size = (nal_size << 8) | hdr[i];
    offset += header_size;
    if (!nal_size || nal_size > totalLength - offset) {
      LOG_ERROR("Invalid VideoToolbox NAL length: {}", nal_size);
      return;
    }
    annexb_total_size += sizeof(startCode) + nal_size;
    offset += nal_size;
  }

  const CMVideoDimensions dimensions = CMVideoFormatDescriptionGetDimensions(formatDesc);
  EncodedFrame frame(annexb_total_size,
                     static_cast<uint32_t>(dimensions.width),
                     static_cast<uint32_t>(dimensions.height));
  uint8_t* write_ptr = frame.MutableBuffer();
  if (!write_ptr && annexb_total_size > 0) {
    LOG_ERROR("Failed to allocate VideoToolbox EncodedFrame buffer");
    return;
  }
  size_t written = 0;
  if (isKeyframe) {
    for (size_t i = 0; i < set_count; ++i) {
      const uint8_t* data = nullptr;
      size_t size = 0;
      status = get_parameter_set(formatDesc, i, &data, &size, nullptr, nullptr);
      if (status != noErr || !data || !size) {
        LOG_ERROR("Failed to get VideoToolbox parameter set {}: {}", i, status);
        return;
      }
      std::memcpy(write_ptr + written, startCode, sizeof(startCode));
      written += sizeof(startCode);
      std::memcpy(write_ptr + written, data, size);
      written += size;
    }
  }
  for (size_t offset = 0; offset < totalLength;) {
    uint8_t header[4];
    const uint8_t* hdr = nullptr;
    if (is_contiguous) {
      hdr = contiguous_bytes + offset;
    } else {
      if (CMBlockBufferCopyDataBytes(dataBuffer, offset, header_size, header) !=
          noErr) {
        LOG_ERROR("Failed to read VideoToolbox NAL length");
        return;
      }
      hdr = header;
    }
    size_t nal_size = 0;
    for (size_t i = 0; i < header_size; ++i) nal_size = (nal_size << 8) | hdr[i];
    offset += header_size;
    std::memcpy(write_ptr + written, startCode, sizeof(startCode));
    written += sizeof(startCode);
    if (is_contiguous) {
      std::memcpy(write_ptr + written, contiguous_bytes + offset, nal_size);
    } else if (CMBlockBufferCopyDataBytes(dataBuffer, offset, nal_size,
                                          write_ptr + written) != noErr) {
      LOG_ERROR("Failed to read VideoToolbox NAL payload");
      return;
    }
    written += nal_size;
    offset += nal_size;
  }
  frame.SetSize(written);

#ifdef SAVE_ENCODED_H264_STREAM
  if (file_h264_) fwrite(frame.Buffer(), 1, frame.Size(), file_h264_);
#endif

  frame.SetFrameType(isKeyframe ? VideoFrameType::kVideoFrameKey
                                : VideoFrameType::kVideoFrameDelta);
  frame.SetEncodedWidth(dimensions.width);
  frame.SetEncodedHeight(dimensions.height);
  frame.SetCapturedTimestamp(CMSampleBufferGetOutputPresentationTimeStamp(sampleBuffer).value);
  frame.SetEncodedTimestamp(clock_->CurrentTime());

  if (!hevc_) {
    lock_guard<mutex> parser_guard(h264_parser_lock_);
    const uint64_t current_generation = session_generation_.load();
    if (context.generation == current_generation &&
        context.generation == h264_parser_generation_) {
      h264_bitstream_parser_.ParseBitstream(frame.Buffer(), frame.Size());
      const std::optional<int> qp = h264_bitstream_parser_.GetLastSliceQp();
      if (qp) {
        // WebRTC's H264BitstreamParser reports the last slice's base QP, not
        // a macroblock-weighted frame average.
        frame.SetQp(*qp, 0, 51, false);
      }
    }
  }

  // Always invoke the completion callback, even when this frame's generation is
  // stale. The transport independently validates the generation before sending,
  // and it relies on one callback per submitted frame to release the in-flight
  // encode slot. Suppressing the call for a stale generation would leak that
  // slot and eventually stall admission entirely.
  if (context.callback) {
    context.callback(frame);
  }
}

//

VideoToolboxEncoder::VideoToolboxEncoder(std::shared_ptr<SystemClock> clock, VideoCodecType codec)
    : impl_(std::make_shared<Impl>(std::move(clock), codec)) {}

#if TARGET_OS_OSX
bool VideoToolboxEncoder::IsHardwareHevcSupported() {
  @autoreleasepool {
    NSDictionary* spec = @{
      (id)kVTVideoEncoderSpecification_RequireHardwareAcceleratedVideoEncoder : @YES
    };
    CFStringRef encoder_id = nullptr;
    OSStatus status = VTCopySupportedPropertyDictionaryForEncoder(
        MINIRTC_INIT_WIDTH, MINIRTC_INIT_HEIGHT, kCMVideoCodecType_HEVC,
        (__bridge CFDictionaryRef)spec, &encoder_id, nullptr);
    const bool supported = status == noErr && encoder_id != nullptr;
    if (encoder_id) CFRelease(encoder_id);
    return supported;
  }
}

void VideoToolboxEncoder::PrimeHardwareEncoder(VideoCodecType codec) {
  if (codec != VideoCodecType::H264 && codec != VideoCodecType::H265) return;
  @autoreleasepool {
    // Mirror the exact specification the real encoder session is created with
    // (hardware acceleration, plus low-latency rate control where available),
    // because that combination is what forces the expensive one-time hardware
    // pipeline spin-up. A bare software/default session does not warm it.
    CFMutableDictionaryRef spec = CFDictionaryCreateMutable(
        nullptr, 0, &kCFTypeDictionaryKeyCallBacks, &kCFTypeDictionaryValueCallBacks);
    if (!spec) return;
    const CMVideoCodecType cm_codec =
        codec == VideoCodecType::H265 ? kCMVideoCodecType_HEVC : kCMVideoCodecType_H264;
    CFDictionarySetValue(
        spec, codec == VideoCodecType::H265
                  ? kVTVideoEncoderSpecification_RequireHardwareAcceleratedVideoEncoder
                  : kVTVideoEncoderSpecification_EnableHardwareAcceleratedVideoEncoder,
        kCFBooleanTrue);
    if (@available(macOS 11.3, *)) {
      CFDictionarySetValue(spec, kVTVideoEncoderSpecification_EnableLowLatencyRateControl,
                           kCFBooleanTrue);
    }
    VTCompressionSessionRef session = nullptr;
    // The resolution is irrelevant to the cold start: the cost is the hardware
    // subsystem initialization, not the per-session geometry. Use the smallest
    // valid even dimensions so the prepare does minimal work.
    OSStatus status = VTCompressionSessionCreate(nullptr, 320, 180, cm_codec, spec,
                                                 nullptr, nullptr, nullptr, nullptr, &session);
    if (status == noErr && session) {
      VTCompressionSessionPrepareToEncodeFrames(session);
      VTCompressionSessionInvalidate(session);
      CFRelease(session);
    }
    CFRelease(spec);
  }
}
#endif

VideoToolboxEncoder::~VideoToolboxEncoder() = default;

int VideoToolboxEncoder::Init(const MediaCodecConfig& config) { return impl_->Init(config); }

int VideoToolboxEncoder::Encode(const RawFrame& raw_frame,
                                function<int(const EncodedFrame&)> on_encoded_image) {
  return impl_->Encode(raw_frame, on_encoded_image);
}

int VideoToolboxEncoder::ForceIdr() { return impl_->ForceIdr(); }

void VideoToolboxEncoder::RequestQualityRefresh() {
  impl_->RequestQualityRefresh();
}

int VideoToolboxEncoder::SetTargetBitrate(int bitrate) { return impl_->SetTargetBitrate(bitrate); }
void VideoToolboxEncoder::SetMaxBitrate(int max_bitrate) { impl_->SetMaxBitrate(max_bitrate); }

int VideoToolboxEncoder::SetTargetFrameRate(int frame_rate) {
  return impl_->SetTargetFrameRate(frame_rate);
}

bool VideoToolboxEncoder::SupportsDynamicEncodingSpeedPriority() const {
  return impl_->SupportsDynamicEncodingSpeedPriority();
}

void VideoToolboxEncoder::NotifyEncoderOverload() { impl_->NotifyEncoderOverload(); }

int VideoToolboxEncoder::SetPrioritizeEncodingSpeedOverQuality(
    bool prioritize_speed) {
  return impl_->SetPrioritizeEncodingSpeedOverQuality(prioritize_speed);
}

int VideoToolboxEncoder::GetResolution(int* width, int* height) const {
  return impl_->GetResolution(width, height);
}

int VideoToolboxEncoder::FramesInFlight() const { return impl_->FramesInFlight(); }

std::string VideoToolboxEncoder::GetEncoderName() const { return impl_->GetEncoderName(); }

std::string VideoToolboxEncoder::DumpSessionConfiguration() const {
  return impl_->DumpSessionConfiguration();
}
}  // namespace minirtc
