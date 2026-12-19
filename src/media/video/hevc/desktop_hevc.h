#pragma once

#include "media_codec.h"

namespace minirtc {

#if USE_CUDA && (defined(_WIN32) || (defined(__linux__) && defined(__x86_64__)))
#define MINIRTC_HEVC_CUDA_INPUT 1
// Keep the NVIDIA and x265 SDKs in separate translation units. They define
// incompatible global MASTERING_DISPLAY_INFO identifiers.
std::shared_ptr<MediaCodec> OpenCudaHevc444Encoder(std::shared_ptr<SystemClock> clock,
                                                   const MediaCodecConfig& config);
#endif

// Desktop-only backends. The encoder keeps the requested chroma even when a
// hardware session fails. The decoder checks in-band parameter sets before
// offering an access unit to hardware that only supports Main/Main10.
std::unique_ptr<MediaCodec> CreateDesktopHevcEncoder(std::shared_ptr<SystemClock> clock,
                                                     bool hardware_acceleration);
std::unique_ptr<MediaCodec> CreateDesktopHevcDecoder(std::shared_ptr<SystemClock> clock,
                                                     std::unique_ptr<MediaCodec> hardware,
                                                     bool hardware_acceleration,
                                                     bool native_video_output = false);

}  // namespace minirtc
