#include "minirtc.h"

#if defined(MINIRTC_DESKTOP_HEVC)
#include <x265.h>
extern "C" {
#include <libavcodec/avcodec.h>
}
#endif

bool MiniRtcCanEncodeHevc444(void) {
#if defined(MINIRTC_DESKTOP_HEVC)
  // The bundled 8-bit x265 encoder supports RExt on every desktop. Avoid a
  // speculative GPU session here: probe the actual format/size on first use.
  static const bool available = x265_api_get(8) != nullptr;
  return available;
#else
  return false;
#endif
}

bool MiniRtcCanDecodeHevc444(void) {
#if defined(MINIRTC_DESKTOP_HEVC)
  static const bool available = avcodec_find_decoder(AV_CODEC_ID_HEVC) != nullptr;
  return available;
#else
  return false;
#endif
}
