#pragma once

#include "media_codec.h"

namespace minirtc {

// Desktop-only backends. The encoder keeps the requested chroma even when a
// hardware session fails. The decoder checks in-band parameter sets before
// offering an access unit to hardware that only supports Main/Main10.
std::unique_ptr<MediaCodec> CreateDesktopHevcEncoder(std::shared_ptr<SystemClock> clock,
                                                     bool hardware_acceleration);
std::unique_ptr<MediaCodec> CreateDesktopHevcDecoder(std::shared_ptr<SystemClock> clock,
                                                     std::unique_ptr<MediaCodec> hardware);

}  // namespace minirtc
