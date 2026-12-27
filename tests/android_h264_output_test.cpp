// Host test: c++ -std=c++17 -Isrc/api -Isrc tests/android_h264_output_test.cpp -o /tmp/android-h264-test
#include <cassert>
#include <vector>

#include "frame/native_video_frame.h"
#include "media/mediacodec/android_h264_output.h"

int main() {
  using Bytes = std::vector<uint8_t>;
  using minirtc::android::H264Output;
  const Bytes sps{0, 0, 0, 1, 0x67, 0x42};
  const Bytes pps{0, 0, 1, 0x68, 0xce};
  const Bytes idr{0, 0, 1, 0x65, 0x88};
  Bytes delta{0, 0, 0, 1, 0x41, 0x80};
  Bytes complete = sps;
  complete.insert(complete.end(), pps.begin(), pps.end());
  complete.insert(complete.end(), idr.begin(), idr.end());

  H264Output output;
  bool key = false;
  assert(!output.Prepare(delta, key));
  output.Configure(sps);
  Bytes picture = idr;
  key = true;
  assert(!output.Prepare(picture, key));
  output.Configure(pps);
  Bytes config_only = sps;
  assert(!output.Prepare(config_only, key));
  assert(!output.Prepare(delta, key));
  key = false;  // Some components omit the sync flag.
  assert(output.Prepare(picture, key) && key && picture == complete);
  for (Bytes partial : {sps, pps}) {
    partial.insert(partial.end(), idr.begin(), idr.end());
    assert(output.Prepare(partial, key) && key && partial == complete);
  }
  key = false;
  assert(output.Prepare(delta, key) && !key);

  // A reconfigured encoder must not inherit the previous geometry's headers.
  H264Output rotated;
  picture = idr;
  key = true;
  assert(!rotated.Prepare(picture, key));
  picture = complete;
  assert(rotated.Prepare(picture, key) && picture == complete);
  picture = idr;
  assert(rotated.Prepare(picture, key) && picture == complete);

  Bytes nv12(360 * 640 * 3 / 2);
  MiniRtcVideoFrame frame{};
  frame.data = reinterpret_cast<const char*>(nv12.data());
  frame.size = nv12.size();
  frame.width = 360;
  frame.height = 640;
  assert(minirtc::IsValidVideoFrameInput(&frame));
  std::swap(frame.width, frame.height);
  assert(minirtc::IsValidVideoFrameInput(&frame));
  --frame.size;
  assert(!minirtc::IsValidVideoFrameInput(&frame));
  ++frame.size;
  --frame.width;
  assert(!minirtc::IsValidVideoFrameInput(&frame));
}
