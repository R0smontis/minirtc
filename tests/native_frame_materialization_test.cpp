// Regression test for the native-frame materialization seal.
//
// Wave-6a introduced capacity semantics for VideoFrame(size, width, height):
// the allocation exists up front but logical Size() stays zero until the
// caller seals it with SetSize(). RawFrame::MaterializeNativeFrame() copied
// the pixels but never sealed, so the materialized frame reported Size()==0.
// That is one concrete, reproducible defect on the Windows host path: the
// production encoder admission preconditions (buffer/width/height/size,
// shared by the hardware encoders) reject such a frame before any hardware
// interaction, which matches the observed shape of the Wave-6 failure (frame
// handed to the encoder wrapper, zero encoded output, no error log). This
// test does not claim it is the sole cause of that run.

// This test exercises the real NativeVideoFrameRef / RawFrame production code
// end to end on any host platform:
//   1. reference counting and ownership through NativeVideoFrameRef,
//   2. CPU-plane materialization preserving bytes, dimensions and timestamps,
//   3. the GPU-path shape (copy_to_nv12 returning failure) leaving the frame
//      invalid and untouched,
//   4. the real OpenH264 production encoder accepting a materialized frame
//      and emitting a parseable H.264 keyframe — proof that the frame the
//      Windows path produces is now usable by a real encoder.
//
// `xmake b native_frame_materialization_test && xmake r native_frame_materialization_test`

#include <cstdio>
#include <cstring>
#include <vector>

#include "frame/native_nv12_frame.h"
#include "frame/raw_frame.h"
#include "media/video/encode/openh264/openh264_encoder.h"

using namespace minirtc;

namespace {

int failures = 0;

#define CHECK(cond)                                             \
  do {                                                          \
    if (!(cond)) {                                              \
      std::printf("FAIL line %d: %s\n", __LINE__, #cond);       \
      ++failures;                                               \
    }                                                           \
  } while (0)

// Fill a packed NV12 buffer with a deterministic changing pattern: a moving
// gradient in Y and a frame-indexed constant UV pair. Pattern bytes make the
// copy verification meaningful — a zeroed buffer cannot distinguish a real
// copy from no copy at all.
void FillNv12(std::vector<uint8_t>& pixels, uint32_t width, uint32_t height,
              unsigned sequence) {
  const size_t y_size = static_cast<size_t>(width) * height;
  if (pixels.size() < y_size + y_size / 2) pixels.resize(y_size + y_size / 2);
  for (uint32_t row = 0; row < height; ++row) {
    for (uint32_t col = 0; col < width; ++col) {
      pixels[static_cast<size_t>(row) * width + col] = static_cast<uint8_t>(
          (col * 3 + row * 5 + sequence * 7) & 0xff);
    }
  }
  uint8_t* uv = pixels.data() + y_size;
  for (size_t i = 0; i < y_size / 4; ++i) {
    uv[i * 2] = static_cast<uint8_t>((128 + sequence * 3) & 0xff);
    uv[i * 2 + 1] = static_cast<uint8_t>((64 + sequence * 11) & 0xff);
  }
}

// Owner for a CPU-plane native frame in the exact shape the DXGI capturer
// produces: a strided plane pair that copy_to_nv12 repacks tightly, with
// retain/release reference counting the test can observe.
struct CpuFrameOwner {
  std::vector<uint8_t> storage;  // packed source planes behind the strides
  uint32_t width = 0;
  uint32_t height = 0;
  uint32_t y_stride = 0;
  uint32_t uv_stride = 0;
  unsigned references = 0;
  unsigned copies = 0;
  bool fail_copy = false;

  static void Retain(void* p) { ++static_cast<CpuFrameOwner*>(p)->references; }
  static void Release(void* p) { --static_cast<CpuFrameOwner*>(p)->references; }
  static int Copy(void* p, uint8_t* destination, size_t destination_size) {
    auto& owner = *static_cast<CpuFrameOwner*>(p);
    ++owner.copies;
    if (owner.fail_copy) return -1;
    const size_t pixels = static_cast<size_t>(owner.width) * owner.height;
    const size_t required = pixels + pixels / 2;
    if (!destination || destination_size < required) return -1;
    const uint8_t* y = owner.storage.data();
    const uint8_t* uv = y + static_cast<size_t>(owner.y_stride) * owner.height;
    for (uint32_t row = 0; row < owner.height; ++row)
      std::memcpy(destination + static_cast<size_t>(row) * owner.width,
                  y + static_cast<size_t>(row) * owner.y_stride, owner.width);
    for (uint32_t row = 0; row < owner.height / 2; ++row)
      std::memcpy(destination + pixels + static_cast<size_t>(row) * owner.width,
                  uv + static_cast<size_t>(row) * owner.uv_stride, owner.width);
    return 0;
  }
};

// Build a CPU-native descriptor with padded strides over a changing pattern.
// `stride_padding` mimics real hardware row alignment so the repack is
// exercised rather than a trivial memcpy.
MiniRtcNativeVideoFrame MakeCpuDescriptor(CpuFrameOwner& owner,
                                          uint32_t width, uint32_t height,
                                          unsigned sequence,
                                          uint32_t stride_padding) {
  owner.width = width;
  owner.height = height;
  owner.y_stride = width + stride_padding;
  owner.uv_stride = width + stride_padding;
  // Even dimensions are a precondition of every caller; the test never needs
  // the odd-size rejection path here because GetNativeVideoFrame validates it.
  const size_t y_plane = static_cast<size_t>(owner.y_stride) * height;
  const size_t uv_plane = static_cast<size_t>(owner.uv_stride) * (height / 2);
  owner.storage.assign(y_plane + uv_plane, 0);
  std::vector<uint8_t> packed(static_cast<size_t>(width) * height * 3 / 2);
  FillNv12(packed, width, height, sequence);
  const size_t pixels = static_cast<size_t>(width) * height;
  for (uint32_t row = 0; row < height; ++row)
    std::memcpy(owner.storage.data() + static_cast<size_t>(row) * owner.y_stride,
                packed.data() + static_cast<size_t>(row) * width, width);
  for (uint32_t row = 0; row < height / 2; ++row)
    std::memcpy(owner.storage.data() + y_plane +
                    static_cast<size_t>(row) * owner.uv_stride,
                packed.data() + pixels + static_cast<size_t>(row) * width,
                width);
  MiniRtcNativeVideoFrame frame{};
  frame.struct_size = sizeof(frame);
  frame.type = MiniRtcNativeVideoFrameCpuNv12;
  frame.width = width;
  frame.height = height;
  frame.payload.cpu_nv12 = {owner.storage.data(),
                            owner.storage.data() + y_plane, owner.y_stride,
                            owner.uv_stride};
  frame.owner = &owner;
  frame.retain = &CpuFrameOwner::Retain;
  frame.release = &CpuFrameOwner::Release;
  frame.copy_to_nv12 = &CpuFrameOwner::Copy;
  return frame;
}

std::vector<uint8_t> PackedNv12(const CpuFrameOwner& owner) {
  const size_t pixels = static_cast<size_t>(owner.width) * owner.height;
  std::vector<uint8_t> packed(pixels + pixels / 2);
  const uint8_t* y = owner.storage.data();
  const uint8_t* uv = y + static_cast<size_t>(owner.y_stride) * owner.height;
  for (uint32_t row = 0; row < owner.height; ++row)
    std::memcpy(packed.data() + static_cast<size_t>(row) * owner.width,
                y + static_cast<size_t>(row) * owner.y_stride, owner.width);
  for (uint32_t row = 0; row < owner.height / 2; ++row)
    std::memcpy(packed.data() + pixels + static_cast<size_t>(row) * owner.width,
                uv + static_cast<size_t>(row) * owner.uv_stride, owner.width);
  return packed;
}

// Helper: fill a production pooled native frame with the changing pattern and
// return its descriptor. The production pool owns the storage and the
// reference counting — no test-side duplication of the plane layout.
const MiniRtcNativeVideoFrame* MakePooledDescriptor(
    const std::shared_ptr<NativeNv12FramePool>& pool, NativeNv12Frame** out,
    uint32_t width, uint32_t height, unsigned sequence) {
  NativeNv12Frame* frame = pool->Acquire(width, height);
  if (!frame) return nullptr;
  std::vector<uint8_t> packed(static_cast<size_t>(width) * height * 3 / 2);
  FillNv12(packed, width, height, sequence);
  std::memcpy(frame->YPlane(), packed.data(), packed.size());
  *out = frame;
  return frame->Descriptor();
}

void TestReferenceOwnership() {
  CpuFrameOwner owner;
  auto descriptor = MakeCpuDescriptor(owner, 64, 32, 0, 16);
  {
    RawFrame frame(descriptor);
    // Constructor validation retains exactly once.
    CHECK(owner.references == 1);
    CHECK(frame.Width() == 64);
    CHECK(frame.Height() == 32);
    size_t expected = 0;
    CHECK(GetNv12FrameSize(64, 32, &expected));
    // The native constructor publishes the logical size immediately so the
    // encoder admission guard can evaluate it before materialization.
    CHECK(frame.Size() == expected);
    CHECK(frame.NativeFrame() != nullptr);
    {
      RawFrame copy(frame);
      CHECK(owner.references == 2);
    }
    CHECK(owner.references == 1);
  }
  // Destruction releases the owner reference.
  CHECK(owner.references == 0);
}

void TestMaterializeSuccess() {
  constexpr uint32_t kWidth = 320;
  constexpr uint32_t kHeight = 180;
  CpuFrameOwner owner;
  auto descriptor = MakeCpuDescriptor(owner, kWidth, kHeight, 3, 32);
  const std::vector<uint8_t> ground_truth = PackedNv12(owner);
  RawFrame frame(descriptor);
  frame.SetCapturedTimestamp(123456789);
  CHECK(frame.NativeFrame() != nullptr);
  CHECK(frame.MaterializeNativeFrame());
  // The copy ran exactly once and the reference is gone afterwards.
  CHECK(owner.copies == 1);
  CHECK(owner.references == 0);
  CHECK(frame.NativeFrame() == nullptr);
  size_t expected = 0;
  CHECK(GetNv12FrameSize(kWidth, kHeight, &expected));
  // This is the regression assertion: before the fix Size() stayed zero and
  // the WMF admission guard silently rejected the frame.
  CHECK(frame.Size() == expected);
  CHECK(frame.Width() == kWidth);
  CHECK(frame.Height() == kHeight);
  CHECK(frame.Buffer() != nullptr);
  CHECK(frame.CapturedTimestamp() == 123456789);
  CHECK(frame.Capacity() >= expected);
  // Byte-exact repack of the strided source planes.
  CHECK(std::memcmp(frame.Buffer(), ground_truth.data(), expected) == 0);
  // Materializing an already-materialized frame is a harmless no-op.
  CHECK(frame.MaterializeNativeFrame());
  CHECK(frame.Size() == expected);
}

void TestMaterializeFailureKeepsFrameInvalid() {
  // Failure shape of the GPU path: the descriptor is valid but copy_to_nv12
  // fails (e.g. a lost keyed-mutex or staging readback on D3D11). Modelled by
  // wrapping a production pooled frame and replacing only the copy entry —
  // the plane layout stays the production one.
  constexpr uint32_t kWidth = 128;
  constexpr uint32_t kHeight = 64;
  auto pool = NativeNv12FramePool::Create();
  NativeNv12Frame* native = nullptr;
  const MiniRtcNativeVideoFrame* real =
      MakePooledDescriptor(pool, &native, kWidth, kHeight, 1);
  CHECK(real != nullptr);
  MiniRtcNativeVideoFrame failing = *real;
  unsigned shell_references = 0;
  failing.owner = &shell_references;
  failing.retain = [](void* p) { ++*static_cast<unsigned*>(p); };
  failing.release = [](void* p) { --*static_cast<unsigned*>(p); };
  failing.copy_to_nv12 = [](void*, uint8_t*, size_t) { return -1; };
  RawFrame frame(failing);
  frame.SetCapturedTimestamp(42);
  CHECK(!frame.MaterializeNativeFrame());
  // Failure must not drop the native reference, must not fabricate pixels,
  // and must not expose a CPU buffer.
  CHECK(shell_references == 1);
  CHECK(frame.NativeFrame() != nullptr);
  CHECK(frame.Buffer() == nullptr);
  native->Release();
}

void TestCapacityContractPreserved() {
  // The reserved constructor contract is untouched: Size() starts at zero and
  // sealing is the caller's responsibility.
  VideoFrame reserved(480, 16, 16);
  CHECK(reserved.Size() == 0);
  CHECK(reserved.Capacity() >= 480);
  CHECK(reserved.Width() == 16);
  CHECK(reserved.Height() == 16);
  CHECK(reserved.MutableBuffer() != nullptr);
  reserved.MutableBuffer()[0] = 0xab;
  reserved.SetSize(480);
  CHECK(reserved.Size() == 480);
  CHECK(reserved.Buffer()[0] == 0xab);
}

void TestCpuEncoderAcceptsMaterializedFrame() {
  // Prove with the real production OpenH264 encoder that a frame materialized
  // through the native path is usable encoder input end to end: admission,
  // dimensions, sealed size and pixel content all pass, and the output is a
  // parseable H.264 Annex-B keyframe.
  constexpr uint32_t kWidth = 320;
  constexpr uint32_t kHeight = 180;
  auto clock = std::make_shared<SystemClock>();
  OpenH264Encoder encoder(clock);
  MediaCodecConfig config;
  config.init_width = kWidth;
  config.init_height = kHeight;
  config.max_frame_rate = 60;
  // OpenH264 is a bundled, always-available software encoder: initialization
  // failure is a defect in this environment, never a skip.
  CHECK(encoder.Init(config) == 0);
  int encoded_count = 0;
  bool saw_keyframe = false;
  bool saw_annexb = false;
  size_t encoded_bytes = 0;
  int64_t captured_us = 0;
  auto pool = NativeNv12FramePool::Create();
  for (unsigned sequence = 0; sequence < 4 && encoded_count == 0; ++sequence) {
    // Production pooled native frames: the same producer the decode side
    // uses, tightly packed and reference counted by the production pool.
    NativeNv12Frame* native = nullptr;
    const MiniRtcNativeVideoFrame* descriptor = MakePooledDescriptor(
        pool, &native, kWidth, kHeight, sequence);
    CHECK(descriptor != nullptr);
    RawFrame frame(*descriptor);
    frame.SetCapturedTimestamp(1000000 + sequence * 16666);
    CHECK(frame.MaterializeNativeFrame());
    native->Release();
    const int result = encoder.Encode(frame, [&](const EncodedFrame& encoded) {
      ++encoded_count;
      encoded_bytes += encoded.Size();
      if (encoded.FrameType() == kVideoFrameKey) saw_keyframe = true;
      if (encoded.Size() >= 4 && encoded.Buffer()[0] == 0 &&
          encoded.Buffer()[1] == 0 && encoded.Buffer()[2] == 0 &&
          encoded.Buffer()[3] == 1)
        saw_annexb = true;
      captured_us = encoded.CapturedTimestamp();
      return 0;
    });
    CHECK(result == 0);
  }
  CHECK(encoded_count > 0);
  CHECK(encoded_bytes > 0);
  // The first output of a fresh encoder must be a keyframe (force_idr starts
  // set in every hardware encoder; OpenH264 keys on sequence zero).
  CHECK(saw_keyframe);
  CHECK(saw_annexb);
  // Timestamps survive the materialization -> encode round trip.
  CHECK(captured_us == 1000000);
}

void TestEncodedFrameConsumerAssertions() {
  // Consumer-side contract over a materialized frame: the encode queue reads
  // exactly these properties before handing the frame to the codec. Kept as
  // observable assertions on the frame itself, not a copy of any one codec's
  // admission logic.
  constexpr uint32_t kWidth = 64;
  constexpr uint32_t kHeight = 32;
  auto pool = NativeNv12FramePool::Create();
  NativeNv12Frame* native = nullptr;
  const MiniRtcNativeVideoFrame* descriptor =
      MakePooledDescriptor(pool, &native, kWidth, kHeight, 0);
  CHECK(descriptor != nullptr);
  RawFrame frame(*descriptor);
  CHECK(frame.MaterializeNativeFrame());
  native->Release();
  size_t required = 0;
  CHECK(GetNv12FrameSize(frame.Width(), frame.Height(), &required));
  CHECK(frame.Buffer() != nullptr);
  CHECK(frame.Size() == required);
  CHECK(frame.Width() == kWidth);
  CHECK(frame.Height() == kHeight);
  // An unsealed capacity frame of identical dimensions fails the same
  // consumer preconditions — the exact shape the regression produced.
  VideoFrame unsealed(required, kWidth, kHeight);
  CHECK(unsealed.Size() != required);
}

}  // namespace

int main() {
  TestReferenceOwnership();
  TestMaterializeSuccess();
  TestMaterializeFailureKeepsFrameInvalid();
  TestCapacityContractPreserved();
  TestCpuEncoderAcceptsMaterializedFrame();
  TestEncodedFrameConsumerAssertions();
  if (failures) {
    std::printf("native_frame_materialization_test: %d failure(s)\n", failures);
    return 1;
  }
  std::printf("native_frame_materialization_test: all tests passed\n");
  return 0;
}
