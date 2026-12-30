#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <numeric>
#include <string>
#include <vector>
#include <unordered_map>
#if defined(_WIN32)
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <unknwn.h>
#include <d3d11.h>
#include <wrl/client.h>
#include <gl/GL.h>
#endif

#include "clock/system_clock.h"
#include "frame/native_nv12_frame.h"
#include "frame/native_video_frame.h"
#include "frame/raw_frame.h"
#include "frame/received_frame.h"
#include "media/video/decode/wmf/d3d11_video_decoder.h"
#include "media/video/encode/nvcodec/nvidia_video_encoder.h"
#include "media/wmf/wmf_utils.h"

using namespace minirtc;

namespace {

void FillGradientNv12(uint8_t* pixels, uint32_t width, uint32_t height,
                      unsigned frame_idx) {
  const size_t y_size = static_cast<size_t>(width) * height;
  const uint32_t shift = frame_idx * 13u;
  for (uint32_t r = 0; r < height; ++r) {
    uint8_t* row = pixels + static_cast<size_t>(r) * width;
    for (uint32_t c = 0; c < width; ++c) {
      const uint32_t v =
          ((r * 255u) / height + (c * 255u) / width + shift) & 0xFFu;
      row[c] = static_cast<uint8_t>(24u + (v * 206u) / 255u);
    }
  }
  uint8_t* uv = pixels + y_size;
  const uint8_t u_val = static_cast<uint8_t>(96 + (frame_idx % 32));
  const uint8_t v_val = static_cast<uint8_t>(144 - (frame_idx % 32));
  for (size_t i = 0; i < y_size / 4; ++i) {
    uv[i * 2] = u_val;
    uv[i * 2 + 1] = v_val;
  }
}

void TestAnnexBNalus() {
  std::vector<uint8_t> h264;
  auto push_bytes = [&](std::initializer_list<uint8_t> b) {
    h264.insert(h264.end(), b.begin(), b.end());
  };
  push_bytes({0, 0, 0, 1, 0x67, 0x42, 0x00, 0x1E});
  for (int i = 0; i < 64; ++i)
    h264.push_back(static_cast<uint8_t>(0x30 + (i & 15)));
  push_bytes({0, 0, 1, 0x68, 0xCE, 0x3C, 0x80});
  push_bytes({0, 0, 0, 1, 0x65, 0x88, 0x84, 0x21});
  for (int i = 0; i < 128; ++i)
    h264.push_back(static_cast<uint8_t>(0x55 + (i & 7)));

  const auto nalus = wmf::AnnexBNalus(h264.data(), h264.size(), false);
  if (nalus.size() != 3 || nalus[0].type != 7 || nalus[1].type != 8 ||
      nalus[2].type != 5 || !nalus[2].IsKeySlice(false) ||
      nalus[0].IsKeySlice(false)) {
    std::fprintf(stderr, "FAIL: AnnexBNalus H.264 parse mismatch (count=%zu)\n",
                 nalus.size());
    std::exit(1);
  }

  std::vector<uint8_t> hevc;
  auto push_hevc = [&](std::initializer_list<uint8_t> b) {
    hevc.insert(hevc.end(), b.begin(), b.end());
  };
  push_hevc({0, 0, 0, 1, (35 << 1), 0x01, 0x50});
  push_hevc({0, 0, 1, (32 << 1), 0x01, 0x0C, 0x01, 0xFF});
  push_hevc({0, 0, 0, 1, (19 << 1), 0x01, 0xAF, 0x11, 0x22, 0x33});
  const auto hevc_nalus = wmf::AnnexBNalus(hevc.data(), hevc.size(), true);
  if (hevc_nalus.size() != 3 || hevc_nalus[0].type != 35 ||
      hevc_nalus[1].type != 32 || hevc_nalus[2].type != 19 ||
      !hevc_nalus[2].IsKeySlice(true) || hevc_nalus[0].IsKeySlice(true)) {
    std::fprintf(stderr, "FAIL: AnnexBNalus HEVC parse mismatch (count=%zu)\n",
                 hevc_nalus.size());
    std::exit(1);
  }
  std::printf("AnnexBNalus check: PASS (h264=%zu hevc=%zu)\n", nalus.size(),
              hevc_nalus.size());
}

bool RunRoundtrip(VideoCodecType codec, uint32_t width, uint32_t height,
                  bool native_output) {
  if (!D3D11VideoDecoder::IsSupported(codec)) {
    std::printf("SKIP D3D11VA %s %ux%u native=%d (unsupported)\n",
                VideoCodecTypeName(codec), width, height,
                native_output ? 1 : 0);
    return false;
  }

  auto clock = std::make_shared<SystemClock>();
  NvidiaVideoEncoder encoder(clock, codec);
  MediaCodecConfig cfg{};
  cfg.init_width = static_cast<int>(width);
  cfg.init_height = static_cast<int>(height);
  cfg.init_bitrate = 12'000'000;
  cfg.average_bitrate = 12'000'000;
  cfg.min_bitrate = 2'000'000;
  cfg.max_bitrate = 40'000'000;
  cfg.max_frame_rate = 60;
  cfg.min_frame_rate = 15;
  cfg.key_frame_interval = 300;
  cfg.video_content_type = MiniRtcVideoContentType::ScreenContent;

  if (encoder.Init(cfg) != 0) {
    std::printf("SKIP NVENC %s %ux%u (encoder init failed)\n",
                VideoCodecTypeName(codec), width, height);
    return false;
  }

  D3D11VideoDecoder decoder(clock, native_output, codec);
  if (decoder.Init() != 0) {
    std::fprintf(stderr, "FAIL: D3D11VideoDecoder::Init failed for %s\n",
                 VideoCodecTypeName(codec));
    std::exit(1);
  }
  const std::string dec_name = decoder.GetDecoderName();
  if (dec_name.rfind("D3D11VA", 0) != 0) {
    std::fprintf(stderr, "FAIL: unexpected decoder fallback '%s'\n",
                 dec_name.c_str());
    std::exit(1);
  }

  constexpr unsigned kTotalFrames = 60;
  const size_t nv12_size = static_cast<size_t>(width) * height * 3 / 2;
  std::vector<std::vector<uint8_t>> src_frames(kTotalFrames);
  std::vector<std::vector<uint8_t>> encoded_packets;
  std::vector<int64_t> captured_ts;
  encoded_packets.reserve(kTotalFrames);
  captured_ts.reserve(kTotalFrames);

  for (unsigned i = 0; i < kTotalFrames; ++i) {
    src_frames[i].resize(nv12_size);
    FillGradientNv12(src_frames[i].data(), width, height, i);
    RawFrame raw(src_frames[i].data(), nv12_size, width, height);
    const int64_t cap_us = 1'000'000 + static_cast<int64_t>(i) * 16667;
    raw.SetCapturedTimestamp(cap_us);
    int emitted = 0;
    const int rc = encoder.Encode(raw, [&](const EncodedFrame& ef) {
      encoded_packets.emplace_back(ef.Buffer(), ef.Buffer() + ef.Size());
      captured_ts.push_back(ef.CapturedTimestamp());
      ++emitted;
      return 0;
    });
    if (rc != 0 || emitted != 1) {
      std::fprintf(stderr, "FAIL: encode failed rc=%d emitted=%d at frame %u\n",
                   rc, emitted, i);
      std::exit(1);
    }
  }

  const char* force_cpu_env = std::getenv("FARLINK_D3D11_CPU_READBACK");
  const bool expect_cpu_native = force_cpu_env && force_cpu_env[0] != '\0' &&
                                 std::strcmp(force_cpu_env, "0") != 0;
  std::vector<double> decode_us;
  decode_us.reserve(kTotalFrames);
  unsigned decoded_count = 0;
  unsigned gpu_native_count = 0;
  double max_y_mad = 0.0;
  std::vector<uint8_t> readback_buf(nv12_size);

  for (unsigned i = 0; i < kTotalFrames; ++i) {
    auto recv = std::make_unique<ReceivedFrame>(encoded_packets[i].data(),
                                                encoded_packets[i].size());
    recv->SetWidth(width);
    recv->SetHeight(height);
    recv->SetCapturedTimestamp(captured_ts[i]);
    const int64_t rx_us = captured_ts[i] + 5000;
    recv->SetReceivedTimestamp(rx_us);

    NativeVideoFrameRef retained_native;
    std::vector<uint8_t> cpu_copy;
    unsigned callback_idx = 0;
    bool got_frame = false;

    const auto t0 = std::chrono::steady_clock::now();
    const int rc = decoder.Decode(std::move(recv), [&](const DecodedFrame* df) {
      if (!df) return;
      if (df->DecodedWidth() != width || df->DecodedHeight() != height) {
        std::fprintf(stderr, "FAIL: decoded dims %ux%u != %ux%u\n",
                     df->DecodedWidth(), df->DecodedHeight(), width, height);
        std::exit(1);
      }
      const unsigned idx = decoded_count;
      if (idx < kTotalFrames) {
        if (df->CapturedTimestamp() != captured_ts[idx] ||
            df->ReceivedTimestamp() != captured_ts[idx] + 5000) {
          std::fprintf(stderr, "FAIL: timestamp mismatch at frame %u\n", idx);
          std::exit(1);
        }
        if (native_output) {
          const auto* nat = df->NativeFrame();
          if (!nat) {
            std::fprintf(stderr, "FAIL: missing NativeFrame at frame %u\n",
                         idx);
            std::exit(1);
          }
          if (nat->type == MiniRtcNativeVideoFrameD3D11Bgra) {
            if (!nat->payload.d3d11_bgra.texture ||
                !nat->payload.d3d11_bgra.device) {
              std::fprintf(stderr, "FAIL: null D3D11Bgra handle at frame %u\n",
                           idx);
              std::exit(1);
            }
#if defined(_WIN32)
            const auto& bgra = nat->payload.d3d11_bgra;
            if (bgra.source_444_bits || bgra.hdr10_texture) {
              std::fprintf(stderr, "FAIL: NV12 source reported as true color or HDR\n");
              std::exit(1);
            }
            if (gpu_native_count == 0) {
              using Microsoft::WRL::ComPtr;
              auto* texture = static_cast<ID3D11Texture2D*>(bgra.texture);
              auto* device = static_cast<ID3D11Device*>(bgra.device);
              D3D11_TEXTURE2D_DESC desc{};
              texture->GetDesc(&desc);
              // Sharing may be disabled by the adapter. Probe the same
              // allocation before accepting a missing direct-output handle.
              ComPtr<ID3D11Texture2D> probe;
              if (!bgra.shared_handle) {
                desc.MiscFlags |= D3D11_RESOURCE_MISC_SHARED;
                if (SUCCEEDED(device->CreateTexture2D(&desc, nullptr, &probe)))
                  texture = probe.Get();
              }
              ComPtr<IDXGIResource> resource;
              HANDLE shared = nullptr;
              if (SUCCEEDED(texture->QueryInterface(IID_PPV_ARGS(&resource))))
                resource->GetSharedHandle(&shared);
              if (shared != bgra.shared_handle) {
                std::fprintf(stderr, "FAIL: missing or stale 4:2:0 DXGI handle\n");
                std::exit(1);
              }
            }
#endif
            ++gpu_native_count;
          } else if (!expect_cpu_native) {
            std::fprintf(stderr,
                         "FAIL: expected D3D11Bgra native frame, got type=%u\n",
                         static_cast<unsigned>(nat->type));
            std::exit(1);
          }
          if (idx == 0 || idx == 1 || idx == 10 || idx == 30 ||
              idx == kTotalFrames - 1) {
            retained_native = NativeVideoFrameRef(nat);
            callback_idx = idx;
            got_frame = true;
          }
        } else {
          if (!df->Buffer() || df->Size() != nv12_size) {
            std::fprintf(stderr, "FAIL: cpu DecodedFrame size=%zu != %zu\n",
                         df->Size(), nv12_size);
            std::exit(1);
          }
          if (idx == 0 || idx == 1 || idx == 10 || idx == 30 ||
              idx == kTotalFrames - 1) {
            cpu_copy.assign(df->Buffer(), df->Buffer() + nv12_size);
            callback_idx = idx;
            got_frame = true;
          }
        }
      }
      ++decoded_count;
    });
    const auto t1 = std::chrono::steady_clock::now();
    if (rc != 0) {
      std::fprintf(stderr, "FAIL: Decode returned %d at frame %u\n", rc, i);
      std::exit(1);
    }
    if (i >= 3) {
      decode_us.push_back(
          std::chrono::duration<double, std::micro>(t1 - t0).count());
    }
    if (got_frame) {
      const uint8_t* y_ptr = nullptr;
      if (native_output) {
        const auto* nat = retained_native.Get();
        if (!nat || nat->copy_to_nv12(nat->owner, readback_buf.data(),
                                      readback_buf.size()) != 0) {
          std::fprintf(stderr, "FAIL: native copy_to_nv12 failed at frame %u\n",
                       callback_idx);
          std::exit(1);
        }
        y_ptr = readback_buf.data();
      } else {
        y_ptr = cpu_copy.data();
      }
      uint64_t diff_sum = 0;
      uint64_t samples = 0;
      const size_t y_bytes = static_cast<size_t>(width) * height;
      for (size_t p = 0; p < y_bytes; p += 16) {
        const int d = static_cast<int>(y_ptr[p]) -
                      static_cast<int>(src_frames[callback_idx][p]);
        diff_sum += static_cast<uint64_t>(d < 0 ? -d : d);
        ++samples;
      }
      const double mad =
          static_cast<double>(diff_sum) / static_cast<double>(samples);
      if (mad > max_y_mad) max_y_mad = mad;
    }
  }

  if (decoded_count < kTotalFrames - 2) {
    std::fprintf(stderr, "FAIL: decoded %u/%u frames for %s %ux%u\n",
                 decoded_count, kTotalFrames, VideoCodecTypeName(codec), width,
                 height);
    std::exit(1);
  }
  if (max_y_mad > 12.0) {
    std::fprintf(stderr, "FAIL: excessive luma MAD=%.2f for %s %ux%u\n",
                 max_y_mad, VideoCodecTypeName(codec), width, height);
    std::exit(1);
  }

  std::sort(decode_us.begin(), decode_us.end());
  const double mean_ms =
      std::accumulate(decode_us.begin(), decode_us.end(), 0.0) /
      static_cast<double>(decode_us.size()) / 1000.0;
  const double p50_ms = decode_us[decode_us.size() / 2] / 1000.0;
  const double p95_ms = decode_us[(decode_us.size() * 95) / 100] / 1000.0;
  std::printf(
      "%s %ux%u native=%d (gpu_bgra=%u): decoded=%u/%u max_y_mad=%.2f "
      "mean=%.3f ms p50=%.3f ms p95=%.3f ms\n",
      dec_name.c_str(), width, height, native_output ? 1 : 0, gpu_native_count,
      decoded_count, kTotalFrames, max_y_mad, mean_ms, p50_ms, p95_ms);
  return true;
}
#if defined(_WIN32)
void TestWglDxInteropRoundtrip() {
  const char* force_cpu_env = std::getenv("FARLINK_D3D11_CPU_READBACK");
  if (force_cpu_env && force_cpu_env[0] != '\0' &&
      std::strcmp(force_cpu_env, "0") != 0) {
    return;
  }
  if (!D3D11VideoDecoder::IsSupported(VideoCodecType::H264)) {
    return;
  }

  WNDCLASSA wc{};
  wc.lpfnWndProc = DefWindowProcA;
  wc.hInstance = GetModuleHandleA(nullptr);
  wc.lpszClassName = "MiniRtcWglDxTest";
  RegisterClassA(&wc);
  HWND hwnd = CreateWindowA("MiniRtcWglDxTest", "", WS_POPUP, 0, 0, 64, 64,
                            nullptr, nullptr, wc.hInstance, nullptr);
  if (!hwnd) return;
  HDC hdc = GetDC(hwnd);
  PIXELFORMATDESCRIPTOR pfd{};
  pfd.nSize = sizeof(pfd);
  pfd.nVersion = 1;
  pfd.dwFlags = PFD_DRAW_TO_WINDOW | PFD_SUPPORT_OPENGL | PFD_DOUBLEBUFFER;
  pfd.iPixelType = PFD_TYPE_RGBA;
  pfd.cColorBits = 32;
  const int pf = ChoosePixelFormat(hdc, &pfd);
  HGLRC hrc = (pf && SetPixelFormat(hdc, pf, &pfd)) ? wglCreateContext(hdc)
                                                    : nullptr;
  if (!hrc || !wglMakeCurrent(hdc, hrc)) {
    if (hrc) wglDeleteContext(hrc);
    ReleaseDC(hwnd, hdc);
    DestroyWindow(hwnd);
    return;
  }

  using PFNWGLDXOPENDEVICENV = HANDLE(WINAPI*)(void*);
  using PFNWGLDXCLOSEDEVICENV = BOOL(WINAPI*)(HANDLE);
  using PFNWGLDXREGISTEROBJECTNV =
      HANDLE(WINAPI*)(HANDLE, void*, GLuint, GLenum, GLenum);
  using PFNWGLDXUNREGISTEROBJECTNV = BOOL(WINAPI*)(HANDLE, HANDLE);
  using PFNWGLDXLOCKOBJECTSNV = BOOL(WINAPI*)(HANDLE, GLint, HANDLE*);
  using PFNWGLDXUNLOCKOBJECTSNV = BOOL(WINAPI*)(HANDLE, GLint, HANDLE*);
  using PFNGLGENFRAMEBUFFERS = void(APIENTRY*)(GLsizei, GLuint*);
  using PFNGLBINDFRAMEBUFFER = void(APIENTRY*)(GLenum, GLuint);
  using PFNGLFRAMEBUFFERTEXTURE2D =
      void(APIENTRY*)(GLenum, GLenum, GLenum, GLuint, GLint);
  using PFNGLDELETEFRAMEBUFFERS = void(APIENTRY*)(GLsizei, const GLuint*);

  auto pOpen = reinterpret_cast<PFNWGLDXOPENDEVICENV>(
      wglGetProcAddress("wglDXOpenDeviceNV"));
  auto pClose = reinterpret_cast<PFNWGLDXCLOSEDEVICENV>(
      wglGetProcAddress("wglDXCloseDeviceNV"));
  auto pReg = reinterpret_cast<PFNWGLDXREGISTEROBJECTNV>(
      wglGetProcAddress("wglDXRegisterObjectNV"));
  auto pUnreg = reinterpret_cast<PFNWGLDXUNREGISTEROBJECTNV>(
      wglGetProcAddress("wglDXUnregisterObjectNV"));
  auto pLock = reinterpret_cast<PFNWGLDXLOCKOBJECTSNV>(
      wglGetProcAddress("wglDXLockObjectsNV"));
  auto pUnlock = reinterpret_cast<PFNWGLDXUNLOCKOBJECTSNV>(
      wglGetProcAddress("wglDXUnlockObjectsNV"));
  auto pGenFBO = reinterpret_cast<PFNGLGENFRAMEBUFFERS>(
      wglGetProcAddress("glGenFramebuffers"));
  auto pBindFBO = reinterpret_cast<PFNGLBINDFRAMEBUFFER>(
      wglGetProcAddress("glBindFramebuffer"));
  auto pFboTex2D = reinterpret_cast<PFNGLFRAMEBUFFERTEXTURE2D>(
      wglGetProcAddress("glFramebufferTexture2D"));
  auto pDelFBO = reinterpret_cast<PFNGLDELETEFRAMEBUFFERS>(
      wglGetProcAddress("glDeleteFramebuffers"));
  if (!pOpen || !pClose || !pReg || !pUnreg || !pLock || !pUnlock || !pGenFBO ||
      !pBindFBO || !pFboTex2D || !pDelFBO) {
    std::printf("WGL_NV_DX_interop2 roundtrip: SKIP (extension unavailable)\n");
    wglMakeCurrent(nullptr, nullptr);
    wglDeleteContext(hrc);
    ReleaseDC(hwnd, hdc);
    DestroyWindow(hwnd);
    return;
  }

  constexpr GLenum kFramebuffer = 0x8D40;
  constexpr GLenum kColorAttachment0 = 0x8CE0;
  constexpr GLenum kWglAccessReadOnly = 0x0000;
  GLuint fbo = 0, fbo_tex = 0;
  pGenFBO(1, &fbo);
  glGenTextures(1, &fbo_tex);
  glBindTexture(GL_TEXTURE_2D, fbo_tex);
  glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
  glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, 64, 64, 0, GL_RGBA, GL_UNSIGNED_BYTE,
               nullptr);
  pBindFBO(kFramebuffer, fbo);
  pFboTex2D(kFramebuffer, kColorAttachment0, GL_TEXTURE_2D, fbo_tex, 0);
  pBindFBO(kFramebuffer, 0);

  constexpr UINT kW = 1920, kH = 1080;
  constexpr unsigned kFrames = 24;
  auto clock = std::make_shared<SystemClock>();
  NvidiaVideoEncoder encoder(clock, VideoCodecType::H264);
  MediaCodecConfig cfg{};
  cfg.init_width = static_cast<int>(kW);
  cfg.init_height = static_cast<int>(kH);
  cfg.init_bitrate = 12'000'000;
  cfg.average_bitrate = 12'000'000;
  cfg.min_bitrate = 2'000'000;
  cfg.max_bitrate = 40'000'000;
  cfg.max_frame_rate = 60;
  cfg.min_frame_rate = 15;
  cfg.key_frame_interval = 300;
  cfg.video_content_type = MiniRtcVideoContentType::ScreenContent;
  if (encoder.Init(cfg) != 0) {
    std::printf("WGL_NV_DX_interop2 roundtrip: SKIP (NVENC unavailable)\n");
    pDelFBO(1, &fbo);
    glDeleteTextures(1, &fbo_tex);
    wglMakeCurrent(nullptr, nullptr);
    wglDeleteContext(hrc);
    ReleaseDC(hwnd, hdc);
    DestroyWindow(hwnd);
    return;
  }

  const size_t nv12_size = static_cast<size_t>(kW) * kH * 3 / 2;
  std::vector<uint8_t> nv12_buf(nv12_size);
  std::vector<std::vector<uint8_t>> packets;
  std::vector<uint8_t> expected_y;
  packets.reserve(kFrames);
  expected_y.reserve(kFrames);
  for (unsigned f = 0; f < kFrames; ++f) {
    const uint8_t y = static_cast<uint8_t>(32u + f * 8u);
    std::memset(nv12_buf.data(), y, static_cast<size_t>(kW) * kH);
    std::memset(nv12_buf.data() + static_cast<size_t>(kW) * kH, 128,
                static_cast<size_t>(kW) * kH / 2);
    RawFrame raw(nv12_buf.data(), nv12_size, kW, kH);
    raw.SetCapturedTimestamp(1'000'000 + static_cast<int64_t>(f) * 16667);
    const int rc = encoder.Encode(raw, [&](const EncodedFrame& ef) {
      packets.emplace_back(ef.Buffer(), ef.Buffer() + ef.Size());
      expected_y.push_back(y);
      return 0;
    });
    if (rc != 0) {
      std::fprintf(stderr, "FAIL: WGL test encode failed at frame %u\n", f);
      std::exit(1);
    }
  }

  auto decoder =
      std::make_unique<D3D11VideoDecoder>(clock, true, VideoCodecType::H264);
  if (decoder->Init() != 0) {
    std::fprintf(stderr, "FAIL: WGL test D3D11VideoDecoder::Init failed\n");
    std::exit(1);
  }

  struct Entry {
    IUnknown* d3d_tex = nullptr;
    GLuint gl_tex = 0;
    HANDLE dx_obj = nullptr;
  };
  HANDLE dx_dev = nullptr;
  IUnknown* bound_dev = nullptr;
  std::unordered_map<void*, Entry> entries;
  NativeVideoFrameRef displayed;
  unsigned verified = 0;
  int max_err = 0;

  for (unsigned f = 0; f < kFrames; ++f) {
    auto recv =
        std::make_unique<ReceivedFrame>(packets[f].data(), packets[f].size());
    recv->SetWidth(kW);
    recv->SetHeight(kH);
    recv->SetCapturedTimestamp(1'000'000 + static_cast<int64_t>(f) * 16667);
    recv->SetReceivedTimestamp(1'005'000 + static_cast<int64_t>(f) * 16667);
    NativeVideoFrameRef current;
    const int rc = decoder->Decode(std::move(recv), [&](const DecodedFrame* df) {
      if (df && df->NativeFrame()) {
        current = NativeVideoFrameRef(df->NativeFrame());
      }
    });
    if (rc != 0 || !current.Get() ||
        current.Get()->type != MiniRtcNativeVideoFrameD3D11Bgra) {
      std::fprintf(stderr,
                   "FAIL: WGL test missing D3D11Bgra frame at %u (rc=%d)\n", f,
                   rc);
      std::exit(1);
    }
    auto* dev =
        static_cast<IUnknown*>(current.Get()->payload.d3d11_bgra.device);
    auto* tex =
        static_cast<IUnknown*>(current.Get()->payload.d3d11_bgra.texture);
    if (!dx_dev) {
      dx_dev = pOpen(dev);
      if (!dx_dev) {
        std::fprintf(stderr, "FAIL: wglDXOpenDeviceNV failed err=%lu\n",
                     GetLastError());
        std::exit(1);
      }
      dev->AddRef();
      bound_dev = dev;
    }
    auto it = entries.find(tex);
    if (it == entries.end()) {
      Entry e{};
      glGenTextures(1, &e.gl_tex);
      e.dx_obj = pReg(dx_dev, tex, e.gl_tex, GL_TEXTURE_2D, kWglAccessReadOnly);
      if (!e.dx_obj) {
        std::fprintf(stderr, "FAIL: wglDXRegisterObjectNV failed err=%lu\n",
                     GetLastError());
        std::exit(1);
      }
      tex->AddRef();
      e.d3d_tex = tex;
      it = entries.emplace(tex, e).first;
    }
    displayed = current;
    if (!pLock(dx_dev, 1, &it->second.dx_obj)) {
      std::fprintf(stderr, "FAIL: wglDXLockObjectsNV failed at frame %u\n", f);
      std::exit(1);
    }
    pBindFBO(kFramebuffer, fbo);
    glViewport(0, 0, 64, 64);
    glClearColor(0, 0, 0, 1);
    glClear(GL_COLOR_BUFFER_BIT);
    glEnable(GL_TEXTURE_2D);
    glBindTexture(GL_TEXTURE_2D, it->second.gl_tex);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
    glColor4f(1, 1, 1, 1);
    glBegin(GL_QUADS);
    glTexCoord2f(0, 0); glVertex2f(-1, -1);
    glTexCoord2f(1, 0); glVertex2f( 1, -1);
    glTexCoord2f(1, 1); glVertex2f( 1,  1);
    glTexCoord2f(0, 1); glVertex2f(-1,  1);
    glEnd();
    uint8_t px[4]{};
    glReadPixels(32, 32, 1, 1, GL_RGBA, GL_UNSIGNED_BYTE, px);
    pBindFBO(kFramebuffer, 0);
    glFlush();
    if (!pUnlock(dx_dev, 1, &it->second.dx_obj)) {
      std::fprintf(stderr, "FAIL: wglDXUnlockObjectsNV failed at frame %u\n",
                   f);
      std::exit(1);
    }
    // Limited-range NV12 Y -> full-range RGB: (Y - 16) * 255 / 219
    const int exp_rgb = std::clamp(
        static_cast<int>(std::lround((static_cast<double>(expected_y[f]) - 16.0) *
                                     255.0 / 219.0)),
        0, 255);
    const int err = std::abs(static_cast<int>(px[0]) - exp_rgb);
    if (err > max_err) max_err = err;
    if (err > 20) {
      std::fprintf(stderr,
                   "FAIL: WGL frame %u stale/corrupt: y=%u exp_rgb=%d got=%u "
                   "(pool_entries=%zu)\n",
                   f, expected_y[f], exp_rgb, px[0], entries.size());
      std::exit(1);
    }
    ++verified;
  }

  // Reverse teardown order matching StreamWindow close: destroy decoder BEFORE
  // OpenGL unregisters objects and closes the WGL interop device.
  decoder.reset();
  const size_t pool_textures = entries.size();
  glFinish();
  for (auto& kv : entries) {
    if (!pUnreg(dx_dev, kv.second.dx_obj)) {
      std::fprintf(stderr, "FAIL: wglDXUnregisterObjectNV failed on teardown\n");
      std::exit(1);
    }
    glDeleteTextures(1, &kv.second.gl_tex);
    kv.second.d3d_tex->Release();
  }
  entries.clear();
  if (!pClose(dx_dev)) {
    std::fprintf(stderr, "FAIL: wglDXCloseDeviceNV failed on teardown\n");
    std::exit(1);
  }
  displayed.Reset();
  bound_dev->Release();
  pDelFBO(1, &fbo);
  glDeleteTextures(1, &fbo_tex);
  wglMakeCurrent(nullptr, nullptr);
  wglDeleteContext(hrc);
  ReleaseDC(hwnd, hdc);
  DestroyWindow(hwnd);
  std::printf(
      "WGL_NV_DX_interop2 roundtrip + reverse teardown: PASS "
      "(frames=%u/%u pool_textures=%zu max_rgb_err=%d)\n",
      verified, kFrames, pool_textures, max_err);
}

void TestDirectD3D11Nv12DecodeOutput() {
  const char* force_cpu_env = std::getenv("FARLINK_D3D11_CPU_READBACK");
  if (force_cpu_env && force_cpu_env[0] != '\0' &&
      std::strcmp(force_cpu_env, "0") != 0) {
    return;
  }
  if (!D3D11VideoDecoder::IsSupported(VideoCodecType::H264)) {
    return;
  }
  constexpr uint32_t kW = 1920;
  constexpr uint32_t kH = 1080;  // Non-16-aligned height (1088 coded) exercises sub-box copy.
  constexpr unsigned kFrames = 12;

  auto clock = std::make_shared<SystemClock>();
  NvidiaVideoEncoder encoder(clock, VideoCodecType::H264);
  MediaCodecConfig cfg{};
  cfg.init_width = static_cast<int>(kW);
  cfg.init_height = static_cast<int>(kH);
  cfg.init_bitrate = 8'000'000;
  cfg.average_bitrate = 8'000'000;
  cfg.min_bitrate = 1'000'000;
  cfg.max_bitrate = 12'000'000;
  cfg.min_frame_rate = 30;
  cfg.max_frame_rate = 60;
  cfg.key_frame_interval = 60;
  cfg.video_content_type = MiniRtcVideoContentType::ScreenContent;
  if (encoder.Init(cfg) != 0) {
    std::printf("Direct D3D11 NV12 decode test: SKIP (no encoder)\n");
    return;
  }

  const size_t nv12_size = static_cast<size_t>(kW) * kH * 3 / 2;
  std::vector<std::vector<uint8_t>> packets;
  std::vector<uint8_t> expected_y;
  std::vector<uint8_t> nv12(nv12_size);
  for (unsigned f = 0; f < kFrames; ++f) {
    const uint8_t y_val = static_cast<uint8_t>(40 + f * 15);
    expected_y.push_back(y_val);
    std::memset(nv12.data(), y_val, static_cast<size_t>(kW) * kH);
    std::memset(nv12.data() + static_cast<size_t>(kW) * kH, 128,
                static_cast<size_t>(kW) * kH / 2);
    RawFrame rf(nv12.data(), nv12.size(), kW, kH);
    rf.SetCapturedTimestamp(static_cast<int64_t>(f) * 16667);
    int rc = encoder.Encode(rf, [&](const EncodedFrame& ef) {
      packets.emplace_back(ef.Buffer(), ef.Buffer() + ef.Size());
      return 0;
    });
    if (rc != 0 || packets.size() != f + 1) {
      std::fprintf(stderr, "FAIL: direct NV12 test encode failed at %u\n", f);
      std::exit(1);
    }
  }

  D3D11VideoDecoder::SetPreferDirectNv12Output(true);
  D3D11VideoDecoder decoder(clock, true, VideoCodecType::H264);
  if (decoder.Init() != 0 || decoder.GetDecoderName().rfind("D3D11VA", 0) != 0) {
    D3D11VideoDecoder::SetPreferDirectNv12Output(false);
    std::printf("Direct D3D11 NV12 decode test: SKIP (no D3D11VA)\n");
    return;
  }

  unsigned nv12_frames = 0;
  double max_y_err = 0.0;
  std::vector<uint8_t> readback(nv12_size);
  for (unsigned f = 0; f < kFrames; ++f) {
    auto recv = std::make_unique<ReceivedFrame>(packets[f].data(),
                                                packets[f].size());
    recv->SetWidth(kW);
    recv->SetHeight(kH);
    int rc = decoder.Decode(std::move(recv), [&](const DecodedFrame* df) {
      const auto* nat = df ? df->NativeFrame() : nullptr;
      if (!nat || nat->type != MiniRtcNativeVideoFrameD3D11Nv12Texture) {
        std::fprintf(stderr,
                     "FAIL: expected MiniRtcNativeVideoFrameD3D11Nv12Texture, "
                     "got type=%u at frame %u\n",
                     nat ? static_cast<unsigned>(nat->type) : 999u, f);
        std::exit(1);
      }
      auto* dev =
          static_cast<ID3D11Device*>(nat->payload.d3d11_nv12_texture.device);
      auto* tex = static_cast<ID3D11Texture2D*>(
          nat->payload.d3d11_nv12_texture.texture);
      if (!dev || !tex) {
        std::fprintf(stderr, "FAIL: null D3D11 NV12 handles at frame %u\n", f);
        std::exit(1);
      }
      D3D11_TEXTURE2D_DESC td{};
      tex->GetDesc(&td);
      if (td.Format != DXGI_FORMAT_NV12 || td.Width != kW || td.Height != kH ||
          (td.BindFlags & D3D11_BIND_SHADER_RESOURCE) == 0) {
        std::fprintf(stderr,
                     "FAIL: bad NV12 texture desc fmt=%u %ux%u bind=0x%x\n",
                     static_cast<unsigned>(td.Format), td.Width, td.Height,
                     td.BindFlags);
        std::exit(1);
      }
      // Verify Y (R8_UNORM) and UV (R8G8_UNORM) SRV creation succeeds.
      D3D11_SHADER_RESOURCE_VIEW_DESC dy{};
      dy.Format = DXGI_FORMAT_R8_UNORM;
      dy.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
      dy.Texture2D.MipLevels = 1;
      ID3D11ShaderResourceView* srv_y = nullptr;
      D3D11_SHADER_RESOURCE_VIEW_DESC duv{};
      duv.Format = DXGI_FORMAT_R8G8_UNORM;
      duv.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
      duv.Texture2D.MipLevels = 1;
      ID3D11ShaderResourceView* srv_uv = nullptr;
      if (FAILED(dev->CreateShaderResourceView(tex, &dy, &srv_y)) ||
          FAILED(dev->CreateShaderResourceView(tex, &duv, &srv_uv))) {
        std::fprintf(stderr, "FAIL: NV12 Y/UV SRV creation failed\n");
        std::exit(1);
      }
      srv_y->Release();
      srv_uv->Release();

      if (!nat->copy_to_nv12 ||
          nat->copy_to_nv12(nat->owner, readback.data(), readback.size()) != 0) {
        std::fprintf(stderr, "FAIL: direct NV12 copy_to_nv12 failed\n");
        std::exit(1);
      }
      // Sample center pixel Y accuracy.
      const uint8_t got_y = readback[static_cast<size_t>(kH / 2) * kW + kW / 2];
      const double err = std::abs(static_cast<double>(got_y) - expected_y[f]);
      if (err > max_y_err) max_y_err = err;
      if (err > 15.0) {
        std::fprintf(stderr,
                     "FAIL: direct NV12 readback frame %u exp=%u got=%u\n", f,
                     expected_y[f], got_y);
        std::exit(1);
      }
      ++nv12_frames;
    });
    if (rc != 0) {
      std::fprintf(stderr, "FAIL: direct NV12 decode rc=%d at frame %u\n", rc,
                   f);
      std::exit(1);
    }
  }
  D3D11VideoDecoder::SetPreferDirectNv12Output(false);
  if (nv12_frames != kFrames) {
    std::fprintf(stderr, "FAIL: direct NV12 frames=%u != %u\n", nv12_frames,
                 kFrames);
    std::exit(1);
  }
  std::printf(
      "Direct D3D11 NV12 SRV output + 1080p sub-box copy + readback: PASS "
      "(frames=%u/%u max_y_err=%.1f)\n",
      nv12_frames, kFrames, max_y_err);
}

void TestNativeD3D11HevcInlineAndSplitFrame() {
  if (!D3D11VideoDecoder::IsSupported(VideoCodecType::H265)) {
    std::printf("Native D3D11VA HEVC inline test: SKIP (HEVC unsupported)\n");
    return;
  }
  auto clock = std::make_shared<SystemClock>();
  auto encode_seq = [&](uint32_t w, uint32_t h, unsigned count,
                        std::vector<std::vector<uint8_t>>& pkts,
                        std::vector<uint8_t>& expected_center_y) -> bool {
    NvidiaVideoEncoder enc(clock, VideoCodecType::H265);
    MediaCodecConfig cfg{};
    cfg.init_width = static_cast<int>(w);
    cfg.init_height = static_cast<int>(h);
    cfg.init_bitrate = 20'000'000;
    cfg.average_bitrate = 20'000'000;
    cfg.min_bitrate = 4'000'000;
    cfg.max_bitrate = 40'000'000;
    cfg.max_frame_rate = 60;
    cfg.min_frame_rate = 15;
    cfg.key_frame_interval = 120;
    cfg.video_content_type = MiniRtcVideoContentType::ScreenContent;
    if (enc.Init(cfg) != 0) return false;
    const size_t nv12_sz = static_cast<size_t>(w) * h * 3 / 2;
    std::vector<uint8_t> raw_buf(nv12_sz);
    for (unsigned i = 0; i < count; ++i) {
      FillGradientNv12(raw_buf.data(), w, h, i + 7);
      expected_center_y.push_back(raw_buf[static_cast<size_t>(h / 2) * w + w / 2]);
      RawFrame raw(raw_buf.data(), nv12_sz, w, h);
      raw.SetCapturedTimestamp(5'000'000 + static_cast<int64_t>(i) * 16667);
      int emitted = 0;
      if (enc.Encode(raw, [&](const EncodedFrame& ef) {
            pkts.emplace_back(ef.Buffer(), ef.Buffer() + ef.Size());
            ++emitted;
            return 0;
          }) != 0 ||
          emitted != 1) {
        std::fprintf(stderr, "FAIL: HEVC encode failed at %ux%u frame %u\n", w, h, i);
        std::exit(1);
      }
    }
    return true;
  };

  std::vector<std::vector<uint8_t>> pkts_1080;
  std::vector<uint8_t> exp_1080;
  std::vector<std::vector<uint8_t>> pkts_3024;
  std::vector<uint8_t> exp_3024;
  if (!encode_seq(1920, 1080, 8, pkts_1080, exp_1080) ||
      !encode_seq(3024, 1898, 24, pkts_3024, exp_3024)) {
    std::printf("Native D3D11VA HEVC inline test: SKIP (NVENC HEVC unavailable)\n");
    return;
  }

  D3D11VideoDecoder::SetPreferDirectNv12Output(true);
  D3D11VideoDecoder decoder(clock, true, VideoCodecType::H265);
  if (decoder.Init() != 0) {
    D3D11VideoDecoder::SetPreferDirectNv12Output(false);
    std::fprintf(stderr, "FAIL: Native D3D11VA HEVC Init failed\n");
    std::exit(1);
  }
  const std::string name = decoder.GetDecoderName();
  if (name != "D3D11VA-Native (H.265)") {
    D3D11VideoDecoder::SetPreferDirectNv12Output(false);
    std::printf("Native D3D11VA HEVC inline test: SKIP (backend=%s)\n", name.c_str());
    return;
  }

  auto verify_frame = [](const DecodedFrame* df, uint32_t w, uint32_t h,
                         uint8_t expected_y, double& max_err) {
    if (!df || df->DecodedWidth() != w || df->DecodedHeight() != h) {
      std::fprintf(stderr, "FAIL: HEVC decoded dims mismatch\n");
      std::exit(1);
    }
    const auto* nat = df->NativeFrame();
    if (!nat || nat->type != MiniRtcNativeVideoFrameD3D11Nv12Texture ||
        !nat->payload.d3d11_nv12_texture.texture ||
        !nat->payload.d3d11_nv12_texture.device) {
      std::fprintf(stderr, "FAIL: expected D3D11Nv12Texture native frame\n");
      std::exit(1);
    }
    std::vector<uint8_t> nv12(static_cast<size_t>(w) * h * 3 / 2);
    if (!nat->copy_to_nv12 ||
        nat->copy_to_nv12(nat->owner, nv12.data(), nv12.size()) != 0) {
      std::fprintf(stderr, "FAIL: HEVC direct NV12 copy_to_nv12 failed\n");
      std::exit(1);
    }
    const uint8_t got_y = nv12[static_cast<size_t>(h / 2) * w + w / 2];
    const double err = std::abs(static_cast<double>(got_y) - expected_y);
    if (err > max_err) max_err = err;
    if (err > 15.0) {
      std::fprintf(stderr, "FAIL: HEVC %ux%u pixel mismatch exp=%u got=%u\n",
                   w, h, expected_y, got_y);
      std::exit(1);
    }
  };

  double max_err = 0.0;
  unsigned inline_ok = 0;
  // Phase 1: 1920x1080 — frame 0 must decline inline (NeedsRebuild), frames 1..7 run inline.
  for (unsigned i = 0; i < pkts_1080.size(); ++i) {
    auto recv = std::make_unique<ReceivedFrame>(pkts_1080[i].data(), pkts_1080[i].size());
    recv->SetCapturedTimestamp(5'000'000 + static_cast<int64_t>(i) * 16667);
    recv->SetReceivedTimestamp(5'005'000 + static_cast<int64_t>(i) * 16667);
    bool got = false;
    std::function<void(const DecodedFrame*)> cb = [&](const DecodedFrame* df) {
      verify_frame(df, 1920, 1080, exp_1080[i], max_err);
      got = true;
    };
    if (i == 0) {
      if (decoder.TryDecodeInline(*recv, cb).has_value()) {
        std::fprintf(stderr, "FAIL: first HEVC keyframe must decline inline decode\n");
        std::exit(1);
      }
      if (decoder.Decode(std::move(recv), cb) != 0 || !got) {
        std::fprintf(stderr, "FAIL: first 1080p HEVC Decode failed\n");
        std::exit(1);
      }
    } else {
      auto r = decoder.TryDecodeInline(*recv, cb);
      if (!r || *r != 0 || !got) {
        std::fprintf(stderr, "FAIL: 1080p HEVC TryDecodeInline failed at %u\n", i);
        std::exit(1);
      }
      ++inline_ok;
    }
  }

  // Phase 2: Dynamic resolution switch to 3024x1898 (dual-NVENC split-frame on RTX 5080).
  for (unsigned i = 0; i < pkts_3024.size(); ++i) {
    auto recv = std::make_unique<ReceivedFrame>(pkts_3024[i].data(), pkts_3024[i].size());
    recv->SetCapturedTimestamp(6'000'000 + static_cast<int64_t>(i) * 16667);
    recv->SetReceivedTimestamp(6'005'000 + static_cast<int64_t>(i) * 16667);
    bool got = false;
    std::function<void(const DecodedFrame*)> cb = [&](const DecodedFrame* df) {
      verify_frame(df, 3024, 1898, exp_3024[i], max_err);
      got = true;
    };
    if (i == 0) {
      if (decoder.TryDecodeInline(*recv, cb).has_value()) {
        std::fprintf(stderr, "FAIL: resize SPS keyframe must decline inline decode\n");
        std::exit(1);
      }
      if (decoder.Decode(std::move(recv), cb) != 0 || !got) {
        std::fprintf(stderr, "FAIL: 3024x1898 HEVC resize Decode failed\n");
        std::exit(1);
      }
    } else {
      auto r = decoder.TryDecodeInline(*recv, cb);
      if (!r || *r != 0 || !got) {
        std::fprintf(stderr, "FAIL: 3024x1898 HEVC TryDecodeInline failed at %u\n", i);
        std::exit(1);
      }
      ++inline_ok;
    }
  }
  D3D11VideoDecoder::SetPreferDirectNv12Output(false);
  std::printf(
      "Native D3D11VA HEVC inline + 1080p->3024x1898 resize: PASS "
      "(inline_frames=%u max_y_err=%.1f)\n",
      inline_ok, max_err);
}
#endif

}  // namespace

int main() {
  TestAnnexBNalus();
  int ran = 0;
  ran += RunRoundtrip(VideoCodecType::H264, 1920, 1080, true) ? 1 : 0;
  ran += RunRoundtrip(VideoCodecType::H264, 1920, 1080, false) ? 1 : 0;
  ran += RunRoundtrip(VideoCodecType::H265, 1920, 1080, true) ? 1 : 0;
  ran += RunRoundtrip(VideoCodecType::H264, 2560, 1440, true) ? 1 : 0;
  ran += RunRoundtrip(VideoCodecType::H264, 3840, 2160, true) ? 1 : 0;
  ran += RunRoundtrip(VideoCodecType::H265, 3840, 2160, true) ? 1 : 0;
#if defined(_WIN32)
  TestWglDxInteropRoundtrip();
  TestDirectD3D11Nv12DecodeOutput();
  TestNativeD3D11HevcInlineAndSplitFrame();
#endif
  if (ran == 0) {
    std::printf("d3d11_decode_roundtrip_test: SKIP (0/6 roundtrips ran)\n");
    return 77;
  }
  std::printf("d3d11_decode_roundtrip_test: PASS (%d/6 roundtrips)\n", ran);
  return 0;
}
