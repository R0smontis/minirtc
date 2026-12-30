#include "d3d11_video_decoder.h"
#include "d3d11_hevc_decoder.h"
#include "d3d11_true_color.h"
#include "sdr_color.h"
#include <codecapi.h>
#include <d3d10_1.h>
#include <d3d11.h>
#include <dxgi1_2.h>
#include <wmcodecdsp.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <limits>
#include <atomic>
#include <cstdlib>
#include <mutex>
#include <vector>

#include "libyuv.h"
#include "native_nv12_frame.h"
#include "openh264/openh264_decoder.h"
#include "wmf/wmf_utils.h"

namespace minirtc {
namespace {
using wmf::ComPtr;

HRESULT CreateVideoDevice(const GUID& profile, ComPtr<ID3D11Device>& device,
                          ComPtr<ID3D11DeviceContext>& context,
                          DXGI_FORMAT format = DXGI_FORMAT_NV12,
                          UINT width = 1920, UINT height = 1080) {
  ComPtr<IDXGIFactory1> factory;
  HRESULT hr = CreateDXGIFactory1(IID_PPV_ARGS(&factory));
  if (FAILED(hr)) return hr;
  for (UINT index = 0;; ++index) {
    ComPtr<IDXGIAdapter1> adapter;
    hr = factory->EnumAdapters1(index, &adapter);
    if (hr == DXGI_ERROR_NOT_FOUND) break;
    if (FAILED(hr)) return hr;
    DXGI_ADAPTER_DESC1 adapter_desc{};
    if (FAILED(adapter->GetDesc1(&adapter_desc)) ||
        (adapter_desc.Flags & DXGI_ADAPTER_FLAG_SOFTWARE))
      continue;
    ComPtr<ID3D11Device> candidate;
    ComPtr<ID3D11DeviceContext> candidate_context;
    hr = D3D11CreateDevice(
        adapter.Get(), D3D_DRIVER_TYPE_UNKNOWN, nullptr,
        D3D11_CREATE_DEVICE_VIDEO_SUPPORT | D3D11_CREATE_DEVICE_BGRA_SUPPORT,
        nullptr, 0, D3D11_SDK_VERSION, &candidate, nullptr, &candidate_context);
    if (FAILED(hr)) continue;
    ComPtr<ID3D11VideoDevice> video;
    if (FAILED(candidate.As(&video))) continue;
    BOOL supported = FALSE;
    hr = video->CheckVideoDecoderFormat(&profile, format, &supported);
    if (FAILED(hr) || !supported) continue;
    D3D11_VIDEO_DECODER_DESC desc{};
    desc.Guid = profile;
    desc.SampleWidth = width;
    desc.SampleHeight = height;
    desc.OutputFormat = format;
    UINT configs = 0;
    if (FAILED(video->GetVideoDecoderConfigCount(&desc, &configs)) || !configs)
      continue;
    ComPtr<ID3D10Multithread> multithread;
    if (FAILED(candidate.As(&multithread))) continue;
    multithread->SetMultithreadProtected(TRUE);
    device = candidate;
    context = candidate_context;
    return S_OK;
  }
  return MF_E_UNSUPPORTED_D3D_TYPE;
}

struct FrameOutput {
  DecodedFrame frame;
  // Retains pooled pixels until the caller has finished its callback.
  NativeVideoFrameRef native;
};

struct FrameOutputs {
  FrameOutput first;
  bool has_first = false;
  std::vector<FrameOutput> extra;

  void Push(FrameOutput&& item) {
    if (!has_first) {
      first = std::move(item);
      has_first = true;
    } else {
      extra.push_back(std::move(item));
    }
  }
};

bool HasKeySlice(const ReceivedFrame& frame, bool hevc) {
  const auto nalus = wmf::AnnexBNalus(frame.Buffer(), frame.Size(), hevc);
  return std::any_of(nalus.begin(), nalus.end(), [hevc](const auto& nalu) {
    return nalu.IsKeySlice(hevc);
  });
}

constexpr size_t kD3D11BgraPoolSize = 6;

bool EnvFlagEnabled(const char* name) {
  const char* value = std::getenv(name);
  return value && value[0] != '\0' && std::strcmp(value, "0") != 0;
}

bool EnvFlagDisabled(const char* name) {
  const char* value = std::getenv(name);
  return value && value[0] == '0' && value[1] == '\0';
}

std::atomic<bool> g_prefer_direct_nv12_output{false};

// Pooled GPU NV12 surface (pure 3D SRV texture) owned by D3D11VideoDecoder's
// ID3D11Device. Native D3D11 renderers sample Y (R8_UNORM) and UV (R8G8_UNORM)
// directly in an HLSL pixel shader, skipping VideoProcessorBlt and halving
// decode VRAM bandwidth (~12.4 MB vs 33.2 MB at 4K). CPU consumers lazily read
// back normalized BT.601 limited-range NV12 via copy_to_nv12.
class D3D11Nv12TextureFrame {
 public:
  static D3D11Nv12TextureFrame* Create(ID3D11Device* device,
                                       ID3D11DeviceContext* context, UINT width,
                                       UINT height) {
    if (!device || !context || !width || !height) {
      return nullptr;
    }
    D3D11_TEXTURE2D_DESC desc{};
    desc.Width = width;
    desc.Height = height;
    desc.MipLevels = 1;
    desc.ArraySize = 1;
    desc.Format = DXGI_FORMAT_NV12;
    desc.SampleDesc.Count = 1;
    desc.Usage = D3D11_USAGE_DEFAULT;
    desc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    ComPtr<ID3D11Texture2D> texture;
    if (FAILED(device->CreateTexture2D(&desc, nullptr, &texture))) {
      return nullptr;
    }
    return new D3D11Nv12TextureFrame(device, context, std::move(texture), width,
                                     height);
  }

  void SetColor(SdrColor color) {
    color_ = color;
    descriptor_.payload.d3d11_nv12_texture.full_range =
        color.full_range ? 1 : 0;
    descriptor_.payload.d3d11_nv12_texture.bt709 = color.bt709 ? 1 : 0;
  }

  const MiniRtcNativeVideoFrame* Descriptor() const { return &descriptor_; }
  ID3D11Texture2D* Texture() const { return texture_.Get(); }
  UINT Width() const { return descriptor_.width; }
  UINT Height() const { return descriptor_.height; }
  bool IsFree() const { return refs_.load(std::memory_order_acquire) == 1; }
  void Retain() { refs_.fetch_add(1, std::memory_order_relaxed); }
  void Release() {
    if (refs_.fetch_sub(1, std::memory_order_acq_rel) == 1) {
      delete this;
    }
  }

 private:
  D3D11Nv12TextureFrame(ID3D11Device* device, ID3D11DeviceContext* context,
                        ComPtr<ID3D11Texture2D> texture, UINT width,
                        UINT height)
      : device_(device),
        context_(context),
        texture_(std::move(texture)) {
    descriptor_.struct_size = sizeof(descriptor_);
    descriptor_.type = MiniRtcNativeVideoFrameD3D11Nv12Texture;
    descriptor_.width = width;
    descriptor_.height = height;
    descriptor_.payload.d3d11_nv12_texture = {texture_.Get(), device_.Get(), 0,
                                              0};
    descriptor_.owner = this;
    descriptor_.retain = [](void* owner) {
      static_cast<D3D11Nv12TextureFrame*>(owner)->Retain();
    };
    descriptor_.release = [](void* owner) {
      static_cast<D3D11Nv12TextureFrame*>(owner)->Release();
    };
    descriptor_.copy_to_nv12 = &ReadbackToNv12;
  }

  static int ReadbackToNv12(void* owner, uint8_t* destination,
                            size_t destination_size) {
    auto& slot = *static_cast<D3D11Nv12TextureFrame*>(owner);
    const UINT w = slot.descriptor_.width;
    const UINT h = slot.descriptor_.height;
    size_t required = 0;
    if (!destination || !GetNv12FrameSize(w, h, &required) ||
        destination_size < required) {
      return -1;
    }
    std::lock_guard lock(slot.readback_mutex_);
    if (!slot.staging_) {
      D3D11_TEXTURE2D_DESC desc{};
      slot.texture_->GetDesc(&desc);
      desc.Usage = D3D11_USAGE_STAGING;
      desc.BindFlags = 0;
      desc.MiscFlags = 0;
      desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
      if (FAILED(slot.device_->CreateTexture2D(&desc, nullptr, &slot.staging_))) {
        return -1;
      }
    }
    slot.context_->CopyResource(slot.staging_.Get(), slot.texture_.Get());
    D3D11_MAPPED_SUBRESOURCE mapped{};
    if (FAILED(slot.context_->Map(slot.staging_.Get(), 0, D3D11_MAP_READ, 0,
                                  &mapped))) {
      return -1;
    }
    const auto* src = static_cast<const uint8_t*>(mapped.pData);
    const size_t pitch = mapped.RowPitch;
    const size_t pixels = static_cast<size_t>(w) * h;
    if (pitch == w) {
      std::memcpy(destination, src, pixels);
      std::memcpy(destination + pixels, src + pixels, pixels / 2);
    } else {
      libyuv::NV12Copy(src, static_cast<int>(pitch),
                       src + static_cast<size_t>(h) * pitch,
                       static_cast<int>(pitch), destination, static_cast<int>(w),
                       destination + pixels, static_cast<int>(w),
                       static_cast<int>(w), static_cast<int>(h));
    }
    slot.context_->Unmap(slot.staging_.Get(), 0);
    slot.color_.Normalize(destination, w, h);
    return 0;
  }

  ComPtr<ID3D11Device> device_;
  ComPtr<ID3D11DeviceContext> context_;
  ComPtr<ID3D11Texture2D> texture_;
  std::mutex readback_mutex_;
  ComPtr<ID3D11Texture2D> staging_;
  SdrColor color_{};
  std::atomic<uint32_t> refs_{1};
  MiniRtcNativeVideoFrame descriptor_{};
};

// Pooled GPU BGRA8 surface owned by D3D11VideoDecoder's ID3D11Device.
// Live video presentation consumes the D3D11 texture directly on the GPU
// (e.g. WGL_NV_DX_interop2) without any CPU staging readback or SdrColor pass.
// CPU consumers (gallery thumbnails, snapshots, fallback renderers, unit tests)
// materialize BT.601 limited-range NV12 lazily through copy_to_nv12.
// Pool textures are never bound directly as ID3D11VideoProcessorOutputView
// targets: on NVIDIA drivers, combining VideoProcessorBlt output views with
// WGL_NV_DX_interop2 on the same ID3D11Texture2D produces stale GL reads and
// crashes inside nvwgf2umx.dll on wglDXUnregisterObjectNV. Instead,
// VideoProcessorBlt writes to one internal scratch texture and CopyResource
// transfers into these clean 3D pool textures (enforcing video->3D sync).
class D3D11BgraFrame {
 public:
  static D3D11BgraFrame* Create(ID3D11Device* device,
                                ID3D11DeviceContext* context, UINT width,
                                UINT height, uint8_t source_444_bits = 0, bool hdr10 = false) {
    if (!device || !context || !width || !height) {
      return nullptr;
    }
    D3D11_TEXTURE2D_DESC desc{};
    desc.Width = width;
    desc.Height = height;
    desc.MipLevels = 1;
    desc.ArraySize = 1;
    desc.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
    desc.SampleDesc.Count = 1;
    desc.Usage = D3D11_USAGE_DEFAULT;
    desc.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
    // Both the 4:2:0 video processor and the 4:4:4 shader publish BGRA.
    // Share the pool slot, never the decoder DPB or the processor scratch
    // texture. Chroma describes the input and does not imply shareability.
    desc.MiscFlags = D3D11_RESOURCE_MISC_SHARED;
    ComPtr<ID3D11Texture2D> texture;
    ComPtr<IDXGIResource> resource;
    HANDLE handle = nullptr;
    if (FAILED(device->CreateTexture2D(&desc, nullptr, &texture)) ||
        FAILED(texture.As(&resource)) ||
        FAILED(resource->GetSharedHandle(&handle)) || !handle) {
      // Keep 4:2:0 hardware decoding and the existing readback path usable
      // even on devices that reject shared BGRA allocations.
      if (source_444_bits) return nullptr;
      resource.Reset();
      texture.Reset();
      handle = nullptr;
      desc.MiscFlags = 0;
      if (FAILED(device->CreateTexture2D(&desc, nullptr, &texture))) return nullptr;
    }
    ComPtr<ID3D11RenderTargetView> target;
    if (source_444_bits &&
        FAILED(device->CreateRenderTargetView(texture.Get(), nullptr, &target)))
      return nullptr;
    auto* frame = new D3D11BgraFrame(device, context, std::move(texture), width, height);
    frame->target_ = std::move(target);
    if (hdr10) {
      desc.Format = DXGI_FORMAT_R10G10B10A2_UNORM;
      desc.MiscFlags = 0;
      if (FAILED(device->CreateTexture2D(&desc, nullptr, &frame->pq_)) ||
          FAILED(device->CreateRenderTargetView(frame->pq_.Get(), nullptr, &frame->pq_target_))) {
        frame->Release();
        return nullptr;
      }
      frame->descriptor_.payload.d3d11_bgra.hdr10_texture = frame->pq_.Get();
    }
    frame->descriptor_.payload.d3d11_bgra.shared_handle = handle;
    frame->descriptor_.payload.d3d11_bgra.source_444_bits = source_444_bits;
    return frame;
  }

  const MiniRtcNativeVideoFrame* Descriptor() const { return &descriptor_; }
  ID3D11Texture2D* Texture() const { return texture_.Get(); }
  ID3D11RenderTargetView* Target() const { return target_.Get(); }
  ID3D11RenderTargetView* PqTarget() const { return pq_target_.Get(); }
  bool IsFree() const { return refs_.load(std::memory_order_acquire) == 1; }
  void Retain() { refs_.fetch_add(1, std::memory_order_relaxed); }
  void Release() {
    if (refs_.fetch_sub(1, std::memory_order_acq_rel) == 1) {
      delete this;
    }
  }

 private:
  D3D11BgraFrame(ID3D11Device* device, ID3D11DeviceContext* context,
                 ComPtr<ID3D11Texture2D> texture, UINT width, UINT height)
      : device_(device),
        context_(context),
        texture_(std::move(texture)) {
    descriptor_.struct_size = sizeof(descriptor_);
    descriptor_.type = MiniRtcNativeVideoFrameD3D11Bgra;
    descriptor_.width = width;
    descriptor_.height = height;
    descriptor_.payload.d3d11_bgra = {texture_.Get(), device_.Get(), nullptr, 0, nullptr};
    descriptor_.owner = this;
    descriptor_.retain = [](void* owner) {
      static_cast<D3D11BgraFrame*>(owner)->Retain();
    };
    descriptor_.release = [](void* owner) {
      static_cast<D3D11BgraFrame*>(owner)->Release();
    };
    descriptor_.copy_to_nv12 = &ReadbackToNv12;
  }

  static int ReadbackToNv12(void* owner, uint8_t* destination,
                            size_t destination_size) {
    auto& slot = *static_cast<D3D11BgraFrame*>(owner);
    const UINT w = slot.descriptor_.width;
    const UINT h = slot.descriptor_.height;
    size_t required = 0;
    if (!destination || !GetNv12FrameSize(w, h, &required) ||
        destination_size < required) {
      return -1;
    }
    std::lock_guard lock(slot.readback_mutex_);
    if (!slot.staging_) {
      D3D11_TEXTURE2D_DESC desc{};
      slot.texture_->GetDesc(&desc);
      desc.Usage = D3D11_USAGE_STAGING;
      desc.BindFlags = 0;
      desc.MiscFlags = 0;
      desc.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
      if (FAILED(slot.device_->CreateTexture2D(&desc, nullptr, &slot.staging_))) {
        return -1;
      }
    }
    slot.context_->CopyResource(slot.staging_.Get(), slot.texture_.Get());
    D3D11_MAPPED_SUBRESOURCE mapped{};
    if (FAILED(slot.context_->Map(slot.staging_.Get(), 0, D3D11_MAP_READ, 0,
                                  &mapped))) {
      return -1;
    }
    const size_t y_size = static_cast<size_t>(w) * h;
    const int rc = libyuv::ARGBToNV12(
        static_cast<const uint8_t*>(mapped.pData),
        static_cast<int>(mapped.RowPitch), destination, static_cast<int>(w),
        destination + y_size, static_cast<int>(w), static_cast<int>(w),
        static_cast<int>(h));
    slot.context_->Unmap(slot.staging_.Get(), 0);
    return rc == 0 ? 0 : -1;
  }

  ComPtr<ID3D11Device> device_;
  ComPtr<ID3D11DeviceContext> context_;
  ComPtr<ID3D11Texture2D> texture_;
  std::mutex readback_mutex_;
  ComPtr<ID3D11Texture2D> staging_;
  ComPtr<ID3D11RenderTargetView> target_, pq_target_;
  ComPtr<ID3D11Texture2D> pq_;
  std::atomic<uint32_t> refs_{1};
  MiniRtcNativeVideoFrame descriptor_{};
};
}  // namespace

struct NativeD3D11HevcDecoder::Output444 {
  D3D11TrueColor converter;
  bool hdr10 = false;
  std::array<D3D11BgraFrame*, kD3D11BgraPoolSize> slots{};
  UINT width = 0, height = 0;
  size_t next = 0;
  ~Output444() {
    for (auto* slot : slots) if (slot) slot->Release();
  }
};

const MiniRtcNativeVideoFrame* NativeD3D11HevcDecoder::Convert444(
    const DecodedSurface& surface) {
  if (gpu_444_disabled_) return nullptr;
  if (!output_444_ || output_444_->width != surface.width ||
      output_444_->height != surface.height || output_444_->hdr10 != surface.color.hdr10) {
    output_444_ = std::make_shared<Output444>();
    output_444_->hdr10 = surface.color.hdr10;
    output_444_->width = surface.width;
    output_444_->height = surface.height;
    if (EnvFlagEnabled("FARLINK_D3D11_CPU_READBACK") ||
        !output_444_->converter.Init(device_.Get(), format_, surface.width, surface.height, surface.color.hdr10)) {
      gpu_444_disabled_ = true;
      output_444_.reset();
      LOG_INFO("HEVC 4:4:4 GPU conversion unavailable; retaining planar output");
      return nullptr;
    }
  }
  auto& pool = *output_444_;
  for (size_t i = 0; i < pool.slots.size(); ++i) {
    auto& slot = pool.slots[pool.next];
    pool.next = (pool.next + 1) % pool.slots.size();
    if (!slot) {
      slot = D3D11BgraFrame::Create(device_.Get(), context_.Get(), surface.width,
                                    surface.height, format_ == DXGI_FORMAT_Y410 ? 10 : 8, pool.hdr10);
      if (!slot) {
        gpu_444_disabled_ = true;
        output_444_.reset();
        LOG_WARN("HEVC 4:4:4 shared surface creation failed; retaining planar output");
        return nullptr;
      }
    }
    if (!slot->IsFree()) continue;
    pool.converter.Draw(context_.Get(), surface.texture, surface.subresource,
                        surface.crop_x, surface.crop_y, surface.color.full_range,
                        slot->Target(), slot->PqTarget());
    context_->Flush();
    return slot->Descriptor();
  }
  return nullptr;
}

HRESULT NativeD3D11HevcDecoder::Init444(int bit_depth, UINT width, UINT height) {
  if ((bit_depth != 8 && bit_depth != 10) || !width || !height || width > 8192 ||
      height > 8192 || EnvFlagDisabled("MINIRTC_D3D11_NATIVE_HEVC")) return E_NOINTERFACE;
  // DXVA_ModeHEVC_VLD_Main_444 and DXVA_ModeHEVC_VLD_Main10_444 from dxva.h.
  constexpr GUID main444 = {0x4008018f, 0xf537, 0x4b36, {0x98, 0xcf, 0x61, 0xaf, 0x8a, 0x2c, 0x1a, 0x33}};
  constexpr GUID main10_444 = {0x0dabeffa, 0x4458, 0x4602, {0xbc, 0x03, 0x07, 0x95, 0x65, 0x9d, 0x61, 0x7c}};
  Reset();
  profile_ = bit_depth == 8 ? main444 : main10_444;
  format_ = bit_depth == 8 ? DXGI_FORMAT_AYUV : DXGI_FORMAT_Y410;
  HRESULT hr = CreateVideoDevice(profile_, device_, context_, format_, width, height);
  if (SUCCEEDED(hr)) hr = device_.As(&video_device_);
  if (SUCCEEDED(hr)) hr = context_.As(&video_context_);
  if (FAILED(hr)) Reset();
  return hr;
}

class D3D11VideoDecoder::Impl {
 public:
  Impl(std::shared_ptr<SystemClock> clock, bool native_output,
       VideoCodecType codec)
      : clock_(std::move(clock)),
        native_output_(native_output),
        hevc_(codec == VideoCodecType::H265),
        pool_(NativeNv12FramePool::Create()),
        force_cpu_readback_(EnvFlagEnabled("FARLINK_D3D11_CPU_READBACK")) {}
  ~Impl() {
    worker_.Call([this] {
      std::lock_guard<std::mutex> lock(native_hevc_mutex_);
      ResetLocked();
      fallback_.reset();
    });
  }

  void Reset() {
    std::lock_guard<std::mutex> lock(native_hevc_mutex_);
    ResetLocked();
  }

  void ResetLocked() {
    native_hevc_ready_.store(false, std::memory_order_release);
    using_native_hevc_ = false;
    native_hevc_.Reset();
    wmf::ShutdownTransform(decoder_);
    staging_.Reset();
    staging_width_ = staging_height_ = 0;
    ResetVideoProcessor();
    ResetNv12Pool();
    vp_disabled_ = false;
    nv12_direct_disabled_ = false;
    reusable_output_sample_.Reset();
    output_stream_info_ = {};
    has_output_stream_info_ = false;
    for (auto& slot : input_pool_) {
      slot.sample.Reset();
      slot.buffer.Reset();
      slot.capacity = 0;
    }
    manager_.Reset();
    context_.Reset();
    device_.Reset();
    timestamp_count_ = 0;
    width_ = height_ = crop_x_ = crop_y_ = 0;
  }

  HRESULT SetOutputType() {
    for (DWORD i = 0;; ++i) {
      ComPtr<IMFMediaType> type;
      HRESULT hr = decoder_->GetOutputAvailableType(0, i, &type);
      if (FAILED(hr)) return hr;
      GUID subtype{};
      if (FAILED(type->GetGUID(MF_MT_SUBTYPE, &subtype)) ||
          subtype != MFVideoFormat_NV12)
        continue;
      hr = decoder_->SetOutputType(0, type.Get(), 0);
      if (FAILED(hr)) continue;
      hr = MFGetAttributeSize(type.Get(), MF_MT_FRAME_SIZE, &width_, &height_);
      if (FAILED(hr)) return hr;
      color_ = {
          MFGetAttributeUINT32(type.Get(), MF_MT_VIDEO_NOMINAL_RANGE, 0) == MFNominalRange_0_255,
          MFGetAttributeUINT32(type.Get(), MF_MT_YUV_MATRIX, 0) == MFVideoTransferMatrix_BT709};
      crop_x_ = crop_y_ = 0;
      MFVideoArea area{};
      if (SUCCEEDED(type->GetBlob(MF_MT_MINIMUM_DISPLAY_APERTURE,
                                  reinterpret_cast<UINT8*>(&area), sizeof(area),
                                  nullptr)) ||
          SUCCEEDED(type->GetBlob(MF_MT_GEOMETRIC_APERTURE,
                                  reinterpret_cast<UINT8*>(&area), sizeof(area),
                                  nullptr))) {
        if (area.OffsetX.value < 0 || area.OffsetY.value < 0 ||
            area.OffsetX.fract || area.OffsetY.fract || area.Area.cx <= 0 ||
            area.Area.cy <= 0)
          return MF_E_INVALIDMEDIATYPE;
        crop_x_ = area.OffsetX.value;
        crop_y_ = area.OffsetY.value;
        width_ = area.Area.cx;
        height_ = area.Area.cy;
      }
      size_t size = 0;
      if (width_ > 8192 || height_ > 8192 || (crop_x_ & 1) || (crop_y_ & 1) ||
          !GetNv12FrameSize(width_, height_, &size))
        return MF_E_INVALIDMEDIATYPE;
      staging_.Reset();
      staging_width_ = staging_height_ = 0;
      ResetNv12Pool();
      reusable_output_sample_.Reset();
      output_stream_info_ = {};
      has_output_stream_info_ =
          SUCCEEDED(decoder_->GetOutputStreamInfo(0, &output_stream_info_));
      return S_OK;
    }
  }

  HRESULT Initialize() {
    std::lock_guard<std::mutex> lock(native_hevc_mutex_);
    ResetLocked();
    if (FAILED(worker_.Status())) return worker_.Status();
    const GUID& profile = hevc_ ? D3D11_DECODER_PROFILE_HEVC_VLD_MAIN
                                : D3D11_DECODER_PROFILE_H264_VLD_NOFGT;
    HRESULT hr = CreateVideoDevice(profile, device_, context_);
    if (FAILED(hr)) return hr;
    if (hevc_ && !native_hevc_disabled_ &&
        !EnvFlagDisabled("MINIRTC_D3D11_NATIVE_HEVC")) {
      hr = native_hevc_.Init(device_.Get(), context_.Get());
      if (SUCCEEDED(hr)) {
        using_native_hevc_ = true;
        native_hevc_ready_.store(true, std::memory_order_release);
        return S_OK;
      }
      LOG_WARN(
          "Native D3D11VA HEVC init failed (0x{:08x}); trying WMF HEVC MFT",
          static_cast<uint32_t>(hr));
    }
    UINT token = 0;
    hr = MFCreateDXGIDeviceManager(&token, &manager_);
    if (FAILED(hr)) return hr;
    hr = manager_->ResetDevice(device_.Get(), token);
    if (FAILED(hr)) return hr;
    if (!hevc_) {
      hr = CoCreateInstance(CLSID_CMSH264DecoderMFT, nullptr,
                            CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&decoder_));
      return FAILED(hr) ? hr : Configure();
    }

    // The HEVC Video Extension registers a synchronous, DXVA-aware MFT.
    // Activate the registered decoder (including Store-packaged codecs).
    MFT_REGISTER_TYPE_INFO input{MFMediaType_Video, MFVideoFormat_HEVC};
    MFT_REGISTER_TYPE_INFO output{MFMediaType_Video, MFVideoFormat_NV12};
    IMFActivate** activations = nullptr;
    UINT32 count = 0;
    hr = MFTEnumEx(MFT_CATEGORY_VIDEO_DECODER,
                   MFT_ENUM_FLAG_SYNCMFT | MFT_ENUM_FLAG_SORTANDFILTER, &input,
                   &output, &activations, &count);
    if (FAILED(hr)) return hr;
    hr = MF_E_TOPO_CODEC_NOT_FOUND;
    for (UINT32 i = 0; i < count; ++i) {
      if (FAILED(hr)) {
        hr = activations[i]->ActivateObject(IID_PPV_ARGS(&decoder_));
        if (SUCCEEDED(hr)) hr = Configure();
        if (SUCCEEDED(hr)) {
          activations[i]->DetachObject();
        } else {
          wmf::ShutdownTransform(decoder_);
          activations[i]->ShutdownObject();
        }
      }
      activations[i]->Release();
    }
    CoTaskMemFree(activations);
    return hr;
  }

  HRESULT Configure() {
    ComPtr<IMFAttributes> attributes;
    HRESULT hr = decoder_->GetAttributes(&attributes);
    if (FAILED(hr)) return hr;
    if (!MFGetAttributeUINT32(attributes.Get(), MF_SA_D3D11_AWARE, FALSE))
      return MF_E_UNSUPPORTED_D3D_TYPE;
    // Same GUID as MF_LOW_LATENCY, also available in older Windows headers.
    attributes->SetUINT32(CODECAPI_AVLowLatencyMode, TRUE);
    hr = decoder_->ProcessMessage(MFT_MESSAGE_SET_D3D_MANAGER,
                                  reinterpret_cast<ULONG_PTR>(manager_.Get()));
    if (FAILED(hr)) return hr;
    ComPtr<IMFMediaType> input;
    hr = MFCreateMediaType(&input);
    if (FAILED(hr)) return hr;
    input->SetGUID(MF_MT_MAJOR_TYPE, MFMediaType_Video);
    input->SetGUID(MF_MT_SUBTYPE,
                   hevc_ ? MFVideoFormat_HEVC : MFVideoFormat_H264);
    if (hevc_) {
      input->SetUINT32(MF_MT_MPEG2_PROFILE, eAVEncH265VProfile_Main_420_8);
      // The HEVC extension needs an initial frame size to accept the NV12
      // output type. ProcessOutput signals a format change on the first SPS.
      hr = MFSetAttributeSize(input.Get(), MF_MT_FRAME_SIZE, MINIRTC_INIT_WIDTH,
                              MINIRTC_INIT_HEIGHT);
      if (FAILED(hr)) return hr;
    }
    hr = decoder_->SetInputType(0, input.Get(), 0);
    if (FAILED(hr)) return hr;
    hr = SetOutputType();
    if (FAILED(hr)) return hr;
    hr = decoder_->ProcessMessage(MFT_MESSAGE_NOTIFY_BEGIN_STREAMING, 0);
    if (FAILED(hr)) return hr;
    return decoder_->ProcessMessage(MFT_MESSAGE_NOTIFY_START_OF_STREAM, 0);
  }

  void EnsureOutputGeometry(UINT w, UINT h, UINT crop_x, UINT crop_y,
                            SdrColor color) {
    if (w != width_ || h != height_) {
      staging_.Reset();
      staging_width_ = staging_height_ = 0;
      ResetNv12Pool();
      ResetVideoProcessor();
    }
    width_ = w;
    height_ = h;
    crop_x_ = crop_x;
    crop_y_ = crop_y;
    color_ = color;
  }

  HRESULT EmitDecodedTexture(ID3D11Texture2D* texture, UINT subresource,
                             int64_t captured_us, int64_t received_us,
                             int64_t decode_start_us, FrameOutput& output) {
    if (!texture) return E_INVALIDARG;
    D3D11_TEXTURE2D_DESC desc{};
    texture->GetDesc(&desc);
    if (desc.Format != DXGI_FORMAT_NV12 || width_ > desc.Width ||
        height_ > desc.Height || crop_x_ > desc.Width - width_ ||
        crop_y_ > desc.Height - height_)
      return MF_E_INVALIDMEDIATYPE;
    size_t size = 0;
    if (!GetNv12FrameSize(width_, height_, &size)) {
      return MF_E_INVALIDMEDIATYPE;
    }
    HRESULT hr = S_OK;
    bool copied_gpu = false;
    if (native_output_ && !force_cpu_readback_ && !nv12_direct_disabled_ &&
        D3D11VideoDecoder::PreferDirectNv12Output()) {
      D3D11Nv12TextureFrame* slot = AcquireNv12Slot(width_, height_);
      if (slot) {
        const bool exact_size =
            crop_x_ == 0 && crop_y_ == 0 && width_ == desc.Width &&
            height_ == desc.Height;
        if (exact_size) {
          context_->CopySubresourceRegion(slot->Texture(), 0, 0, 0, 0,
                                          texture, subresource, nullptr);
        } else {
          D3D11_BOX src_box{};
          src_box.left = crop_x_;
          src_box.top = crop_y_;
          src_box.front = 0;
          src_box.right = crop_x_ + width_;
          src_box.bottom = crop_y_ + height_;
          src_box.back = 1;
          context_->CopySubresourceRegion(slot->Texture(), 0, 0, 0, 0,
                                          texture, subresource, &src_box);
        }
        if (using_native_hevc_) {
          context_->Flush();
        }
        slot->SetColor(color_);
        output.native = NativeVideoFrameRef(slot->Descriptor());
        slot->Release();
        output.frame.SetSize(size);
        copied_gpu = true;
      } else {
        nv12_direct_disabled_ = true;
      }
    }
    if (!copied_gpu && native_output_ && !force_cpu_readback_ &&
        EnsureVideoProcessor(desc.Width, desc.Height)) {
      D3D11_VIDEO_PROCESSOR_INPUT_VIEW_DESC input_view_desc{};
      input_view_desc.FourCC = 0;
      input_view_desc.ViewDimension = D3D11_VPIV_DIMENSION_TEXTURE2D;
      input_view_desc.Texture2D.MipSlice = 0;
      input_view_desc.Texture2D.ArraySlice = subresource;
      ComPtr<ID3D11VideoProcessorInputView> input_view;
      hr = video_device_->CreateVideoProcessorInputView(
          texture, video_enumerator_.Get(), &input_view_desc,
          &input_view);
      D3D11BgraFrame* slot =
          SUCCEEDED(hr) ? AcquireBgraSlot(width_, height_) : nullptr;
      if (SUCCEEDED(hr) && slot) {
        D3D11_VIDEO_PROCESSOR_STREAM stream{};
        stream.Enable = TRUE;
        stream.pInputSurface = input_view.Get();
        hr = video_context_->VideoProcessorBlt(
            video_processor_.Get(), vp_output_view_.Get(), 0, 1, &stream);
        if (SUCCEEDED(hr)) {
          context_->CopyResource(slot->Texture(), vp_output_texture_.Get());
          context_->Flush();
          output.native = NativeVideoFrameRef(slot->Descriptor());
          slot->Release();
          output.frame.SetSize(size);
          copied_gpu = true;
        } else {
          slot->Release();
        }
      } else if (slot) {
        slot->Release();
      }
      if (!copied_gpu) {
        LOG_WARN("D3D11VA GPU VideoProcessorBlt failed (0x{:08x}); falling back to CPU staging readback",
                 static_cast<uint32_t>(hr));
        ResetVideoProcessor();
        vp_disabled_ = true;
      }
    }
    if (!copied_gpu) {
      if (!staging_ || staging_width_ != desc.Width ||
          staging_height_ != desc.Height) {
        staging_.Reset();
        staging_width_ = staging_height_ = 0;
        D3D11_TEXTURE2D_DESC staged = desc;
        staged.MipLevels = staged.ArraySize = 1;
        staged.Usage = D3D11_USAGE_STAGING;
        staged.BindFlags = staged.MiscFlags = 0;
        staged.CPUAccessFlags = D3D11_CPU_ACCESS_READ;
        hr = device_->CreateTexture2D(&staged, nullptr, &staging_);
        if (FAILED(hr)) return hr;
        staging_width_ = desc.Width;
        staging_height_ = desc.Height;
      }
      context_->CopySubresourceRegion(staging_.Get(), 0, 0, 0, 0, texture,
                                      subresource, nullptr);
      D3D11_MAPPED_SUBRESOURCE mapped{};
      hr = context_->Map(staging_.Get(), 0, D3D11_MAP_READ, 0, &mapped);
      if (FAILED(hr)) return hr;
      if (mapped.RowPitch < crop_x_ + width_) {
        context_->Unmap(staging_.Get(), 0);
        return MF_E_BUFFERTOOSMALL;
      }
      uint8_t* destination = nullptr;
      if (native_output_) {
        auto* native = pool_->Acquire(width_, height_);
        if (!native) {
          context_->Unmap(staging_.Get(), 0);
          return E_OUTOFMEMORY;
        }
        output.native = NativeVideoFrameRef(native->Descriptor());
        destination = native->YPlane();
        native->Release();
        // Size publishes once below, after the copy and Unmap complete.
      } else {
        output.frame = DecodedFrame(size, width_, height_);
        destination = output.frame.MutableBuffer();
      }
      const auto* source = static_cast<const uint8_t*>(mapped.pData);
      const size_t pitch = mapped.RowPitch;
      const size_t pixels = static_cast<size_t>(width_) * height_;
      if (crop_x_ == 0 && pitch == width_) {
        std::memcpy(destination, source + static_cast<size_t>(crop_y_) * pitch,
                    pixels);
        std::memcpy(
            destination + pixels,
            source + (static_cast<size_t>(desc.Height) + crop_y_ / 2) * pitch,
            pixels / 2);
      } else {
        libyuv::NV12Copy(
            source + static_cast<size_t>(crop_y_) * pitch + crop_x_,
            static_cast<int>(pitch),
            source +
                (static_cast<size_t>(desc.Height) + crop_y_ / 2) * pitch +
                crop_x_,
            static_cast<int>(pitch), destination, static_cast<int>(width_),
            destination + pixels, static_cast<int>(width_),
            static_cast<int>(width_), static_cast<int>(height_));
      }
      context_->Unmap(staging_.Get(), 0);
      // Publish the logical size exactly once, only after the full copy has
      // completed and the staging texture is unmapped. The capacity constructor
      // leaves Size() at zero; sealing before completion could expose partial
      // pixels, and sealing never would discard every frame.
      output.frame.SetSize(size);
      color_.Normalize(destination, width_, height_);
    }
    output.frame.SetWidth(width_);
    output.frame.SetHeight(height_);
    output.frame.SetDecodedWidth(width_);
    output.frame.SetDecodedHeight(height_);
    output.frame.SetCapturedTimestamp(captured_us);
    output.frame.SetReceivedTimestamp(received_us);
    output.frame.SetDecodeStartTimestamp(decode_start_us);
    output.frame.SetDecodedTimestamp(clock_->CurrentTime());
    return S_OK;
  }

  HRESULT DecodeNativeHevcLocked(const ReceivedFrame& frame,
                                 FrameOutput& output, bool& produced) {
    produced = false;
    NativeD3D11HevcDecoder::DecodedSurface surf{};
    const HRESULT hr =
        native_hevc_.Decode(frame.Buffer(), frame.Size(), surf);
    if (hr == S_FALSE) return S_OK;
    if (FAILED(hr)) return hr;
    EnsureOutputGeometry(surf.width, surf.height, surf.crop_x, surf.crop_y,
                         surf.color);
    const HRESULT emit_hr = EmitDecodedTexture(
        surf.texture, surf.subresource, frame.CapturedTimestamp(),
        frame.ReceivedTimestamp(), frame.DecodeStartTimestamp(), output);
    if (SUCCEEDED(emit_hr)) produced = true;
    return emit_hr;
  }

  HRESULT CopyFrame(IMFSample* sample, FrameOutput& output) {
    ComPtr<IMFMediaBuffer> buffer;
    HRESULT hr = sample->GetBufferByIndex(0, &buffer);
    if (FAILED(hr)) return hr;
    ComPtr<IMFDXGIBuffer> dxgi;
    hr = buffer.As(&dxgi);
    // Do not report hardware decoding when the MFT silently returns CPU data.
    if (FAILED(hr)) return MF_E_UNSUPPORTED_D3D_TYPE;
    ComPtr<ID3D11Texture2D> texture;
    hr = dxgi->GetResource(IID_PPV_ARGS(&texture));
    if (FAILED(hr)) return hr;
    UINT subresource = 0;
    hr = dxgi->GetSubresourceIndex(&subresource);
    if (FAILED(hr)) return hr;
    LONGLONG time = 0;
    hr = sample->GetSampleTime(&time);
    if (FAILED(hr)) return hr;
    size_t match = timestamp_count_;
    for (size_t i = 0; i < timestamp_count_; ++i) {
      if (timestamps_[i].sample_time == time) {
        match = i;
        break;
      }
    }
    if (match == timestamp_count_) return MF_E_INVALID_TIMESTAMP;
    const int64_t captured_us = timestamps_[match].captured_us;
    const int64_t received_us = timestamps_[match].received_us;
    const int64_t decode_start_us = timestamps_[match].decode_start_us;
    for (size_t i = match + 1; i < timestamp_count_; ++i) {
      timestamps_[i - 1] = timestamps_[i];
    }
    --timestamp_count_;
    return EmitDecodedTexture(texture.Get(), subresource, captured_us,
                              received_us, decode_start_us, output);
  }

  HRESULT AcquireInputSample(const uint8_t* data, size_t size, LONGLONG time,
                             LONGLONG duration, ComPtr<IMFSample>& out) {
    if (!data || !size || size > std::numeric_limits<DWORD>::max())
      return E_INVALIDARG;
    for (auto& slot : input_pool_) {
      if (!slot.sample) {
        const DWORD cap = static_cast<DWORD>(std::min<size_t>(
            std::numeric_limits<DWORD>::max(), std::max<size_t>(size, 65536)));
        ComPtr<IMFMediaBuffer> buf;
        HRESULT hr = MFCreateMemoryBuffer(cap, &buf);
        if (FAILED(hr)) return hr;
        ComPtr<IMFSample> created;
        hr = MFCreateSample(&created);
        if (FAILED(hr)) return hr;
        hr = created->AddBuffer(buf.Get());
        if (FAILED(hr)) return hr;
        hr = wmf::FillSampleBuffer(created.Get(), buf.Get(), data, size, time,
                                   duration);
        if (FAILED(hr)) return hr;
        slot.sample = created;
        slot.buffer = buf;
        slot.capacity = cap;
        out = created;
        return S_OK;
      }
      slot.sample->AddRef();
      const ULONG refs = slot.sample->Release();
      if (refs != 1) continue;
      if (slot.capacity < size) {
        const size_t grown = size + size / 2;
        const DWORD cap = static_cast<DWORD>(
            std::min<size_t>(std::numeric_limits<DWORD>::max(), grown));
        ComPtr<IMFMediaBuffer> buf;
        HRESULT hr = MFCreateMemoryBuffer(cap, &buf);
        if (FAILED(hr)) return hr;
        ComPtr<IMFSample> created;
        hr = MFCreateSample(&created);
        if (FAILED(hr)) return hr;
        hr = created->AddBuffer(buf.Get());
        if (FAILED(hr)) return hr;
        slot.sample = created;
        slot.buffer = buf;
        slot.capacity = cap;
      }
      HRESULT hr = wmf::FillSampleBuffer(slot.sample.Get(), slot.buffer.Get(),
                                         data, size, time, duration);
      if (FAILED(hr)) return hr;
      out = slot.sample;
      return S_OK;
    }
    return wmf::CreateSample(data, size, time, duration, out);
  }

  HRESULT ReadFrames(FrameOutputs& output) {
    // Bound retries for malformed streams and repeated driver stream changes.
    for (unsigned i = 0; i < 64; ++i) {
      ComPtr<IMFSample> sample;
      const HRESULT hr =
          has_output_stream_info_
              ? wmf::ReadOutput(decoder_.Get(), 0, output_stream_info_, sample,
                                reusable_output_sample_)
              : wmf::ReadOutput(decoder_.Get(), 0, sample);
      if (hr == MF_E_TRANSFORM_NEED_MORE_INPUT) return S_OK;
      if (hr == MF_E_TRANSFORM_STREAM_CHANGE) {
        const HRESULT changed = SetOutputType();
        if (FAILED(changed)) return changed;
        continue;
      }
      if (FAILED(hr)) return hr;
      if (!sample) continue;
      FrameOutput frame;
      const HRESULT copied = CopyFrame(sample.Get(), frame);
      if (FAILED(copied)) return copied;
      output.Push(std::move(frame));
    }
    return E_UNEXPECTED;
  }

  HRESULT DecodeHardware(const ReceivedFrame& frame, FrameOutputs& output) {
    if (!decoder_) return MF_E_NOT_INITIALIZED;
    ComPtr<IMFSample> sample;
    const LONGLONG time = next_time_;
    next_time_ += 166667;
    HRESULT hr =
        AcquireInputSample(frame.Buffer(), frame.Size(), time, 166667, sample);
    if (FAILED(hr)) return hr;
    hr = decoder_->ProcessInput(0, sample.Get(), 0);
    if (hr == MF_E_NOTACCEPTING) {
      hr = ReadFrames(output);
      if (FAILED(hr)) return hr;
      // The rejected input was not consumed. Retry that exact sample.
      hr = decoder_->ProcessInput(0, sample.Get(), 0);
    }
    if (FAILED(hr)) return hr;
    if (timestamp_count_ >= timestamps_.size()) return MF_E_NOTACCEPTING;
    timestamps_[timestamp_count_++] = {time, frame.CapturedTimestamp(),
                                        frame.ReceivedTimestamp(),
                                        frame.DecodeStartTimestamp()};
    if (timestamp_count_ > 64) return MF_E_NOTACCEPTING;
    return ReadFrames(output);
  }

  int StartFallback() {
    Reset();
    fallback_ = std::make_unique<OpenH264Decoder>(clock_, native_output_);
    if (fallback_->Init() == 0) return 0;
    fallback_.reset();
    return -1;
  }

  int FallbackNativeHevcToWmf(const ReceivedFrame& frame, FrameOutputs& output) {
    native_hevc_disabled_ = true;
    const HRESULT init_hr = Initialize();
    if (FAILED(init_hr)) {
      LOG_WARN("WMF HEVC MFT fallback initialization failed (0x{:08x})",
               static_cast<uint32_t>(init_hr));
      // Preserve native HEVC retry on machines without the Store HEVC MFT.
      native_hevc_disabled_ = false;
      Reset();
      return -1;
    }
    if (!HasKeySlice(frame, true)) return -1;
    const HRESULT dec_hr = DecodeHardware(frame, output);
    if (SUCCEEDED(dec_hr)) return 0;
    LOG_WARN("WMF HEVC MFT fallback decoding failed (0x{:08x})",
             static_cast<uint32_t>(dec_hr));
    Reset();
    return -1;
  }

  void ResetVideoProcessor() {
    for (auto* slot : bgra_pool_) {
      slot->Release();
    }
    bgra_pool_.clear();
    bgra_pool_cursor_ = 0;
    vp_output_view_.Reset();
    vp_output_texture_.Reset();
    video_processor_.Reset();
    video_enumerator_.Reset();
    video_context_.Reset();
    video_device_.Reset();
    vp_src_w_ = vp_src_h_ = vp_dst_w_ = vp_dst_h_ = 0;
    vp_crop_x_ = vp_crop_y_ = 0;
    vp_color_ = {};
  }

  void ResetNv12Pool() {
    for (auto* slot : nv12_pool_) {
      slot->Release();
    }
    nv12_pool_.clear();
    nv12_pool_cursor_ = 0;
  }

  D3D11Nv12TextureFrame* AcquireNv12Slot(UINT width, UINT height) {
    constexpr size_t kMinRoundRobinSlots = 4;
    if (nv12_pool_.size() >= kMinRoundRobinSlots) {
      const size_t n = nv12_pool_.size();
      for (size_t offset = 0; offset < n; ++offset) {
        const size_t idx = (nv12_pool_cursor_ + offset) % n;
        if (nv12_pool_[idx]->IsFree() && nv12_pool_[idx]->Width() == width &&
            nv12_pool_[idx]->Height() == height) {
          nv12_pool_cursor_ = (idx + 1) % n;
          nv12_pool_[idx]->Retain();
          return nv12_pool_[idx];
        }
      }
    }
    auto* created =
        D3D11Nv12TextureFrame::Create(device_.Get(), context_.Get(), width, height);
    if (!created) return nullptr;
    if (nv12_pool_.size() < kD3D11BgraPoolSize) {
      nv12_pool_.push_back(created);
      nv12_pool_cursor_ = 0;
      created->Retain();
    }
    return created;
  }

  void ApplyVideoProcessorState() {
    D3D11_VIDEO_PROCESSOR_COLOR_SPACE yuv{};
    yuv.Nominal_Range = color_.full_range
                            ? D3D11_VIDEO_PROCESSOR_NOMINAL_RANGE_0_255
                            : D3D11_VIDEO_PROCESSOR_NOMINAL_RANGE_16_235;
    yuv.YCbCr_Matrix = color_.bt709 ? 1 : 0;
    D3D11_VIDEO_PROCESSOR_COLOR_SPACE rgb{};
    rgb.RGB_Range = 0;
    rgb.Nominal_Range = D3D11_VIDEO_PROCESSOR_NOMINAL_RANGE_0_255;
    video_context_->VideoProcessorSetStreamColorSpace(video_processor_.Get(), 0,
                                                      &yuv);
    video_context_->VideoProcessorSetOutputColorSpace(video_processor_.Get(),
                                                      &rgb);
    video_context_->VideoProcessorSetStreamFrameFormat(
        video_processor_.Get(), 0, D3D11_VIDEO_FRAME_FORMAT_PROGRESSIVE);
    const RECT src{static_cast<LONG>(crop_x_), static_cast<LONG>(crop_y_),
                   static_cast<LONG>(crop_x_ + width_),
                   static_cast<LONG>(crop_y_ + height_)};
    const RECT dst{0, 0, static_cast<LONG>(width_), static_cast<LONG>(height_)};
    video_context_->VideoProcessorSetStreamSourceRect(video_processor_.Get(), 0,
                                                      TRUE, &src);
    video_context_->VideoProcessorSetStreamDestRect(video_processor_.Get(), 0,
                                                    TRUE, &dst);
    video_context_->VideoProcessorSetOutputTargetRect(video_processor_.Get(),
                                                      TRUE, &dst);
    video_context_->VideoProcessorSetStreamAutoProcessingMode(
        video_processor_.Get(), 0, FALSE);
    vp_crop_x_ = crop_x_;
    vp_crop_y_ = crop_y_;
    vp_color_ = color_;
  }

  bool EnsureVideoProcessor(UINT src_w, UINT src_h) {
    if (vp_disabled_ || !device_ || !context_ || !width_ || !height_) {
      return false;
    }
    if (video_processor_ && vp_src_w_ == src_w && vp_src_h_ == src_h &&
        vp_dst_w_ == width_ && vp_dst_h_ == height_) {
      if (vp_crop_x_ != crop_x_ || vp_crop_y_ != crop_y_ ||
          vp_color_.full_range != color_.full_range ||
          vp_color_.bt709 != color_.bt709) {
        ApplyVideoProcessorState();
      }
      return true;
    }
    ResetVideoProcessor();
    if (FAILED(device_.As(&video_device_)) ||
        FAILED(context_.As(&video_context_))) {
      vp_disabled_ = true;
      return false;
    }
    D3D11_VIDEO_PROCESSOR_CONTENT_DESC content{};
    content.InputFrameFormat = D3D11_VIDEO_FRAME_FORMAT_PROGRESSIVE;
    content.InputWidth = src_w;
    content.InputHeight = src_h;
    content.OutputWidth = width_;
    content.OutputHeight = height_;
    content.InputFrameRate = content.OutputFrameRate = {60, 1};
    content.Usage = D3D11_VIDEO_USAGE_PLAYBACK_NORMAL;
    UINT input_support = 0;
    UINT output_support = 0;
    if (FAILED(video_device_->CreateVideoProcessorEnumerator(
            &content, &video_enumerator_)) ||
        FAILED(video_enumerator_->CheckVideoProcessorFormat(
            DXGI_FORMAT_NV12, &input_support)) ||
        !(input_support & D3D11_VIDEO_PROCESSOR_FORMAT_SUPPORT_INPUT) ||
        FAILED(video_enumerator_->CheckVideoProcessorFormat(
            DXGI_FORMAT_B8G8R8A8_UNORM, &output_support)) ||
        !(output_support & D3D11_VIDEO_PROCESSOR_FORMAT_SUPPORT_OUTPUT) ||
        FAILED(video_device_->CreateVideoProcessor(video_enumerator_.Get(), 0,
                                                   &video_processor_))) {
      ResetVideoProcessor();
      vp_disabled_ = true;
      return false;
    }
    D3D11_TEXTURE2D_DESC out_desc{};
    out_desc.Width = width_;
    out_desc.Height = height_;
    out_desc.MipLevels = 1;
    out_desc.ArraySize = 1;
    out_desc.Format = DXGI_FORMAT_B8G8R8A8_UNORM;
    out_desc.SampleDesc.Count = 1;
    out_desc.Usage = D3D11_USAGE_DEFAULT;
    out_desc.BindFlags = D3D11_BIND_RENDER_TARGET | D3D11_BIND_SHADER_RESOURCE;
    D3D11_VIDEO_PROCESSOR_OUTPUT_VIEW_DESC view_desc{};
    view_desc.ViewDimension = D3D11_VPOV_DIMENSION_TEXTURE2D;
    if (FAILED(device_->CreateTexture2D(&out_desc, nullptr,
                                        &vp_output_texture_)) ||
        FAILED(video_device_->CreateVideoProcessorOutputView(
            vp_output_texture_.Get(), video_enumerator_.Get(), &view_desc,
            &vp_output_view_))) {
      ResetVideoProcessor();
      vp_disabled_ = true;
      return false;
    }
    vp_src_w_ = src_w;
    vp_src_h_ = src_h;
    vp_dst_w_ = width_;
    vp_dst_h_ = height_;
    ApplyVideoProcessorState();
    return true;
  }

  D3D11BgraFrame* AcquireBgraSlot(UINT width, UINT height) {
    constexpr size_t kMinRoundRobinSlots = 4;
    if (bgra_pool_.size() >= kMinRoundRobinSlots) {
      const size_t n = bgra_pool_.size();
      for (size_t offset = 0; offset < n; ++offset) {
        const size_t idx = (bgra_pool_cursor_ + offset) % n;
        if (bgra_pool_[idx]->IsFree()) {
          bgra_pool_cursor_ = (idx + 1) % n;
          bgra_pool_[idx]->Retain();
          return bgra_pool_[idx];
        }
      }
    }
    auto* created =
        D3D11BgraFrame::Create(device_.Get(), context_.Get(), width, height);
    if (!created) return nullptr;
    if (bgra_pool_.empty()) {
      LOG_INFO("D3D11VA 4:2:0 BGRA pool {}x{}, DXGI sharing={}", width, height,
               created->Descriptor()->payload.d3d11_bgra.shared_handle != nullptr);
    }
    if (bgra_pool_.size() < kD3D11BgraPoolSize) {
      bgra_pool_.push_back(created);
      bgra_pool_cursor_ = 0;
      created->Retain();
    }
    return created;
  }

  struct PooledInputSample {
    ComPtr<IMFSample> sample;
    ComPtr<IMFMediaBuffer> buffer;
    DWORD capacity = 0;
  };
  struct TimestampEntry {
    LONGLONG sample_time = 0;
    int64_t captured_us = 0;
    int64_t received_us = 0;
    int64_t decode_start_us = 0;
  };

  wmf::CodecThread worker_;
  std::shared_ptr<SystemClock> clock_;
  bool native_output_;
  const bool hevc_;
  bool initialized_ = false;
  std::shared_ptr<NativeNv12FramePool> pool_;
  ComPtr<ID3D11Device> device_;
  ComPtr<ID3D11DeviceContext> context_;
  ComPtr<IMFDXGIDeviceManager> manager_;
  ComPtr<IMFTransform> decoder_;
  NativeD3D11HevcDecoder native_hevc_;
  bool using_native_hevc_ = false;
  bool native_hevc_disabled_ = false;
  std::atomic<bool> native_hevc_ready_{false};
  mutable std::mutex native_hevc_mutex_;
  ComPtr<ID3D11Texture2D> staging_;
  UINT staging_width_ = 0;
  UINT staging_height_ = 0;
  const bool force_cpu_readback_ = false;
  bool vp_disabled_ = false;
  ComPtr<ID3D11VideoDevice> video_device_;
  ComPtr<ID3D11VideoContext> video_context_;
  ComPtr<ID3D11VideoProcessorEnumerator> video_enumerator_;
  ComPtr<ID3D11VideoProcessor> video_processor_;
  std::vector<D3D11BgraFrame*> bgra_pool_;
  ComPtr<ID3D11Texture2D> vp_output_texture_;
  ComPtr<ID3D11VideoProcessorOutputView> vp_output_view_;
  size_t bgra_pool_cursor_ = 0;
  bool nv12_direct_disabled_ = false;
  std::vector<D3D11Nv12TextureFrame*> nv12_pool_;
  size_t nv12_pool_cursor_ = 0;
  UINT vp_src_w_ = 0, vp_src_h_ = 0, vp_dst_w_ = 0, vp_dst_h_ = 0;
  UINT vp_crop_x_ = 0, vp_crop_y_ = 0;
  SdrColor vp_color_{};
  MFT_OUTPUT_STREAM_INFO output_stream_info_{};
  bool has_output_stream_info_ = false;
  ComPtr<IMFSample> reusable_output_sample_;
  std::array<PooledInputSample, 4> input_pool_;
  SdrColor color_;
  UINT width_ = 0, height_ = 0, crop_x_ = 0, crop_y_ = 0;
  LONGLONG next_time_ = 0;
  std::array<TimestampEntry, 65> timestamps_{};
  size_t timestamp_count_ = 0;
  std::unique_ptr<OpenH264Decoder> fallback_;
};

D3D11VideoDecoder::D3D11VideoDecoder(std::shared_ptr<SystemClock> clock,
                                     bool native_video_output,
                                     VideoCodecType codec)
    : impl_(std::make_unique<Impl>(std::move(clock), native_video_output,
                                   codec)) {}
D3D11VideoDecoder::~D3D11VideoDecoder() = default;

bool D3D11VideoDecoder::IsSupported(VideoCodecType codec) {
  if (codec != VideoCodecType::H264 && codec != VideoCodecType::H265)
    return false;
  if (codec == VideoCodecType::H265 &&
      !EnvFlagDisabled("MINIRTC_D3D11_NATIVE_HEVC")) {
    ComPtr<ID3D11Device> dev;
    ComPtr<ID3D11DeviceContext> ctx;
    if (SUCCEEDED(CreateVideoDevice(D3D11_DECODER_PROFILE_HEVC_VLD_MAIN, dev,
                                    ctx)) &&
        NativeD3D11HevcDecoder::IsDeviceSupported(dev.Get())) {
      return true;
    }
  }
  Impl probe(std::make_shared<SystemClock>(), false, codec);
  return probe.worker_.Call([&] { return SUCCEEDED(probe.Initialize()); });
}

int D3D11VideoDecoder::Init() {
  return impl_->worker_.Call([&] {
    impl_->fallback_.reset();
    impl_->native_hevc_disabled_ = false;
    const HRESULT hr = impl_->Initialize();
    if (SUCCEEDED(hr)) {
      impl_->initialized_ = true;
      return 0;
    }
    if (impl_->hevc_) {
      LOG_WARN("D3D11VA HEVC initialization failed (0x{:08x})",
               static_cast<uint32_t>(hr));
      impl_->initialized_ = false;
      return -1;
    }
    LOG_WARN("D3D11VA initialization failed (0x{:08x}); using OpenH264",
             static_cast<uint32_t>(hr));
    impl_->initialized_ = impl_->StartFallback() == 0;
    return impl_->initialized_ ? 0 : -1;
  });
}

bool D3D11VideoDecoder::CanDecodeInline(const ReceivedFrame& frame) const {
  if (!impl_->native_hevc_ready_.load(std::memory_order_acquire)) {
    return false;
  }
  if (!frame.Buffer() || !frame.Size()) return false;
  std::unique_lock<std::mutex> lock(impl_->native_hevc_mutex_,
                                    std::try_to_lock);
  if (!lock.owns_lock() || !impl_->initialized_ || !impl_->using_native_hevc_) {
    return false;
  }
  return !impl_->native_hevc_.NeedsRebuild(frame.Buffer(), frame.Size());
}

std::optional<int> D3D11VideoDecoder::TryDecodeInline(
    const ReceivedFrame& frame,
    std::function<void(const DecodedFrame*)>& callback) {
  if (!impl_->native_hevc_ready_.load(std::memory_order_acquire)) {
    return std::nullopt;
  }
  if (!frame.Buffer() || !frame.Size() ||
      frame.Size() > static_cast<size_t>(std::numeric_limits<int>::max())) {
    return -1;
  }
  FrameOutput output;
  bool produced = false;
  HRESULT hr = S_OK;
  bool was_synced = false;
  {
    std::unique_lock<std::mutex> lock(impl_->native_hevc_mutex_,
                                      std::try_to_lock);
    if (!lock.owns_lock() || !impl_->initialized_ ||
        !impl_->using_native_hevc_) {
      return std::nullopt;
    }
    if (impl_->native_hevc_.NeedsRebuild(frame.Buffer(), frame.Size())) {
      return std::nullopt;
    }
    was_synced = impl_->native_hevc_.HasSynced();
    hr = impl_->DecodeNativeHevcLocked(frame, output, produced);
  }
  if (FAILED(hr)) {
    if (hr == DXGI_ERROR_DEVICE_REMOVED || hr == DXGI_ERROR_DEVICE_RESET ||
        hr == E_NOINTERFACE || !was_synced) {
      impl_->native_hevc_ready_.store(false, std::memory_order_release);
      return std::nullopt;
    }
    LOG_WARN("Native D3D11VA HEVC inline decode failed (0x{:08x})",
             static_cast<uint32_t>(hr));
    return -1;
  }
  if (produced) {
    output.frame.SetNativeFrame(output.native.Get());
    if (callback) callback(&output.frame);
  }
  return 0;
}

int D3D11VideoDecoder::Decode(
    std::unique_ptr<ReceivedFrame> frame,
    std::function<void(const DecodedFrame*)> callback) {
  if (!frame || !frame->Buffer() || !frame->Size() ||
      frame->Size() > static_cast<size_t>(std::numeric_limits<int>::max()))
    return -1;
  if (impl_->native_hevc_ready_.load(std::memory_order_acquire)) {
    FrameOutput output;
    bool produced = false;
    HRESULT hr = S_OK;
    bool handled = false;
    bool was_synced = false;
    {
      std::lock_guard<std::mutex> lock(impl_->native_hevc_mutex_);
      if (impl_->initialized_ && impl_->using_native_hevc_) {
        handled = true;
        was_synced = impl_->native_hevc_.HasSynced();
        hr = impl_->DecodeNativeHevcLocked(*frame, output, produced);
      }
    }
    if (handled) {
      if (SUCCEEDED(hr)) {
        if (produced) {
          output.frame.SetNativeFrame(output.native.Get());
          if (callback) callback(&output.frame);
        }
        return 0;
      }
      if (hr == DXGI_ERROR_DEVICE_REMOVED || hr == DXGI_ERROR_DEVICE_RESET) {
        LOG_WARN("Native D3D11VA HEVC device lost (0x{:08x}); resetting",
                 static_cast<uint32_t>(hr));
        impl_->worker_.Call([&] { impl_->Reset(); });
        return -1;
      }
      if (hr == E_NOINTERFACE || (!was_synced && HasKeySlice(*frame, true))) {
        LOG_WARN("Native D3D11VA HEVC unsupported for stream (0x{:08x}); "
                 "falling back to WMF HEVC MFT",
                 static_cast<uint32_t>(hr));
        FrameOutputs fallback_output;
        const int fb_res = impl_->worker_.Call(
            [&] { return impl_->FallbackNativeHevcToWmf(*frame, fallback_output); });
        if (fallback_output.has_first) {
          fallback_output.first.frame.SetNativeFrame(
              fallback_output.first.native.Get());
          if (callback) callback(&fallback_output.first.frame);
          for (auto& decoded : fallback_output.extra) {
            decoded.frame.SetNativeFrame(decoded.native.Get());
            if (callback) callback(&decoded.frame);
          }
        }
        return fb_res;
      }
      LOG_WARN("Native D3D11VA HEVC decoding failed (0x{:08x})",
               static_cast<uint32_t>(hr));
      return -1;
    }
  }
  FrameOutputs output;
  const int result = impl_->worker_.Call([&] {
    if (!impl_->initialized_) return -1;
    if (!impl_->fallback_) {
      if (impl_->hevc_ && !impl_->decoder_ && !impl_->using_native_hevc_ &&
          (!HasKeySlice(*frame, true) || FAILED(impl_->Initialize())))
        return -1;
      if (impl_->using_native_hevc_) {
        FrameOutput item;
        bool produced = false;
        HRESULT hr = S_OK;
        bool was_synced = false;
        {
          std::lock_guard<std::mutex> lock(impl_->native_hevc_mutex_);
          was_synced = impl_->native_hevc_.HasSynced();
          hr = impl_->DecodeNativeHevcLocked(*frame, item, produced);
        }
        if (SUCCEEDED(hr)) {
          if (produced) output.Push(std::move(item));
          return 0;
        }
        if (hr == DXGI_ERROR_DEVICE_REMOVED || hr == DXGI_ERROR_DEVICE_RESET) {
          LOG_WARN("Native D3D11VA HEVC device lost (0x{:08x}); resetting",
                   static_cast<uint32_t>(hr));
          impl_->Reset();
          return -1;
        }
        if (hr == E_NOINTERFACE || (!was_synced && HasKeySlice(*frame, true))) {
          LOG_WARN("Native D3D11VA HEVC unsupported for stream (0x{:08x}); "
                   "falling back to WMF HEVC MFT",
                   static_cast<uint32_t>(hr));
          return impl_->FallbackNativeHevcToWmf(*frame, output);
        }
        LOG_WARN("Native D3D11VA HEVC decoding failed (0x{:08x})",
                 static_cast<uint32_t>(hr));
        return -1;
      }
      const HRESULT hr = impl_->DecodeHardware(*frame, output);
      if (SUCCEEDED(hr)) return 0;
      if (impl_->hevc_) {
        LOG_WARN("D3D11VA HEVC decoding failed (0x{:08x})",
                 static_cast<uint32_t>(hr));
        impl_->Reset();
        return -1;
      }
      LOG_WARN("D3D11VA decoding failed (0x{:08x}); using OpenH264",
               static_cast<uint32_t>(hr));
      if (impl_->StartFallback() != 0) return -1;
      // A fresh decoder cannot recover reference frames. Request a key frame
      // through the existing negative Decode() result when switching on a P
      // frame.
      if (!HasKeySlice(*frame, false)) return -1;
    }
    return impl_->fallback_->Decode(
        std::move(frame), [&](const DecodedFrame* decoded) {
          FrameOutput copy;
          copy.frame = *decoded;
          copy.native = NativeVideoFrameRef(decoded->NativeFrame());
          output.Push(std::move(copy));
        });
  });
  if (output.has_first) {
    output.first.frame.SetNativeFrame(output.first.native.Get());
    if (callback) callback(&output.first.frame);
    for (auto& decoded : output.extra) {
      decoded.frame.SetNativeFrame(decoded.native.Get());
      if (callback) callback(&decoded.frame);
    }
  }
  return result;
}

std::string D3D11VideoDecoder::GetDecoderName() const {
  if (impl_->native_hevc_ready_.load(std::memory_order_acquire)) {
    return "D3D11VA-Native (H.265)";
  }
  return impl_->worker_.Call([&]() -> std::string {
    if (impl_->fallback_) return impl_->fallback_->GetDecoderName();
    if (impl_->using_native_hevc_) return "D3D11VA-Native (H.265)";
    return impl_->hevc_ ? "D3D11VA (H.265)" : "D3D11VA (H.264)";
  });
}

void D3D11VideoDecoder::SetPreferDirectNv12Output(bool enabled) {
  g_prefer_direct_nv12_output.store(enabled, std::memory_order_release);
}

bool D3D11VideoDecoder::PreferDirectNv12Output() {
  return g_prefer_direct_nv12_output.load(std::memory_order_acquire);
}
}  // namespace minirtc
