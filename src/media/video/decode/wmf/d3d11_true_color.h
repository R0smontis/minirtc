#pragma once

#include <d3d11.h>
#include <d3dcompiler.h>
#include <wrl/client.h>

#include <cstring>

namespace minirtc {

// The RExt decoder has a private immediate context. Its DPB is decoder-only;
// copy the visible slice to an SRV, never map the DPB or sample a future reference.
class D3D11TrueColor {
 public:
  bool Init(ID3D11Device* device, DXGI_FORMAT format, UINT width, UINT height, bool hdr10) {
    if (format != DXGI_FORMAT_AYUV && format != DXGI_FORMAT_Y410) return false;
    D3D11_TEXTURE2D_DESC desc{};
    desc.Width = width;
    desc.Height = height;
    desc.MipLevels = desc.ArraySize = desc.SampleDesc.Count = 1;
    desc.Format = format;
    desc.BindFlags = D3D11_BIND_SHADER_RESOURCE;
    if (FAILED(device->CreateTexture2D(&desc, nullptr, input_.ReleaseAndGetAddressOf()))) return false;
    D3D11_SHADER_RESOURCE_VIEW_DESC view{};
    view.Format = format == DXGI_FORMAT_AYUV ? DXGI_FORMAT_R8G8B8A8_UNORM
                                             : DXGI_FORMAT_R10G10B10A2_UNORM;
    view.ViewDimension = D3D11_SRV_DIMENSION_TEXTURE2D;
    view.Texture2D.MipLevels = 1;
    if (FAILED(device->CreateShaderResourceView(input_.Get(), &view, srv_.ReleaseAndGetAddressOf())))
      return false;
    // A missing system compiler or unsupported video-format SRV selects the
    // existing planar path, not a decoder failure or a forced key frame.
    static const auto compile = [] {
      HMODULE module = LoadLibraryExW(L"d3dcompiler_47.dll", nullptr, LOAD_LIBRARY_SEARCH_SYSTEM32);
      auto proc = module ? GetProcAddress(module, "D3DCompile") : nullptr;
      decltype(&D3DCompile) fn = nullptr;
      std::memcpy(&fn, &proc, sizeof(fn));
      return fn;
    }();
    if (!compile) return false;
    static constexpr char source[] = R"hlsl(
      float4 vs(uint id : SV_VertexID) : SV_Position {
        return float4(float2((id << 1) & 2, id & 2) * float2(2, -2) + float2(-1, 1), 0, 1);
      }
      Texture2D<float4> source444 : register(t0);
      cbuffer Range : register(b0) { int limited; };
      #if HDR10
      float4 ps(float4 pos : SV_Position, out float4 pq : SV_Target1) : SV_Target0 {
      #else
      float4 ps(float4 pos : SV_Position) : SV_Target {
      #endif
        float3 p = source444.Load(int3(int2(pos.xy), 0)).rgb;
        // AYUV is V,U,Y,A in byte order; Y410 is U:10,Y:10,V:10,A:2.
        #if TEN_BIT
          int3 yuv = int3(round(p.grb * 1023.0));
          const int shift = 2;
        #else
          int3 yuv = int3(round(p.bgr * 255.0));
          const int shift = 0;
        #endif
        #if HDR10
        float luma = (yuv.x - (limited ? 64 : 0)) / (limited ? 876.0 : 1023.0);
        float2 uv = (float2(yuv.yz) - 512.0) / (limited ? 896.0 : 1023.0);
        float3 code = saturate(luma + float3(1.4746 * uv.y,
            -0.164553 * uv.x - 0.571353 * uv.y, 1.8814 * uv.x));
        pq = float4(code, 1.0);
        // Keep a tone-mapped Flutter surface for menus, thumbnails and SDR outputs.
        float3 p1 = pow(code, 1.0 / 78.84375);
        float3 nits = 10000.0 * pow(max(p1 - 0.8359375, 0.0) /
            (18.8515625 - 18.6875 * p1), 1.0 / 0.1593017578125);
        float3 srgb = max(mul(float3x3(1.66049,-0.58764,-0.07285,
            -0.12455,1.13290,-0.00835, -0.01815,-0.10058,1.11873), nits), 0.0);
        float peak = max(srgb.x, max(srgb.y, srgb.z));
        return float4(pow(saturate(srgb / (203.0 + max(0.0, peak - 152.0))), 1.0 / 2.2), 1.0);
        #else
        int y = (yuv.x - (limited ? 16 << shift : 0)) * (limited ? 19077 : 16384) + (8192 << shift);
        int u = yuv.y - (128 << shift), v = yuv.z - (128 << shift);
        int3 rgb = int3(y + (limited ? 29372 : 25802) * v,
                        y - (limited ? 3494 : 3069) * u - (limited ? 8731 : 7670) * v,
                        y + (limited ? 34610 : 30402) * u);
        return float4(float3(rgb >> (14 + shift)) / 255.0, 1);
        #endif
      }
    )hlsl";
    const D3D_SHADER_MACRO defines[] = {{"TEN_BIT", format == DXGI_FORMAT_Y410 ? "1" : "0"},
                                        {"HDR10", hdr10 ? "1" : "0"},
                                        {nullptr, nullptr}};
    Microsoft::WRL::ComPtr<ID3DBlob> code;
    if (FAILED(compile(source, sizeof(source) - 1, nullptr, defines, nullptr, "vs", "vs_4_0",
                       0, 0, &code, nullptr)) ||
        FAILED(device->CreateVertexShader(code->GetBufferPointer(), code->GetBufferSize(),
                                          nullptr, vs_.ReleaseAndGetAddressOf())) ||
        FAILED(compile(source, sizeof(source) - 1, nullptr, defines, nullptr, "ps", "ps_4_0",
                       0, 0, code.ReleaseAndGetAddressOf(), nullptr)) ||
        FAILED(device->CreatePixelShader(code->GetBufferPointer(), code->GetBufferSize(),
                                         nullptr, ps_.ReleaseAndGetAddressOf()))) return false;
    for (UINT i = 0; i < 2; ++i) {
      const UINT values[4] = {i, 0, 0, 0};
      D3D11_BUFFER_DESC cb{};
      cb.ByteWidth = sizeof(values);
      cb.Usage = D3D11_USAGE_IMMUTABLE;
      cb.BindFlags = D3D11_BIND_CONSTANT_BUFFER;
      const D3D11_SUBRESOURCE_DATA data{values, 0, 0};
      if (FAILED(device->CreateBuffer(&cb, &data, ranges_[i].ReleaseAndGetAddressOf()))) return false;
    }
    width_ = width;
    height_ = height;
    return true;
  }

  void Draw(ID3D11DeviceContext* ctx, ID3D11Texture2D* dpb, UINT slice, UINT x, UINT y,
            bool full_range, ID3D11RenderTargetView* target, ID3D11RenderTargetView* pq) const {
    const D3D11_BOX crop{x, y, 0, x + width_, y + height_, 1};
    ctx->CopySubresourceRegion(input_.Get(), 0, 0, 0, 0, dpb, slice, &crop);
    const D3D11_VIEWPORT viewport{0, 0, static_cast<float>(width_), static_cast<float>(height_), 0, 1};
    ctx->RSSetViewports(1, &viewport);
    ctx->IASetPrimitiveTopology(D3D11_PRIMITIVE_TOPOLOGY_TRIANGLELIST);
    ctx->VSSetShader(vs_.Get(), nullptr, 0);
    ctx->PSSetShader(ps_.Get(), nullptr, 0);
    ctx->PSSetShaderResources(0, 1, srv_.GetAddressOf());
    ctx->PSSetConstantBuffers(0, 1, ranges_[full_range ? 0 : 1].GetAddressOf());
    ID3D11RenderTargetView* targets[] = {target, pq};
    ctx->OMSetRenderTargets(pq ? 2 : 1, targets, nullptr);
    ctx->Draw(3, 0);
    ctx->OMSetRenderTargets(0, nullptr, nullptr);
    ID3D11ShaderResourceView* empty = nullptr;
    ctx->PSSetShaderResources(0, 1, &empty);
  }

 private:
  UINT width_ = 0;
  UINT height_ = 0;
  Microsoft::WRL::ComPtr<ID3D11Texture2D> input_;
  Microsoft::WRL::ComPtr<ID3D11ShaderResourceView> srv_;
  Microsoft::WRL::ComPtr<ID3D11VertexShader> vs_;
  Microsoft::WRL::ComPtr<ID3D11PixelShader> ps_;
  Microsoft::WRL::ComPtr<ID3D11Buffer> ranges_[2];
};
}  // namespace minirtc
