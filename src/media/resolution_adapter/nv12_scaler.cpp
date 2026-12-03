#include "nv12_scaler.h"

#include "libyuv/scale.h"

namespace minirtc {

int ScaleNv12ViaI420(const uint8_t* src_y, int src_stride_y,
                     const uint8_t* src_uv, int src_stride_uv, int src_width,
                     int src_height, uint8_t* dst_y, int dst_stride_y,
                     uint8_t* dst_uv, int dst_stride_uv, int dst_width,
                     int dst_height, libyuv::FilterMode filtering,
                     std::vector<uint8_t>* scratch_buffer) {
  if (!src_y || !src_uv || !dst_y || !dst_uv || !scratch_buffer ||
      src_width <= 0 || src_height <= 0 || dst_width <= 0 || dst_height <= 0 ||
      (src_width & 1) != 0 || (src_height & 1) != 0 || (dst_width & 1) != 0 ||
      (dst_height & 1) != 0) {
    return -1;
  }
  (void)scratch_buffer;
  return libyuv::NV12Scale(src_y, src_stride_y, src_uv, src_stride_uv,
                           src_width, src_height, dst_y, dst_stride_y, dst_uv,
                           dst_stride_uv, dst_width, dst_height, filtering);
}

}  // namespace minirtc
