/*
 * Copyright (C) 2026 Open Source Robotics Foundation
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 *
 */
#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>
#include <utility>
#if defined(__aarch64__)
  #include <arm_neon.h>
#endif

#include <gz/common/Console.hh>
#include <gz/common/Image.hh>
#include <gz/math/Vector4.hh>

#include "gz/rendering/PixelBuffer.hh"
#include "gz/rendering/Utils.hh"
#include "gz/rendering/remote/RemoteRenderEngine.hh"
#include "gz/rendering/remote/RemoteRenderPass.hh"
#include "gz/rendering/remote/RemoteScene.hh"
#include "gz/rendering/remote/RemoteSensor.hh"

using namespace gz;
using namespace rendering;

namespace
{
  remote::Pose3d ToWirePose(const math::Pose3d &_p)
  {
    remote::Pose3d out;
    out.px = _p.Pos().X();
    out.py = _p.Pos().Y();
    out.pz = _p.Pos().Z();
    out.qx = _p.Rot().X();
    out.qy = _p.Rot().Y();
    out.qz = _p.Rot().Z();
    out.qw = _p.Rot().W();
    return out;
  }

  float PackRgbaToFloat(uint8_t _r, uint8_t _g, uint8_t _b, uint8_t _a)
  {
    uint32_t u = (static_cast<uint32_t>(_r) << 24) |
                 (static_cast<uint32_t>(_g) << 16) |
                 (static_cast<uint32_t>(_b) << 8) |
                 static_cast<uint32_t>(_a);
    float f = 0.0f;
    std::memcpy(&f, &u, sizeof(f));
    return f;
  }

  PixelFormat ResolveExternalPixelFormat(const remote::SensorBufferView &_view)
  {
    if (_view.pixel_format != 0)
      return static_cast<PixelFormat>(_view.pixel_format);
    const uint64_t px =
        static_cast<uint64_t>(_view.width) * static_cast<uint64_t>(_view.height);
    if (px > 0 && _view.byte_length >= px * 4u)
      return PF_R8G8B8A8;
    return PF_R8G8B8;
  }

  /// \brief Copy pixels straight from a pinned external buffer view into
  /// gz::rendering::Image, supporting tight contiguous memcpy, strided rows,
  /// and common RGB8/RGBA8/BGR8/L8 conversions.
  void CopyExternalPixelsToImage(
      const remote::SensorBufferView &_view, Image &_image)
  {
    const unsigned int dstW = _image.Width();
    const unsigned int dstH = _image.Height();
    unsigned char *dst = _image.Data<unsigned char>();
    if (!dst || dstW == 0 || dstH == 0)
      return;

    if (!_view.data || _view.byte_length == 0 ||
        _view.width != dstW || _view.height != dstH)
    {
      std::memset(dst, 0, _image.MemorySize());
      return;
    }

    const PixelFormat srcFmt = ResolveExternalPixelFormat(_view);
    const PixelFormat dstFmt = _image.Format();
    const unsigned int srcBpp = PixelUtil::BytesPerPixel(srcFmt);
    const unsigned int dstBpp = PixelUtil::BytesPerPixel(dstFmt);
    const uint32_t tightSrcRow = dstW * srcBpp;
    const uint32_t srcStride =
        (_view.stride_bytes >= tightSrcRow) ? _view.stride_bytes : tightSrcRow;
    const uint32_t dstStride = dstW * dstBpp;

    if (static_cast<uint64_t>(srcStride) * dstH > _view.byte_length)
    {
      std::memset(dst, 0, _image.MemorySize());
      return;
    }

    if (srcFmt == dstFmt)
    {
      if (srcStride == dstStride)
      {
        const size_t n = std::min<size_t>(
            static_cast<size_t>(_view.byte_length), _image.MemorySize());
        std::memcpy(dst, _view.data, n);
      }
      else
      {
        for (unsigned int y = 0; y < dstH; ++y)
        {
          std::memcpy(
              dst + static_cast<size_t>(y) * dstStride,
              _view.data + static_cast<size_t>(y) * srcStride,
              dstStride);
        }
      }
      return;
    }

    if (srcFmt == PF_R8G8B8A8 && dstFmt == PF_R8G8B8)
    {
      for (unsigned int y = 0; y < dstH; ++y)
      {
        const uint8_t *s = _view.data + static_cast<size_t>(y) * srcStride;
        uint8_t *d = dst + static_cast<size_t>(y) * dstStride;
        unsigned int x = 0;
#if defined(__aarch64__)
        for (; x + 16u <= dstW; x += 16u)
        {
          const uint8x16x4_t rgba = vld4q_u8(s);
          const uint8x16x3_t rgb = {{rgba.val[0], rgba.val[1], rgba.val[2]}};
          vst3q_u8(d, rgb);
          s += 64;
          d += 48;
        }
#endif
        for (; x < dstW; ++x)
        {
          d[0] = s[0];
          d[1] = s[1];
          d[2] = s[2];
          s += 4;
          d += 3;
        }
      }
      return;
    }

    if (srcFmt == PF_R8G8B8A8 && dstFmt == PF_B8G8R8)
    {
      for (unsigned int y = 0; y < dstH; ++y)
      {
        const uint8_t *s = _view.data + static_cast<size_t>(y) * srcStride;
        uint8_t *d = dst + static_cast<size_t>(y) * dstStride;
        unsigned int x = 0;
#if defined(__aarch64__)
        for (; x + 16u <= dstW; x += 16u)
        {
          const uint8x16x4_t rgba = vld4q_u8(s);
          const uint8x16x3_t bgr = {{rgba.val[2], rgba.val[1], rgba.val[0]}};
          vst3q_u8(d, bgr);
          s += 64;
          d += 48;
        }
#endif
        for (; x < dstW; ++x)
        {
          d[0] = s[2];
          d[1] = s[1];
          d[2] = s[0];
          s += 4;
          d += 3;
        }
      }
      return;
    }

    if (srcFmt == PF_R8G8B8A8 && dstFmt == PF_L8)
    {
#if defined(__aarch64__)
      const uint8x8_t c77 = vdup_n_u8(77u);
      const uint8x8_t c150 = vdup_n_u8(150u);
      const uint8x8_t c29 = vdup_n_u8(29u);
#endif
      for (unsigned int y = 0; y < dstH; ++y)
      {
        const uint8_t *s = _view.data + static_cast<size_t>(y) * srcStride;
        uint8_t *d = dst + static_cast<size_t>(y) * dstStride;
        unsigned int x = 0;
#if defined(__aarch64__)
        for (; x + 16u <= dstW; x += 16u)
        {
          const uint8x16x4_t rgba = vld4q_u8(s);
          uint16x8_t lo = vmull_u8(vget_low_u8(rgba.val[0]), c77);
          lo = vmlal_u8(lo, vget_low_u8(rgba.val[1]), c150);
          lo = vmlal_u8(lo, vget_low_u8(rgba.val[2]), c29);
          uint16x8_t hi = vmull_u8(vget_high_u8(rgba.val[0]), c77);
          hi = vmlal_u8(hi, vget_high_u8(rgba.val[1]), c150);
          hi = vmlal_u8(hi, vget_high_u8(rgba.val[2]), c29);
          vst1q_u8(d + x, vcombine_u8(vshrn_n_u16(lo, 8), vshrn_n_u16(hi, 8)));
          s += 64;
        }
#endif
        for (; x < dstW; ++x)
        {
          d[x] = static_cast<uint8_t>(
              (77u * s[0] + 150u * s[1] + 29u * s[2]) >> 8);
          s += 4;
        }
      }
      return;
    }

    if (srcFmt == PF_R8G8B8 && dstFmt == PF_R8G8B8A8)
    {
#if defined(__aarch64__)
      const uint8x16_t alpha255 = vdupq_n_u8(255u);
#endif
      for (unsigned int y = 0; y < dstH; ++y)
      {
        const uint8_t *s = _view.data + static_cast<size_t>(y) * srcStride;
        uint8_t *d = dst + static_cast<size_t>(y) * dstStride;
        unsigned int x = 0;
#if defined(__aarch64__)
        for (; x + 16u <= dstW; x += 16u)
        {
          const uint8x16x3_t rgb = vld3q_u8(s);
          const uint8x16x4_t rgba = {
              {rgb.val[0], rgb.val[1], rgb.val[2], alpha255}};
          vst4q_u8(d, rgba);
          s += 48;
          d += 64;
        }
#endif
        for (; x < dstW; ++x)
        {
          d[0] = s[0];
          d[1] = s[1];
          d[2] = s[2];
          d[3] = 255u;
          s += 3;
          d += 4;
        }
      }
      return;
    }

    if (srcFmt == PF_R8G8B8 && dstFmt == PF_B8G8R8)
    {
      for (unsigned int y = 0; y < dstH; ++y)
      {
        const uint8_t *s = _view.data + static_cast<size_t>(y) * srcStride;
        uint8_t *d = dst + static_cast<size_t>(y) * dstStride;
        unsigned int x = 0;
#if defined(__aarch64__)
        for (; x + 16u <= dstW; x += 16u)
        {
          const uint8x16x3_t rgb = vld3q_u8(s);
          const uint8x16x3_t bgr = {{rgb.val[2], rgb.val[1], rgb.val[0]}};
          vst3q_u8(d, bgr);
          s += 48;
          d += 48;
        }
#endif
        for (; x < dstW; ++x)
        {
          d[0] = s[2];
          d[1] = s[1];
          d[2] = s[0];
          s += 3;
          d += 3;
        }
      }
      return;
    }

    if (srcFmt == PF_R8G8B8 && dstFmt == PF_L8)
    {
#if defined(__aarch64__)
      const uint8x8_t c77 = vdup_n_u8(77u);
      const uint8x8_t c150 = vdup_n_u8(150u);
      const uint8x8_t c29 = vdup_n_u8(29u);
#endif
      for (unsigned int y = 0; y < dstH; ++y)
      {
        const uint8_t *s = _view.data + static_cast<size_t>(y) * srcStride;
        uint8_t *d = dst + static_cast<size_t>(y) * dstStride;
        unsigned int x = 0;
#if defined(__aarch64__)
        for (; x + 16u <= dstW; x += 16u)
        {
          const uint8x16x3_t rgb = vld3q_u8(s);
          uint16x8_t lo = vmull_u8(vget_low_u8(rgb.val[0]), c77);
          lo = vmlal_u8(lo, vget_low_u8(rgb.val[1]), c150);
          lo = vmlal_u8(lo, vget_low_u8(rgb.val[2]), c29);
          uint16x8_t hi = vmull_u8(vget_high_u8(rgb.val[0]), c77);
          hi = vmlal_u8(hi, vget_high_u8(rgb.val[1]), c150);
          hi = vmlal_u8(hi, vget_high_u8(rgb.val[2]), c29);
          vst1q_u8(d + x, vcombine_u8(vshrn_n_u16(lo, 8), vshrn_n_u16(hi, 8)));
          s += 48;
        }
#endif
        for (; x < dstW; ++x)
        {
          d[x] = static_cast<uint8_t>(
              (77u * s[0] + 150u * s[1] + 29u * s[2]) >> 8);
          s += 3;
        }
      }
      return;
    }

    if ((srcFmt == PF_R8G8B8 || srcFmt == PF_R8G8B8A8) && dstFmt == PF_L16)
    {
      const unsigned int ch = (srcFmt == PF_R8G8B8A8) ? 4u : 3u;
      for (unsigned int y = 0; y < dstH; ++y)
      {
        const uint8_t *s = _view.data + static_cast<size_t>(y) * srcStride;
        auto *d = reinterpret_cast<uint16_t *>(
            dst + static_cast<size_t>(y) * dstStride);
        for (unsigned int x = 0; x < dstW; ++x)
        {
          const uint32_t lum8 =
              (77u * s[0] + 150u * s[1] + 29u * s[2]) >> 8;
          d[x] = static_cast<uint16_t>(lum8 * 257u);
          s += ch;
        }
      }
      return;
    }

    if ((srcFmt == PF_R8G8B8 || srcFmt == PF_R8G8B8A8) &&
        dstFmt == PF_FLOAT32_R)
    {
      const unsigned int ch = (srcFmt == PF_R8G8B8A8) ? 4u : 3u;
      constexpr float kInv255 = 1.0f / 255.0f;
      for (unsigned int y = 0; y < dstH; ++y)
      {
        const uint8_t *s = _view.data + static_cast<size_t>(y) * srcStride;
        auto *d = reinterpret_cast<float *>(
            dst + static_cast<size_t>(y) * dstStride);
        for (unsigned int x = 0; x < dstW; ++x)
        {
          d[x] = (0.299f * s[0] + 0.587f * s[1] + 0.114f * s[2]) * kInv255;
          s += ch;
        }
      }
      return;
    }

    if ((srcFmt == PF_R8G8B8 || srcFmt == PF_R8G8B8A8) &&
        (dstFmt == PF_BAYER_RGGB8 || dstFmt == PF_BAYER_BGGR8 ||
         dstFmt == PF_BAYER_GBRG8 || dstFmt == PF_BAYER_GRBG8))
    {
      const unsigned int ch = (srcFmt == PF_R8G8B8A8) ? 4u : 3u;
      std::array<std::array<unsigned int, 2>, 2> tile{};
      switch (dstFmt)
      {
        case PF_BAYER_RGGB8: tile = {{{0, 1}, {1, 2}}}; break;
        case PF_BAYER_BGGR8: tile = {{{2, 1}, {1, 0}}}; break;
        case PF_BAYER_GBRG8: tile = {{{1, 2}, {0, 1}}}; break;
        case PF_BAYER_GRBG8: tile = {{{1, 0}, {2, 1}}}; break;
        default: break;
      }
      for (unsigned int y = 0; y < dstH; ++y)
      {
        const uint8_t *s = _view.data + static_cast<size_t>(y) * srcStride;
        uint8_t *d = dst + static_cast<size_t>(y) * dstStride;
        const auto &rowTile = tile[y & 1u];
        for (unsigned int x = 0; x < dstW; ++x)
        {
          d[x] = s[static_cast<size_t>(x) * ch + rowTile[x & 1u]];
        }
      }
      return;
    }

    const size_t n = std::min<size_t>(
        static_cast<size_t>(_view.byte_length), _image.MemorySize());
    std::memcpy(dst, _view.data, n);
  }

  void UpsertProperty(
      std::vector<remote::PropertyKV> &_props, remote::PropertyKV _kv)
  {
    for (auto &existing : _props)
    {
      if (existing.key == _kv.key)
      {
        existing = std::move(_kv);
        return;
      }
    }
    _props.push_back(std::move(_kv));
  }

  void AppendCameraCommonProps(
      const Camera *_cam,
      const Scene *_scene,
      bool _hasCustomProj,
      const math::Matrix4d &_customProj,
      remote::SensorUpsert &_out)
  {
    if (!_cam)
      return;
    UpsertProperty(_out.properties, remote::PropertyKV::Int64(
        remote::props::kAntiAliasing,
        static_cast<int64_t>(_cam->AntiAliasing())));
    UpsertProperty(_out.properties, remote::PropertyKV::Double(
        remote::props::kAspectRatio, _cam->AspectRatio()));
    if (_scene)
    {
      const math::Color bg = _scene->BackgroundColor();
      UpsertProperty(_out.properties, remote::PropertyKV::Vec4(
          remote::props::kBackgroundColor, bg.R(), bg.G(), bg.B(), bg.A()));
    }
    if (_hasCustomProj)
    {
      std::vector<uint8_t> bytes(16u * sizeof(float), 0u);
      float *dst = reinterpret_cast<float *>(bytes.data());
      for (size_t r = 0; r < 4u; ++r)
      {
        for (size_t c = 0; c < 4u; ++c)
        {
          dst[r * 4u + c] = static_cast<float>(_customProj(r, c));
        }
      }
      UpsertProperty(_out.properties, remote::PropertyKV::Bytes(
          remote::props::kProjectionMatrix, std::move(bytes)));
    }
  }

  bool HasActiveColorRenderPass(const RenderTargetPtr &_rt)
  {
    if (!_rt)
      return false;
    const unsigned int count = _rt->RenderPassCount();
    for (unsigned int i = 0; i < count; ++i)
    {
      auto rp = std::dynamic_pointer_cast<RemoteRenderPass>(
          _rt->RenderPassByIndex(i));
      if (rp && rp->IsEnabled() && rp->ModifiesColor())
        return true;
    }
    return false;
  }

  bool HasActiveDepthRenderPass(const RenderTargetPtr &_rt)
  {
    if (!_rt)
      return false;
    const unsigned int count = _rt->RenderPassCount();
    for (unsigned int i = 0; i < count; ++i)
    {
      auto rp = std::dynamic_pointer_cast<RemoteRenderPass>(
          _rt->RenderPassByIndex(i));
      if (rp && rp->IsEnabled() && rp->ModifiesDepth())
        return true;
    }
    return false;
  }

  bool HasActiveThermalRenderPass(const RenderTargetPtr &_rt)
  {
    if (!_rt)
      return false;
    const unsigned int count = _rt->RenderPassCount();
    for (unsigned int i = 0; i < count; ++i)
    {
      auto rp = std::dynamic_pointer_cast<RemoteRenderPass>(
          _rt->RenderPassByIndex(i));
      if (rp && rp->IsEnabled() && rp->ModifiesThermal())
        return true;
    }
    return false;
  }

  void ApplyColorRenderPasses(
      const CameraPtr &_cam,
      const RenderTargetPtr &_rt,
      uint8_t *_pixels,
      unsigned int _width,
      unsigned int _height,
      PixelFormat _format)
  {
    if (!_rt || !_pixels || _width == 0u || _height == 0u)
      return;
    const unsigned int count = _rt->RenderPassCount();
    for (unsigned int i = 0; i < count; ++i)
    {
      auto rp = std::dynamic_pointer_cast<RemoteRenderPass>(
          _rt->RenderPassByIndex(i));
      if (rp && rp->IsEnabled() && rp->ModifiesColor())
        rp->ApplyToColorImage(_cam, _pixels, _width, _height, _format);
    }
  }

  void ApplyDepthRenderPasses(
      const CameraPtr &_cam,
      const RenderTargetPtr &_rt,
      float *_depth,
      unsigned int _width,
      unsigned int _height)
  {
    if (!_rt || !_depth || _width == 0u || _height == 0u)
      return;
    const unsigned int count = _rt->RenderPassCount();
    for (unsigned int i = 0; i < count; ++i)
    {
      auto rp = std::dynamic_pointer_cast<RemoteRenderPass>(
          _rt->RenderPassByIndex(i));
      if (rp && rp->IsEnabled() && rp->ModifiesDepth())
        rp->ApplyToDepthImage(_cam, _depth, _width, _height);
    }
  }

  void ApplyThermalRenderPasses(
      const CameraPtr &_cam,
      const RenderTargetPtr &_rt,
      uint16_t *_thermal,
      unsigned int _width,
      unsigned int _height,
      PixelFormat _format)
  {
    if (!_rt || !_thermal || _width == 0u || _height == 0u)
      return;
    const unsigned int count = _rt->RenderPassCount();
    for (unsigned int i = 0; i < count; ++i)
    {
      auto rp = std::dynamic_pointer_cast<RemoteRenderPass>(
          _rt->RenderPassByIndex(i));
      if (rp && rp->IsEnabled() && rp->ModifiesThermal())
        rp->ApplyToThermalImage(_cam, _thermal, _width, _height, _format);
    }
  }

  bool MaterializeExternalColorToTexture(
      const remote::SensorBufferView &_view,
      const RemoteRenderTexturePtr &_tex)
  {
    if (!_tex || !_view.data || _view.width == 0u || _view.height == 0u)
      return false;
    const PixelFormat srcFmt = ResolveExternalPixelFormat(_view);
    const unsigned int bpp = PixelUtil::BytesPerPixel(srcFmt);
    if (bpp == 0u)
      return false;
    const uint32_t tightRow = _view.width * bpp;
    const uint32_t srcStride =
        (_view.stride_bytes >= tightRow) ? _view.stride_bytes : tightRow;
    if (static_cast<uint64_t>(srcStride) * _view.height > _view.byte_length)
      return false;

    std::vector<uint8_t> tight(
        static_cast<size_t>(tightRow) * _view.height);
    if (srcStride == tightRow)
    {
      std::memcpy(tight.data(), _view.data, tight.size());
    }
    else
    {
      for (uint32_t y = 0; y < _view.height; ++y)
      {
        std::memcpy(
            tight.data() + static_cast<size_t>(y) * tightRow,
            _view.data + static_cast<size_t>(y) * srcStride,
            tightRow);
      }
    }
    _tex->SwapPixelData(tight, _view.width, _view.height, srcFmt);
    return true;
  }

  void EncodeLabelMapFromSemanticIds(
      const uint32_t *_ids,
      size_t _count,
      SegmentationType _type,
      int _bgLabel,
      uint8_t *_dst)
  {
    if (!_ids || !_dst)
      return;
    const uint8_t bg =
        static_cast<uint8_t>(std::clamp(_bgLabel, 0, 255));
    if (_type == SegmentationType::ST_SEMANTIC)
    {
      for (size_t i = 0; i < _count; ++i)
      {
        const uint8_t lbl = static_cast<uint8_t>(_ids[i] & 0xFFu);
        _dst[i * 3u + 0u] = lbl;
        _dst[i * 3u + 1u] = lbl;
        _dst[i * 3u + 2u] = lbl;
      }
    }
    else
    {
      for (size_t i = 0; i < _count; ++i)
      {
        const uint32_t id = _ids[i];
        const uint16_t inst = static_cast<uint16_t>(id & 0xFFFFu);
        const uint8_t lbl = static_cast<uint8_t>((id >> 16) & 0xFFu);
        if (inst == 0u)
        {
          _dst[i * 3u + 0u] = bg;
          _dst[i * 3u + 1u] = bg;
          _dst[i * 3u + 2u] = bg;
        }
        else
        {
          _dst[i * 3u + 0u] = static_cast<uint8_t>(inst & 0xFFu);
          _dst[i * 3u + 1u] = static_cast<uint8_t>((inst >> 8) & 0xFFu);
          _dst[i * 3u + 2u] = lbl;
        }
      }
    }
  }

  void SynthesizeColoredMapFromSemanticIds(
      const uint32_t *_ids,
      size_t _count,
      SegmentationType _type,
      int _bgLabel,
      const math::Color &_bgColor,
      std::vector<uint8_t> &_outRgb)
  {
    _outRgb.resize(_count * 3u);
    const uint8_t bgR = static_cast<uint8_t>(
        std::clamp(_bgColor.R(), 0.0f, 1.0f) * 255.0f + 0.5f);
    const uint8_t bgG = static_cast<uint8_t>(
        std::clamp(_bgColor.G(), 0.0f, 1.0f) * 255.0f + 0.5f);
    const uint8_t bgB = static_cast<uint8_t>(
        std::clamp(_bgColor.B(), 0.0f, 1.0f) * 255.0f + 0.5f);
    const uint32_t bgLbl = static_cast<uint32_t>(std::clamp(_bgLabel, 0, 255));
    for (size_t i = 0; i < _count; ++i)
    {
      const uint32_t id = _ids[i];
      const bool isBg = (_type == SegmentationType::ST_PANOPTIC)
          ? ((id & 0xFFFFu) == 0u)
          : ((id & 0xFFu) == bgLbl);
      if (isBg)
      {
        _outRgb[i * 3u + 0u] = bgR;
        _outRgb[i * 3u + 1u] = bgG;
        _outRgb[i * 3u + 2u] = bgB;
      }
      else
      {
        // Deterministic hash color for non-background semantic/panoptic IDs
        uint32_t h = id * 2654435761u + 0x9E3779B9u;
        h ^= (h >> 16);
        _outRgb[i * 3u + 0u] = static_cast<uint8_t>(50u + ((h) & 0xFFu) * 205u / 255u);
        _outRgb[i * 3u + 1u] = static_cast<uint8_t>(50u + ((h >> 8) & 0xFFu) * 205u / 255u);
        _outRgb[i * 3u + 2u] = static_cast<uint8_t>(50u + ((h >> 16) & 0xFFu) * 205u / 255u);
      }
    }
  }

  math::Vector4d MulMat4Vec4(
      const math::Matrix4d &_m, const math::Vector4d &_v)
  {
    return math::Vector4d(
        _m(0, 0) * _v.X() + _m(0, 1) * _v.Y() + _m(0, 2) * _v.Z() + _m(0, 3) * _v.W(),
        _m(1, 0) * _v.X() + _m(1, 1) * _v.Y() + _m(1, 2) * _v.Z() + _m(1, 3) * _v.W(),
        _m(2, 0) * _v.X() + _m(2, 1) * _v.Y() + _m(2, 2) * _v.Z() + _m(2, 3) * _v.W(),
        _m(3, 0) * _v.X() + _m(3, 1) * _v.Y() + _m(3, 2) * _v.Z() + _m(3, 3) * _v.W());
  }

  constexpr int kClipInside = 0;
  constexpr int kClipLeft   = 1;
  constexpr int kClipRight  = 2;
  constexpr int kClipBottom = 4;
  constexpr int kClipTop    = 8;

  int ClipOutCode(const math::Vector4d &_bounds, double _x, double _y)
  {
    int code = kClipInside;
    if (_x < _bounds[0])      code |= kClipLeft;
    else if (_x > _bounds[2]) code |= kClipRight;
    if (_y < _bounds[1])      code |= kClipBottom;
    else if (_y > _bounds[3]) code |= kClipTop;
    return code;
  }

  void AddClippedViewportLine(
      const math::Vector4d &_bounds,
      const math::Vector2d &_p0,
      const math::Vector2d &_p1,
      std::vector<math::Vector2d> &_lines)
  {
    const double xmin = _bounds[0];
    const double ymin = _bounds[1];
    const double xmax = _bounds[2];
    const double ymax = _bounds[3];
    double x0 = _p0.X(), y0 = _p0.Y();
    double x1 = _p1.X(), y1 = _p1.Y();
    int code0 = ClipOutCode(_bounds, x0, y0);
    int code1 = ClipOutCode(_bounds, x1, y1);
    bool accept = false;

    for (int iter = 0; iter < 16; ++iter)
    {
      if (!(code0 | code1))
      {
        accept = true;
        break;
      }
      if (code0 & code1)
        break;

      const int outer = (code1 > code0) ? code1 : code0;
      double x = 0.0;
      double y = 0.0;
      if (outer & kClipTop)
      {
        x = x0 + (x1 - x0) * (ymax - y0) / (y1 - y0);
        y = ymax;
      }
      else if (outer & kClipBottom)
      {
        x = x0 + (x1 - x0) * (ymin - y0) / (y1 - y0);
        y = ymin;
      }
      else if (outer & kClipRight)
      {
        y = y0 + (y1 - y0) * (xmax - x0) / (x1 - x0);
        x = xmax;
      }
      else if (outer & kClipLeft)
      {
        y = y0 + (y1 - y0) * (xmin - x0) / (x1 - x0);
        x = xmin;
      }
      else
      {
        break;
      }

      if (outer == code0)
      {
        x0 = x;
        y0 = y;
        code0 = ClipOutCode(_bounds, x0, y0);
      }
      else
      {
        x1 = x;
        y1 = y;
        code1 = ClipOutCode(_bounds, x1, y1);
      }
    }

    if (accept && std::isfinite(x0) && std::isfinite(y0) &&
        std::isfinite(x1) && std::isfinite(y1))
    {
      _lines.emplace_back(x0, y0);
      _lines.emplace_back(x1, y1);
    }
  }

  void DrawLineRgb(
      unsigned char *_data,
      unsigned int _width,
      unsigned int _height,
      const math::Vector2i &_p1,
      const math::Vector2i &_p2,
      const math::Color &_color)
  {
    if (!_data || _width == 0u || _height == 0u)
      return;
    const auto r = static_cast<unsigned char>(
        std::clamp(_color.R(), 0.0f, 1.0f) * 255.0f);
    const auto g = static_cast<unsigned char>(
        std::clamp(_color.G(), 0.0f, 1.0f) * 255.0f);
    const auto b = static_cast<unsigned char>(
        std::clamp(_color.B(), 0.0f, 1.0f) * 255.0f);

    auto plot = [&](int _x, int _y)
    {
      if (_x < 0 || _y < 0 ||
          _x >= static_cast<int>(_width) || _y >= static_cast<int>(_height))
        return;
      const size_t idx =
          (static_cast<size_t>(_y) * _width + static_cast<size_t>(_x)) * 3u;
      _data[idx + 0u] = r;
      _data[idx + 1u] = g;
      _data[idx + 2u] = b;
    };

    int x0, y0, x1, y1;
    if (std::abs(_p2.Y() - _p1.Y()) < std::abs(_p2.X() - _p1.X()))
    {
      if (_p1.X() < _p2.X())
      {
        x0 = _p1.X(); y0 = _p1.Y(); x1 = _p2.X(); y1 = _p2.Y();
      }
      else
      {
        x0 = _p2.X(); y0 = _p2.Y(); x1 = _p1.X(); y1 = _p1.Y();
      }
      int dx = x1 - x0;
      int dy = y1 - y0;
      int yi = 1;
      if (dy < 0) { yi = -1; dy = -dy; }
      int D = 2 * dy - dx;
      int y = y0;
      for (int x = x0; x <= x1; ++x)
      {
        plot(x, y);
        if (D > 0) { y += yi; D += 2 * (dy - dx); }
        else       { D += 2 * dy; }
      }
    }
    else
    {
      if (_p1.Y() < _p2.Y())
      {
        x0 = _p1.X(); y0 = _p1.Y(); x1 = _p2.X(); y1 = _p2.Y();
      }
      else
      {
        x0 = _p2.X(); y0 = _p2.Y(); x1 = _p1.X(); y1 = _p1.Y();
      }
      int dx = x1 - x0;
      int dy = y1 - y0;
      int xi = 1;
      if (dx < 0) { xi = -1; dx = -dx; }
      int D = 2 * dx - dy;
      int x = x0;
      for (int y = y0; y <= y1; ++y)
      {
        plot(x, y);
        if (D > 0) { x += xi; D += 2 * (dx - dy); }
        else       { D += 2 * dx; }
      }
    }
  }
}  // namespace

//////////////////////////////////////////////////
// RemoteSensor
//////////////////////////////////////////////////
RemoteSensor::RemoteSensor() = default;
RemoteSensor::~RemoteSensor()
{
  this->ReleaseExternalBuffers();
}

void RemoteSensor::SetVisibilityMask(uint32_t _mask)
{
  BaseSensor<RemoteNode>::SetVisibilityMask(_mask);
  this->MarkSensorDirty();
}

void RemoteSensor::Destroy()
{
  this->ReleaseExternalBuffers();
  if (this->scene)
    this->scene->MarkSensorDestroyed(static_cast<uint64_t>(this->id));
  BaseSensor<RemoteNode>::Destroy();
}

bool RemoteSensor::HasExternalBuffer(remote::SensorPlane _plane) const
{
  const size_t idx = static_cast<size_t>(_plane);
  if (idx >= this->activeExtLeases.size())
    return false;
  std::lock_guard<std::mutex> lk(this->extBufMtx);
  return this->activeExtLeases[idx].Valid();
}

bool RemoteSensor::LatestExternalBuffer(
    remote::SensorPlane _plane,
    remote::RemoteSensorBufferLease &_outLease) const
{
  _outLease.Release();
  const size_t idx = static_cast<size_t>(_plane);
  if (idx >= this->activeExtLeases.size())
    return false;

  std::shared_ptr<remote::SensorBufferPoolReader> reader;
  remote::ExternalBufferDescriptor desc;
  {
    std::lock_guard<std::mutex> lk(this->extBufMtx);
    if (!this->activeExtLeases[idx].Valid() || !this->activeExtReaders[idx])
      return false;
    reader = this->activeExtReaders[idx];
    desc = this->activeExtLeases[idx].Descriptor();
  }

  remote::SensorBufferView view;
  if (!reader->AcquireSlot(desc, view))
    return false;
  _outLease = remote::RemoteSensorBufferLease(std::move(reader), view);
  return true;
}

void RemoteSensor::ReleaseExternalBuffers()
{
  std::lock_guard<std::mutex> lk(this->extBufMtx);
  for (size_t i = 0; i < this->activeExtLeases.size(); ++i)
  {
    this->activeExtLeases[i].Release();
    this->activeExtReaders[i].reset();
  }
}

bool RemoteSensor::AcquireExternalPlane(
    remote::SensorPlane _plane,
    const remote::ExternalBufferDescriptor &_desc)
{
  const size_t idx = static_cast<size_t>(_plane);
  if (idx >= this->activeExtLeases.size())
    return false;

  if (!_desc.IsExternal())
  {
    this->ClearExternalPlane(_plane);
    return false;
  }

  const uint32_t workerIdx =
      this->assignedWorkerIndex.load(std::memory_order_acquire);
  auto reader = this->poolCache.GetOrOpen(_desc, workerIdx);
  if (!reader)
  {
    this->ClearExternalPlane(_plane);
    return false;
  }

  remote::SensorBufferView view;
  if (!reader->AcquireSlot(_desc, view))
  {
    this->ClearExternalPlane(_plane);
    return false;
  }

  remote::RemoteSensorBufferLease nextLease(reader, view);
  std::lock_guard<std::mutex> lk(this->extBufMtx);
  this->activeExtLeases[idx] = std::move(nextLease);
  this->activeExtReaders[idx] = std::move(reader);
  return true;
}

void RemoteSensor::ClearExternalPlane(remote::SensorPlane _plane)
{
  const size_t idx = static_cast<size_t>(_plane);
  if (idx >= this->activeExtLeases.size())
    return;
  std::lock_guard<std::mutex> lk(this->extBufMtx);
  this->activeExtLeases[idx].Release();
  this->activeExtReaders[idx].reset();
}

const uint8_t *RemoteSensor::ExternalPlaneData(
    remote::SensorPlane _plane,
    remote::SensorBufferView *_outView) const
{
  const size_t idx = static_cast<size_t>(_plane);
  if (idx >= this->activeExtLeases.size())
    return nullptr;
  std::lock_guard<std::mutex> lk(this->extBufMtx);
  if (!this->activeExtLeases[idx].Valid())
    return nullptr;
  if (_outView)
    *_outView = this->activeExtLeases[idx].View();
  return this->activeExtLeases[idx].Data();
}

void RemoteSensor::SetExtensionProperty(const remote::PropertyKV &_prop)
{
  for (auto &kv : this->extProps)
  {
    if (kv.key == _prop.key)
    {
      kv = _prop;
      this->MarkSensorDirty();
      return;
    }
  }
  this->extProps.push_back(_prop);
  this->MarkSensorDirty();
}

void RemoteSensor::MarkSensorDirty()
{
  if (this->scene && !this->mirrored)
    this->scene->MarkSensorDirty(static_cast<uint64_t>(this->id));
}

remote::SensorUpsert RemoteSensor::ToSensorUpsert() const
{
  remote::SensorUpsert out;
  out.sensor_id = static_cast<uint64_t>(this->id);
  const uint64_t rootId = (this->scene && this->scene->RootVisual())
      ? static_cast<uint64_t>(this->scene->RootVisual()->Id()) : 0ull;
  math::Pose3d wirePose;
  math::Vector3d wireScale;
  this->ComputeWireTransform(rootId, out.parent_id, wirePose, wireScale);
  out.name = this->name;
  out.local_pose = ToWirePose(wirePose);
  // Mask out GZ_VISIBILITY_GUI for non-viewport sensors so GUI-only debug
  // overlays (COM, Inertia, Joint, Collision, Frame, Light, WireBox) never
  // leak into cameras, depth/RGB-D, thermal, segmentation, or lidar sensors.
  out.visibility_mask = this->IsRemoteViewportCamera()
      ? this->visibilityMask
      : (this->visibilityMask & ~GZ_VISIBILITY_GUI);
  out.properties = this->extProps;
  return out;
}

remote::SensorTriggerItem RemoteSensor::ToTriggerItem() const
{
  remote::SensorTriggerItem item;
  item.sensor_id = static_cast<uint64_t>(this->id);
  item.world_pose = ToWirePose(this->WorldPose());
  return item;
}

void RemoteSensor::ApplyBatchResult(const remote::SensorResultItem &)
{
  this->hasPendingBatchResult = true;
}

void RemoteSensor::ApplyBatchResultMutable(remote::SensorResultItem &_result)
{
  this->ApplyBatchResult(_result);
}

//////////////////////////////////////////////////
// RemoteCamera
//////////////////////////////////////////////////
RemoteCamera::RemoteCamera() = default;

RemoteCamera::~RemoteCamera()
{
  this->Destroy();
}

void RemoteCamera::Init()
{
  BaseCamera<RemoteSensor>::Init();
  auto baseRt = this->scene->CreateRenderTexture();
  this->renderTexture = std::dynamic_pointer_cast<RemoteRenderTexture>(baseRt);
  this->Reset();
  this->MarkSensorDirty();
}

RenderTargetPtr RemoteCamera::RenderTarget() const
{
  return this->renderTexture;
}

void RemoteCamera::SetImageWidth(const unsigned int _width)
{
  const unsigned int prev = this->ImageWidth();
  BaseCamera<RemoteSensor>::SetImageWidth(_width);
  if (prev != _width)
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    this->viewportResizeDirty = true;
  }
  this->MarkSensorDirty();
}

void RemoteCamera::SetImageHeight(const unsigned int _height)
{
  const unsigned int prev = this->ImageHeight();
  BaseCamera<RemoteSensor>::SetImageHeight(_height);
  if (prev != _height)
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    this->viewportResizeDirty = true;
  }
  this->MarkSensorDirty();
}

void RemoteCamera::SetImageFormat(PixelFormat _format, bool _reinterpretable)
{
  BaseCamera<RemoteSensor>::SetImageFormat(_format, _reinterpretable);
  this->MarkSensorDirty();
}

void RemoteCamera::SetHFOV(const math::Angle &_hfov)
{
  BaseCamera<RemoteSensor>::SetHFOV(_hfov);
  this->MarkSensorDirty();
}

void RemoteCamera::SetAspectRatio(const double _ratio)
{
  BaseCamera<RemoteSensor>::SetAspectRatio(_ratio);
  this->MarkSensorDirty();
}

void RemoteCamera::SetAntiAliasing(const unsigned int _aa)
{
  BaseCamera<RemoteSensor>::SetAntiAliasing(_aa);
  this->MarkSensorDirty();
}

void RemoteCamera::SetNearClipPlane(const double _near)
{
  BaseCamera<RemoteSensor>::SetNearClipPlane(_near);
  this->MarkSensorDirty();
}

void RemoteCamera::SetFarClipPlane(const double _far)
{
  BaseCamera<RemoteSensor>::SetFarClipPlane(_far);
  this->MarkSensorDirty();
}

void RemoteCamera::SetProjectionType(CameraProjectionType _type)
{
  BaseCamera<RemoteSensor>::SetProjectionType(_type);
  this->customProjectionMatrix = false;
  this->MarkSensorDirty();
}

void RemoteCamera::SetProjectionMatrix(const math::Matrix4d &_matrix)
{
  BaseCamera<RemoteSensor>::SetProjectionMatrix(_matrix);
  this->customProjectionMatrix = true;
  this->MarkSensorDirty();
}

math::Matrix4d RemoteCamera::ProjectionMatrix() const
{
  if (this->customProjectionMatrix)
    return this->projectionMatrix;
  return BaseCamera<RemoteSensor>::ProjectionMatrix();
}

bool RemoteCamera::SaveFrame(const std::string &_name)
{
  if (_name.empty())
    return false;
  const unsigned int w = this->ImageWidth();
  const unsigned int h = this->ImageHeight();
  if (w == 0u || h == 0u)
    return false;

  const PixelFormat camFmt = this->ImageFormat();
  PixelFormat captureFmt = camFmt;
  common::Image::PixelFormatType commonFmt = common::Image::RGB_INT8;
  switch (camFmt)
  {
    case PF_L8:
      commonFmt = common::Image::L_INT8;
      break;
    case PF_L16:
      commonFmt = common::Image::L_INT16;
      break;
    case PF_R8G8B8A8:
      commonFmt = common::Image::RGBA_INT8;
      break;
    case PF_B8G8R8:
      commonFmt = common::Image::BGR_INT8;
      break;
    case PF_R8G8B8:
      commonFmt = common::Image::RGB_INT8;
      break;
    default:
      captureFmt = PF_R8G8B8;
      commonFmt = common::Image::RGB_INT8;
      break;
  }

  Image img(w, h, captureFmt);
  this->Copy(img);
  common::Image outImg;
  outImg.SetFromData(img.Data<unsigned char>(), w, h, commonFmt);
  outImg.SavePNG(_name);
  return true;
}

void RemoteCamera::PreRender()
{
  BaseCamera<RemoteSensor>::PreRender();
  bool needResize = false;
  uint32_t w = this->ImageWidth();
  uint32_t h = this->ImageHeight();
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    if (this->viewportEnabled && w > 0 && h > 0 &&
        (this->viewportResizeDirty || this->shmName.empty() ||
         w != this->lastConfiguredWidth || h != this->lastConfiguredHeight))
    {
      needResize = true;
    }
  }
  if (needResize)
  {
    this->RequestResize(w, h);
  }
}

void RemoteCamera::Render()
{
  if (this->viewportEnabled)
  {
    // GUI viewport camera pulls asynchronously from SHM ring; do not stall on
    // a synchronous sensor RPC. Just push any pending camera/scene deltas.
    this->SyncViewportCamera();
    return;
  }
  if (!this->hasPendingBatchResult && this->scene)
  {
    this->scene->ExecuteSingleSensor(this);
  }
}

void RemoteCamera::PostRender()
{
  BaseCamera<RemoteSensor>::PostRender();
  this->hasPendingBatchResult = false;

  if (!this->viewportEnabled && !this->renderPassesApplied &&
      HasActiveColorRenderPass(this->renderTexture))
  {
    // Materialize out of external ring if needed so we never mutate shared memory.
    remote::RemoteSensorBufferLease lease;
    if (this->LatestExternalBuffer(remote::SensorPlane::Rgb, lease))
    {
      MaterializeExternalColorToTexture(lease.View(), this->renderTexture);
      lease.Release();
      this->ClearExternalPlane(remote::SensorPlane::Rgb);
    }
    if (this->renderTexture && !this->renderTexture->PixelData().empty())
    {
      auto self = std::dynamic_pointer_cast<Camera>(this->shared_from_this());
      ApplyColorRenderPasses(
          self, this->renderTexture,
          this->renderTexture->MutablePixelData().data(),
          this->renderTexture->CachedWidth(),
          this->renderTexture->CachedHeight(),
          this->renderTexture->CachedFormat());
    }
    this->renderPassesApplied = true;
  }

  if (!this->viewportEnabled && this->newFrameEvent.ConnectionCount() > 0u)
  {
    remote::RemoteSensorBufferLease lease;
    if (this->LatestExternalBuffer(remote::SensorPlane::Rgb, lease))
    {
      const auto &v = lease.View();
      const PixelFormat srcFmt = ResolveExternalPixelFormat(v);
      const PixelFormat dstFmt = this->ImageFormat();
      const uint32_t tightRow = v.width * PixelUtil::BytesPerPixel(srcFmt);
      if (srcFmt == dstFmt &&
          v.width == this->ImageWidth() && v.height == this->ImageHeight() &&
          (v.stride_bytes == 0 || v.stride_bytes == tightRow) &&
          static_cast<uint64_t>(tightRow) * v.height <= v.byte_length)
      {
        this->newFrameEvent(
            lease.Data(), v.width, v.height,
            PixelUtil::ChannelCount(dstFmt), PixelUtil::Name(dstFmt));
        return;
      }
    }
    Image img = this->CreateImage();
    this->Copy(img);
    this->newFrameEvent(
        img.Data(), img.Width(), img.Height(), img.Depth(),
        PixelUtil::Name(img.Format()));
  }
}

void RemoteCamera::Capture(Image &_image)
{
  this->PreRender();
  this->Render();
  this->PostRender();
  this->Copy(_image);
}

void RemoteCamera::Copy(Image &_image) const
{
  if (this->viewportEnabled)
  {
    // Pull directly from SHM viewport ring if open
    std::shared_ptr<remote::ShmViewportReader> reader;
    {
      std::lock_guard<std::mutex> lk(this->viewportMtx);
      reader = this->shmReader;
    }
    if (reader && reader->IsOpen())
    {
      remote::ShmFrameView view;
      if (reader->AcquireLatest(view, 0))
      {
        const unsigned int dstW = _image.Width();
        const unsigned int dstH = _image.Height();
        unsigned char *dst = _image.Data<unsigned char>();
        if (dst && dstW == view.width && dstH == view.height && view.data)
        {
          const PixelFormat dstFmt = _image.Format();
          const bool isBgra =
              (view.pixel_format == remote::ShmPixelFormat::BGRA8_SRGB);
          for (uint32_t y = 0; y < view.height; ++y)
          {
            const uint8_t *srcRow =
                view.data + static_cast<size_t>(y) * view.stride_bytes;
            if (dstFmt == PF_R8G8B8A8)
            {
              uint8_t *dstRow = dst + static_cast<size_t>(y) * dstW * 4u;
              if (!isBgra)
              {
                std::memcpy(dstRow, srcRow, static_cast<size_t>(dstW) * 4u);
              }
              else
              {
                for (uint32_t x = 0; x < dstW; ++x)
                {
                  dstRow[x * 4 + 0] = srcRow[x * 4 + 2];
                  dstRow[x * 4 + 1] = srcRow[x * 4 + 1];
                  dstRow[x * 4 + 2] = srcRow[x * 4 + 0];
                  dstRow[x * 4 + 3] = srcRow[x * 4 + 3];
                }
              }
            }
            else if (dstFmt == PF_R8G8B8)
            {
              uint8_t *dstRow = dst + static_cast<size_t>(y) * dstW * 3u;
              for (uint32_t x = 0; x < dstW; ++x)
              {
                dstRow[x * 3 + 0] = srcRow[x * 4 + (isBgra ? 2 : 0)];
                dstRow[x * 3 + 1] = srcRow[x * 4 + 1];
                dstRow[x * 3 + 2] = srcRow[x * 4 + (isBgra ? 0 : 2)];
              }
            }
          }
        }
        reader->Release();
        return;
      }
    }
  }

  // Zero-copy external sensor buffer ring fast path
  remote::RemoteSensorBufferLease lease;
  if (this->LatestExternalBuffer(remote::SensorPlane::Rgb, lease))
  {
    CopyExternalPixelsToImage(lease.View(), _image);
    return;
  }

  if (this->renderTexture)
    this->renderTexture->Copy(_image);
}

VisualPtr RemoteCamera::VisualAt(const math::Vector2i &_mousePos)
{
  if (!this->scene)
    return nullptr;
  auto self = std::dynamic_pointer_cast<Camera>(this->shared_from_this());
  return this->scene->VisualAt(self, _mousePos);
}

void RemoteCamera::Destroy()
{
  std::shared_ptr<remote::ShmViewportReader> toRelease;
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    toRelease = std::move(this->acquiredReader);
    this->shmReader.reset();
    this->frameCallback = nullptr;
  }
  if (toRelease)
    toRelease->Release();
  if (this->renderTexture)
  {
    this->renderTexture->Destroy();
    this->renderTexture.reset();
  }
  BaseCamera<RemoteSensor>::Destroy();
}

remote::SensorUpsert RemoteCamera::ToSensorUpsert() const
{
  remote::SensorUpsert out = RemoteSensor::ToSensorUpsert();
  out.kind = remote::SensorKind::Camera;
  out.is_viewport = this->viewportEnabled;
  out.width = this->ImageWidth();
  out.height = this->ImageHeight();
  out.pixel_format = static_cast<uint32_t>(this->ImageFormat());
  out.hfov = this->HFOV().Radian();
  out.near_clip = this->NearClipPlane();
  out.far_clip = this->FarClipPlane();
  out.output_mask = (this->ImageFormat() == PF_R8G8B8A8)
      ? remote::kSensorOutRgba : remote::kSensorOutRgb;
  out.is_orthographic =
      (this->ProjectionType() == CameraProjectionType::CPT_ORTHOGRAPHIC);
  AppendCameraCommonProps(
      this, this->scene.get(), this->customProjectionMatrix,
      this->projectionMatrix, out);
  return out;
}

remote::SensorTriggerItem RemoteCamera::ToTriggerItem() const
{
  remote::SensorTriggerItem item = RemoteSensor::ToTriggerItem();
  item.width = this->ImageWidth();
  item.height = this->ImageHeight();
  item.output_mask = (this->ImageFormat() == PF_R8G8B8A8)
      ? remote::kSensorOutRgba : remote::kSensorOutRgb;
  return item;
}

void RemoteCamera::ApplyBatchResult(const remote::SensorResultItem &_result)
{
  this->renderPassesApplied = false;
  if (_result.rgb_buf.IsExternal() &&
      this->AcquireExternalPlane(remote::SensorPlane::Rgb, _result.rgb_buf))
  {
    this->hasPendingBatchResult = true;
    return;
  }
  this->ClearExternalPlane(remote::SensorPlane::Rgb);
  if (this->renderTexture && !_result.rgb_data.empty())
  {
    PixelFormat fmt = (_result.pixel_format != 0)
        ? static_cast<PixelFormat>(_result.pixel_format)
        : ((_result.output_mask & remote::kSensorOutRgba)
               ? PF_R8G8B8A8 : PF_R8G8B8);
    this->renderTexture->SetPixelData(
        _result.rgb_data.data(), _result.rgb_data.size(),
        _result.width, _result.height, fmt);
  }
  this->hasPendingBatchResult = true;
}

void RemoteCamera::ApplyBatchResultMutable(remote::SensorResultItem &_result)
{
  this->renderPassesApplied = false;
  if (_result.rgb_buf.IsExternal() &&
      this->AcquireExternalPlane(remote::SensorPlane::Rgb, _result.rgb_buf))
  {
    this->hasPendingBatchResult = true;
    return;
  }
  this->ClearExternalPlane(remote::SensorPlane::Rgb);
  if (this->renderTexture && !_result.rgb_data.empty())
  {
    PixelFormat fmt = (_result.pixel_format != 0)
        ? static_cast<PixelFormat>(_result.pixel_format)
        : ((_result.output_mask & remote::kSensorOutRgba)
               ? PF_R8G8B8A8 : PF_R8G8B8);
    this->renderTexture->SwapPixelData(
        _result.rgb_data, _result.width, _result.height, fmt);
  }
  this->hasPendingBatchResult = true;
}

// RemoteViewportInterface methods
uint64_t RemoteCamera::RemoteCameraId() const
{
  return static_cast<uint64_t>(this->id);
}

void RemoteCamera::SetViewportEnabled(bool _enabled)
{
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    if (this->viewportEnabled == _enabled)
      return;
    this->viewportEnabled = _enabled;
    this->viewportResizeDirty = _enabled;
  }
  if (this->scene)
    this->scene->OnCameraViewportEnabledChanged(static_cast<uint64_t>(this->id), _enabled);
  this->MarkSensorDirty();
}

bool RemoteCamera::IsViewportEnabled() const
{
  std::lock_guard<std::mutex> lk(this->viewportMtx);
  return this->viewportEnabled;
}

std::string RemoteCamera::ShmName() const
{
  std::lock_guard<std::mutex> lk(this->viewportMtx);
  return this->shmName;
}

uint32_t RemoteCamera::ShmGeneration() const
{
  std::lock_guard<std::mutex> lk(this->viewportMtx);
  return this->shmGeneration;
}

remote::ShmPixelFormat RemoteCamera::ViewportPixelFormat() const
{
  std::lock_guard<std::mutex> lk(this->viewportMtx);
  return this->shmFormat;
}

uint32_t RemoteCamera::FrameTransport() const
{
  std::lock_guard<std::mutex> lk(this->viewportMtx);
  return this->activeTransport;
}

bool RemoteCamera::RequestResize(uint32_t _width, uint32_t _height)
{
  if (_width == 0 || _height == 0 || !this->scene)
    return false;

  if (this->ImageWidth() != _width)
    BaseCamera<RemoteSensor>::SetImageWidth(_width);
  if (this->ImageHeight() != _height)
    BaseCamera<RemoteSensor>::SetImageHeight(_height);

  this->scene->FlushSceneDeltas();

  remote::ViewportConfig cfg;
  cfg.client_id = this->scene->RemoteClientId();
  cfg.camera_id = static_cast<uint64_t>(this->id);
  cfg.width = _width;
  cfg.height = _height;
  cfg.pixel_format = static_cast<uint32_t>(remote::ShmPixelFormat::RGBA8_SRGB);
  cfg.requested_transport =
      RemoteRenderEngine::Instance()->PreferredTransportMask();
  cfg.visibility_mask = this->visibilityMask;
  cfg.camera_pose = ToWirePose(this->WorldPose());
  cfg.hfov = this->HFOV().Radian();
  cfg.near_clip = this->NearClipPlane();
  cfg.far_clip = this->FarClipPlane();
  cfg.is_orthographic =
      (this->ProjectionType() == CameraProjectionType::CPT_ORTHOGRAPHIC);
  cfg.active = true;
  cfg.properties = this->extProps;

  remote::ViewportConfigReply rep;
  if (!this->scene->ConfigureRemoteViewport(cfg, rep) || !rep.ok)
    return false;

  std::lock_guard<std::mutex> lk(this->viewportMtx);
  this->viewportEnabled = true;
  this->viewportResizeDirty = false;
  this->lastConfiguredWidth = rep.width > 0 ? rep.width : _width;
  this->lastConfiguredHeight = rep.height > 0 ? rep.height : _height;
  this->shmName = rep.shm_name;
  this->shmGeneration = rep.generation;
  this->shmFormat = static_cast<remote::ShmPixelFormat>(rep.pixel_format);
  this->activeTransport = rep.active_transport;
  this->EnsureShmReaderOpenLocked();
  return true;
}

void RemoteCamera::SyncViewportCamera()
{
  if (!this->scene)
    return;

  bool needConfig = false;
  uint32_t w = this->ImageWidth();
  uint32_t h = this->ImageHeight();
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    if (this->viewportEnabled && w > 0 && h > 0 &&
        (this->viewportResizeDirty || this->shmName.empty() ||
         w != this->lastConfiguredWidth || h != this->lastConfiguredHeight))
    {
      needConfig = true;
    }
  }
  if (needConfig)
  {
    this->RequestResize(w, h);
    return;
  }

  this->MarkSensorDirty();
  this->scene->FlushSceneDeltas();
}

bool RemoteCamera::EnsureShmReaderOpenLocked()
{
  if (this->shmName.empty())
    return false;
  if (this->shmReader && this->shmReader->IsOpen() &&
      this->shmReader->ShmName() == this->shmName &&
      this->shmReader->Generation() == this->shmGeneration)
  {
    return true;
  }
  // Allocate a fresh reader instance when switching SHM name/generation so any
  // thread holding a previous shared_ptr<ShmViewportReader> does not experience
  // an in-place munmap while reading frame pixels.
  auto nextReader = std::make_shared<remote::ShmViewportReader>();
  if (!nextReader->Open(this->shmName))
    return false;
  this->shmReader = std::move(nextReader);
  return true;
}

std::shared_ptr<remote::ShmViewportReader> RemoteCamera::ViewportReader()
{
  std::lock_guard<std::mutex> lk(this->viewportMtx);
  this->EnsureShmReaderOpenLocked();
  return this->shmReader;
}

bool RemoteCamera::HasNewViewportFrame(uint64_t _lastFrameId) const
{
  if (this->latestNotifiedFrameId.load(std::memory_order_acquire) > _lastFrameId)
    return true;
  std::lock_guard<std::mutex> lk(this->viewportMtx);
  if (this->shmReader && this->shmReader->IsOpen())
    return this->shmReader->LatestFrameId() > _lastFrameId;
  return false;
}

bool RemoteCamera::AcquireViewportFrame(
    remote::ShmFrameView &_outFrame, uint64_t _minFrameId)
{
  std::shared_ptr<remote::ShmViewportReader> reader;
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    if (!this->EnsureShmReaderOpenLocked())
      return false;
    reader = this->shmReader;
  }
  if (!reader || !reader->AcquireLatest(_outFrame, _minFrameId))
    return false;
  std::shared_ptr<remote::ShmViewportReader> prev;
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    if (this->acquiredReader && this->acquiredReader != reader)
      prev = std::move(this->acquiredReader);
    this->acquiredReader = reader;
    if (_outFrame.render_ms > 0.0f)
      this->lastRenderMs = _outFrame.render_ms;
    if (_outFrame.fps > 0.0f)
      this->lastFps = _outFrame.fps;
    if (_outFrame.width > 0)
      this->lastConfiguredWidth = _outFrame.width;
    if (_outFrame.height > 0)
      this->lastConfiguredHeight = _outFrame.height;
  }
  if (prev)
    prev->Release();
  return true;
}

void RemoteCamera::ReleaseViewportFrame()
{
  std::shared_ptr<remote::ShmViewportReader> reader;
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    if (this->acquiredReader)
      reader = std::move(this->acquiredReader);
    else
      reader = this->shmReader;
  }
  if (reader)
    reader->Release();
}

void RemoteCamera::SetViewportFrameCallback(FrameReadyCallback _cb)
{
  std::lock_guard<std::mutex> lk(this->viewportMtx);
  this->frameCallback = std::move(_cb);
}

void RemoteCamera::OnViewportFrameNotify(
    const remote::ViewportFrameNotify &_notify)
{
  FrameReadyCallback cb;
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    if (!this->viewportEnabled)
      return;
    if (!this->shmName.empty() && !_notify.shm_name.empty() &&
        _notify.shm_name != this->shmName)
    {
      // Multi-GUI safety: two overlay clients may share the same local
      // camera_id while owning distinct per-client SHM ring families
      // ("/gzvp_<hash>_<camId>_<gen>"). Ignore notifications whose ring
      // family prefix does not match our negotiated SHM ring.
      const auto myPos = this->shmName.rfind('_');
      const auto otherPos = _notify.shm_name.rfind('_');
      const bool sameRingFamily =
          (myPos != std::string::npos && otherPos != std::string::npos &&
           this->shmName.compare(0, myPos, _notify.shm_name, 0, otherPos) == 0);
      if (!sameRingFamily)
        return;
    }
    if (!_notify.shm_name.empty() &&
        (_notify.shm_name != this->shmName ||
         _notify.generation != this->shmGeneration))
    {
      this->shmName = _notify.shm_name;
      this->shmGeneration = _notify.generation;
      this->shmFormat = static_cast<remote::ShmPixelFormat>(_notify.pixel_format);
      this->lastConfiguredWidth = _notify.width;
      this->lastConfiguredHeight = _notify.height;
      this->EnsureShmReaderOpenLocked();
    }
    if (_notify.render_ms > 0.0f)
      this->lastRenderMs = _notify.render_ms;
    if (_notify.fps > 0.0f)
      this->lastFps = _notify.fps;
    cb = this->frameCallback;
  }
  this->latestNotifiedFrameId.store(_notify.frame_id, std::memory_order_release);
  if (cb)
    cb(_notify.frame_id, _notify.generation, _notify.width, _notify.height);
}

bool RemoteCamera::ReadViewportStats(remote::RemoteViewportStats &_out) const
{
  std::shared_ptr<remote::ShmViewportReader> reader;
  uint32_t cfgW = 0;
  uint32_t cfgH = 0;
  uint32_t gen = 0;
  uint32_t transMask = remote::kTransportShm;
  float cachedFps = 0.0f;
  float cachedRenderMs = 0.0f;
  uint64_t notifiedFid =
      this->latestNotifiedFrameId.load(std::memory_order_acquire);
  bool enabled = false;

  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    reader = this->shmReader;
    cfgW = this->lastConfiguredWidth;
    cfgH = this->lastConfiguredHeight;
    gen = this->shmGeneration;
    transMask = this->activeTransport;
    cachedFps = this->lastFps;
    cachedRenderMs = this->lastRenderMs;
    enabled = this->viewportEnabled;
  }

  uint64_t fid = notifiedFid;
  float fps = cachedFps;
  float renderMs = cachedRenderMs;
  uint32_t w = cfgW;
  uint32_t h = cfgH;

  if (reader && reader->IsOpen())
  {
    const uint64_t shmFid = reader->LatestFrameId();
    const float shmRenderMs = reader->LatestRenderMs();
    const float shmFps = reader->LatestFps();
    const uint32_t shmW = reader->Width();
    const uint32_t shmH = reader->Height();
    const uint32_t shmGen = reader->Generation();
    if (shmGen > 0)
      gen = shmGen;
    if (shmW > 0)
      w = shmW;
    if (shmH > 0)
      h = shmH;
    if (shmFid >= fid)
    {
      fid = shmFid;
      if (shmFps > 0.0f)
        fps = shmFps;
      if (shmRenderMs > 0.0f)
        renderMs = shmRenderMs;
    }
  }

  if (w == 0)
    w = this->ImageWidth();
  if (h == 0)
    h = this->ImageHeight();

  // Compute moving-average FPS from frame_id deltas whenever renderer reports 0
  // (or keep the estimator updated across polls).
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    const auto now = std::chrono::steady_clock::now();
    if (fid > 0)
    {
      if (this->lastStatsFrameId == 0 || fid < this->lastStatsFrameId)
      {
        this->lastStatsFrameId = fid;
        this->lastStatsTime = now;
      }
      else if (fid > this->lastStatsFrameId)
      {
        const double dtSec =
            std::chrono::duration<double>(now - this->lastStatsTime).count();
        if (dtSec >= 0.05)
        {
          const float instFps =
              static_cast<float>(fid - this->lastStatsFrameId) /
              static_cast<float>(dtSec);
          this->computedFps = (this->computedFps > 0.0f)
              ? (this->computedFps * 0.7f + instFps * 0.3f)
              : instFps;
          this->lastStatsFrameId = fid;
          this->lastStatsTime = now;
        }
      }
    }
    if (fps <= 0.0f && this->computedFps > 0.0f)
      fps = this->computedFps;
  }

  _out.fps = fps;
  _out.render_ms = renderMs;
  _out.width = w;
  _out.height = h;
  _out.frame_id = fid;
  _out.generation = gen;
  if (transMask & remote::kTransportGpuZeroCopy)
    _out.transport = "gpu_zerocopy";
  else if (transMask & remote::kTransportVideo)
    _out.transport = "video";
  else
    _out.transport = "shm";

  return enabled || (reader && reader->IsOpen()) || fid > 0;
}

//////////////////////////////////////////////////
// RemoteDepthCamera
//////////////////////////////////////////////////
RemoteDepthCamera::RemoteDepthCamera() = default;
RemoteDepthCamera::~RemoteDepthCamera() { this->Destroy(); }

void RemoteDepthCamera::Init()
{
  BaseDepthCamera<RemoteSensor>::Init();
  auto baseRt = this->scene->CreateRenderTexture();
  this->depthTexture = std::dynamic_pointer_cast<RemoteRenderTexture>(baseRt);
  this->Reset();
  this->MarkSensorDirty();
}

RenderTargetPtr RemoteDepthCamera::RenderTarget() const
{
  return this->depthTexture;
}

void RemoteDepthCamera::CreateDepthTexture()
{
  this->MarkSensorDirty();
}

void RemoteDepthCamera::SetImageWidth(const unsigned int _width)
{
  BaseDepthCamera<RemoteSensor>::SetImageWidth(_width);
  this->MarkSensorDirty();
}

void RemoteDepthCamera::SetImageHeight(const unsigned int _height)
{
  BaseDepthCamera<RemoteSensor>::SetImageHeight(_height);
  this->MarkSensorDirty();
}

void RemoteDepthCamera::SetImageFormat(
    PixelFormat _format, bool _reinterpretable)
{
  BaseDepthCamera<RemoteSensor>::SetImageFormat(_format, _reinterpretable);
  this->MarkSensorDirty();
}

void RemoteDepthCamera::SetHFOV(const math::Angle &_hfov)
{
  BaseDepthCamera<RemoteSensor>::SetHFOV(_hfov);
  this->MarkSensorDirty();
}

void RemoteDepthCamera::SetAspectRatio(const double _ratio)
{
  BaseDepthCamera<RemoteSensor>::SetAspectRatio(_ratio);
  this->MarkSensorDirty();
}

void RemoteDepthCamera::SetAntiAliasing(const unsigned int _aa)
{
  BaseDepthCamera<RemoteSensor>::SetAntiAliasing(_aa);
  this->MarkSensorDirty();
}

void RemoteDepthCamera::SetNearClipPlane(const double _near)
{
  BaseDepthCamera<RemoteSensor>::SetNearClipPlane(_near);
  this->MarkSensorDirty();
}

void RemoteDepthCamera::SetFarClipPlane(const double _far)
{
  BaseDepthCamera<RemoteSensor>::SetFarClipPlane(_far);
  this->MarkSensorDirty();
}

void RemoteDepthCamera::SetProjectionType(CameraProjectionType _type)
{
  BaseDepthCamera<RemoteSensor>::SetProjectionType(_type);
  this->customProjectionMatrix = false;
  this->MarkSensorDirty();
}

void RemoteDepthCamera::SetProjectionMatrix(const math::Matrix4d &_matrix)
{
  BaseDepthCamera<RemoteSensor>::SetProjectionMatrix(_matrix);
  this->customProjectionMatrix = true;
  this->MarkSensorDirty();
}

math::Matrix4d RemoteDepthCamera::ProjectionMatrix() const
{
  if (this->customProjectionMatrix)
    return this->projectionMatrix;
  return BaseDepthCamera<RemoteSensor>::ProjectionMatrix();
}

void RemoteDepthCamera::PreRender()
{
  BaseDepthCamera<RemoteSensor>::PreRender();
}

void RemoteDepthCamera::Render()
{
  const bool needsRgb = (this->newRgbPointCloud.ConnectionCount() > 0u ||
                         this->newFrameEvent.ConnectionCount() > 0u);
  if ((!this->hasPendingBatchResult ||
       (needsRgb && !this->pendingBatchHasRgb)) &&
      this->scene)
  {
    this->scene->ExecuteSingleSensor(this);
  }
}

void RemoteDepthCamera::PostRender()
{
  BaseDepthCamera<RemoteSensor>::PostRender();
  this->hasPendingBatchResult = false;
  this->pendingBatchHasRgb = false;
  const unsigned int w = this->ImageWidth();
  const unsigned int h = this->ImageHeight();
  if (w == 0 || h == 0)
    return;

  if (!this->renderPassesApplied)
  {
    const bool depthPass = HasActiveDepthRenderPass(this->depthTexture);
    const bool colorPass = HasActiveColorRenderPass(this->depthTexture);
    if (depthPass || colorPass)
    {
      auto self = std::dynamic_pointer_cast<Camera>(this->shared_from_this());
      const size_t n = static_cast<size_t>(w) * h;

      if (depthPass)
      {
        if (this->depthUsesExternal)
        {
          remote::RemoteSensorBufferLease lease;
          if (this->LatestExternalBuffer(remote::SensorPlane::Depth, lease) &&
              lease.ByteLength() >= n * sizeof(float))
          {
            this->depthImage.resize(n);
            std::memcpy(
                this->depthImage.data(), lease.Data(), n * sizeof(float));
          }
          lease.Release();
          this->ClearExternalPlane(remote::SensorPlane::Depth);
          this->depthUsesExternal = false;
        }
        if (this->depthImage.size() < n)
          this->depthImage.assign(n, math::INF_F);
        ApplyDepthRenderPasses(
            self, this->depthTexture, this->depthImage.data(), w, h);
      }

      if (colorPass)
      {
        if (this->rgbUsesExternal)
        {
          remote::RemoteSensorBufferLease lease;
          if (this->LatestExternalBuffer(remote::SensorPlane::Rgb, lease))
          {
            MaterializeExternalColorToTexture(lease.View(), this->depthTexture);
          }
          lease.Release();
          this->ClearExternalPlane(remote::SensorPlane::Rgb);
          this->rgbUsesExternal = false;
        }
        if (this->depthTexture && !this->depthTexture->PixelData().empty())
        {
          ApplyColorRenderPasses(
              self, this->depthTexture,
              this->depthTexture->MutablePixelData().data(),
              this->depthTexture->CachedWidth(),
              this->depthTexture->CachedHeight(),
              this->depthTexture->CachedFormat());
        }
      }

      if (this->newRgbPointCloud.ConnectionCount() > 0u)
      {
        remote::RemoteSensorBufferLease depthLease;
        const float *depthPtr = nullptr;
        if (this->depthUsesExternal &&
            this->LatestExternalBuffer(remote::SensorPlane::Depth, depthLease) &&
            depthLease.ByteLength() >= n * sizeof(float))
        {
          depthPtr = reinterpret_cast<const float *>(depthLease.Data());
        }
        else if (this->depthImage.size() >= n)
        {
          depthPtr = this->depthImage.data();
        }

        remote::RemoteSensorBufferLease rgbLease;
        const uint8_t *rgbPtr = nullptr;
        uint32_t rgbStride = 0;
        uint32_t rgbChannels = 3u;
        if (this->rgbUsesExternal &&
            this->LatestExternalBuffer(remote::SensorPlane::Rgb, rgbLease))
        {
          const auto &v = rgbLease.View();
          const PixelFormat srcFmt = ResolveExternalPixelFormat(v);
          rgbChannels = (srcFmt == PF_R8G8B8A8) ? 4u : 3u;
          rgbStride = (v.stride_bytes >= w * rgbChannels)
              ? v.stride_bytes : (w * rgbChannels);
          if (static_cast<uint64_t>(rgbStride) * h <= v.byte_length)
            rgbPtr = v.data;
        }
        else if (this->depthTexture && !this->depthTexture->PixelData().empty())
        {
          const PixelFormat fmt = this->depthTexture->CachedFormat();
          rgbChannels = (fmt == PF_R8G8B8A8) ? 4u : 3u;
          rgbStride = w * rgbChannels;
          if (this->depthTexture->PixelData().size() >=
              static_cast<size_t>(rgbStride) * h)
          {
            rgbPtr = this->depthTexture->PixelData().data();
          }
        }
        this->SynthesizeRgbPointCloud(
            w, h, depthPtr, rgbPtr, rgbStride, rgbChannels);
      }
      this->renderPassesApplied = true;
    }
  }

  if (this->newDepthFrame.ConnectionCount() > 0u)
  {
    remote::RemoteSensorBufferLease depthLease;
    if (this->depthUsesExternal &&
        this->LatestExternalBuffer(remote::SensorPlane::Depth, depthLease) &&
        depthLease.ByteLength() >=
            static_cast<uint64_t>(w) * h * sizeof(float))
    {
      this->newDepthFrame(
          reinterpret_cast<const float *>(depthLease.Data()),
          w, h, 1u, "FLOAT32");
    }
    else
    {
      if (this->depthImage.size() < static_cast<size_t>(w) * h)
        this->depthImage.assign(static_cast<size_t>(w) * h, math::INF_F);
      this->newDepthFrame(this->depthImage.data(), w, h, 1u, "FLOAT32");
    }
  }

  if (this->newRgbPointCloud.ConnectionCount() > 0u)
  {
    if (this->rgbPointCloud.size() < static_cast<size_t>(w) * h * 4u)
      this->rgbPointCloud.assign(static_cast<size_t>(w) * h * 4u, 0.0f);
    this->newRgbPointCloud(
        this->rgbPointCloud.data(), w, h, 4u, "PF_FLOAT32_RGBA");
  }

  if (this->newFrameEvent.ConnectionCount() > 0u)
  {
    Image img = this->CreateImage();
    this->Copy(img);
    this->newFrameEvent(
        img.Data(), img.Width(), img.Height(), img.Depth(),
        PixelUtil::Name(img.Format()));
  }
}

void RemoteDepthCamera::Copy(Image &_image) const
{
  remote::RemoteSensorBufferLease lease;
  if (this->rgbUsesExternal &&
      this->LatestExternalBuffer(remote::SensorPlane::Rgb, lease))
  {
    CopyExternalPixelsToImage(lease.View(), _image);
    return;
  }
  if (this->depthTexture)
    this->depthTexture->Copy(_image);
}

void RemoteDepthCamera::Destroy()
{
  this->depthUsesExternal = false;
  this->rgbUsesExternal = false;
  if (this->depthTexture)
  {
    this->depthTexture->Destroy();
    this->depthTexture.reset();
  }
  BaseDepthCamera<RemoteSensor>::Destroy();
}

const float *RemoteDepthCamera::DepthData() const
{
  if (!this->rgbPointCloud.empty())
    return this->rgbPointCloud.data();
  if (this->depthUsesExternal)
  {
    if (const uint8_t *p = this->ExternalPlaneData(remote::SensorPlane::Depth))
      return reinterpret_cast<const float *>(p);
  }
  return this->depthImage.empty() ? nullptr : this->depthImage.data();
}

common::ConnectionPtr RemoteDepthCamera::ConnectNewDepthFrame(
    std::function<void(const float *, unsigned int, unsigned int,
    unsigned int, const std::string &)> _subscriber)
{
  return this->newDepthFrame.Connect(_subscriber);
}

common::ConnectionPtr RemoteDepthCamera::ConnectNewRgbPointCloud(
    std::function<void(const float *, unsigned int, unsigned int,
    unsigned int, const std::string &)> _subscriber)
{
  this->MarkSensorDirty();
  if (!this->pendingBatchHasRgb)
    this->hasPendingBatchResult = false;
  return this->newRgbPointCloud.Connect(_subscriber);
}

remote::SensorUpsert RemoteDepthCamera::ToSensorUpsert() const
{
  remote::SensorUpsert out = RemoteSensor::ToSensorUpsert();
  out.kind = remote::SensorKind::RgbdCamera;
  out.width = this->ImageWidth();
  out.height = this->ImageHeight();
  out.pixel_format = static_cast<uint32_t>(PF_FLOAT32_R);
  out.hfov = this->HFOV().Radian();
  out.near_clip = this->NearClipPlane();
  out.far_clip = this->FarClipPlane();
  out.depth_near = this->NearClipPlane();
  out.depth_far = this->FarClipPlane();
  out.output_mask = remote::kSensorOutDepth | remote::kSensorOutRgb;
  out.is_orthographic =
      (this->ProjectionType() == CameraProjectionType::CPT_ORTHOGRAPHIC);
  AppendCameraCommonProps(
      this, this->scene.get(), this->customProjectionMatrix,
      this->projectionMatrix, out);
  return out;
}

remote::SensorTriggerItem RemoteDepthCamera::ToTriggerItem() const
{
  remote::SensorTriggerItem item = RemoteSensor::ToTriggerItem();
  item.width = this->ImageWidth();
  item.height = this->ImageHeight();
  item.output_mask = remote::kSensorOutDepth;
  if (this->newRgbPointCloud.ConnectionCount() > 0u ||
      this->newFrameEvent.ConnectionCount() > 0u)
  {
    item.output_mask |= remote::kSensorOutRgb;
  }
  return item;
}

void RemoteDepthCamera::SynthesizeRgbPointCloud(
    uint32_t _w, uint32_t _h,
    const float *_depth,
    const uint8_t *_rgb,
    uint32_t _rgbStrideBytes,
    uint32_t _rgbChannels)
{
  const size_t n = static_cast<size_t>(_w) * _h;
  this->rgbPointCloud.resize(n * 4u);
  if (n == 0 || !_depth)
    return;

  const double hfovRad = this->HFOV().Radian();
  const bool projChanged =
      (this->customProjectionMatrix != this->lutCustomProj) ||
      (this->customProjectionMatrix &&
       !(this->projectionMatrix == this->lutProjMatrix));
  if (_w != this->lutWidth || _h != this->lutHeight ||
      std::abs(hfovRad - this->lutHfov) > 1e-12 || projChanged)
  {
    this->tanYawLut.resize(_w);
    this->tanPitchLut.resize(_h);
    if (this->customProjectionMatrix &&
        std::abs(this->projectionMatrix(0, 0)) > 1e-9 &&
        std::abs(this->projectionMatrix(1, 1)) > 1e-9)
    {
      const double p00 = this->projectionMatrix(0, 0);
      const double p02 = this->projectionMatrix(0, 2);
      const double p11 = this->projectionMatrix(1, 1);
      const double p12 = this->projectionMatrix(1, 2);
      const double invW = 1.0 / static_cast<double>(_w);
      const double invH = 1.0 / static_cast<double>(_h);
      for (uint32_t i = 0; i < _w; ++i)
      {
        const double xNdc = 2.0 * (static_cast<double>(i) + 0.5) * invW - 1.0;
        this->tanYawLut[i] = static_cast<float>((p02 - xNdc) / p00);
      }
      for (uint32_t j = 0; j < _h; ++j)
      {
        const double yNdc = 1.0 - 2.0 * (static_cast<double>(j) + 0.5) * invH;
        this->tanPitchLut[j] = static_cast<float>((yNdc - p12) / p11);
      }
    }
    else
    {
      const double halfFov = std::max(1e-4, hfovRad * 0.5);
      const double fl = static_cast<double>(_w) / (2.0 * std::tan(halfFov));
      const double invFl = (fl > 0.0) ? (1.0 / fl) : 0.0;
      const double cx = 0.5 * static_cast<double>(_w > 0 ? _w - 1 : 0);
      const double cy = 0.5 * static_cast<double>(_h > 0 ? _h - 1 : 0);

      for (uint32_t i = 0; i < _w; ++i)
        this->tanYawLut[i] = static_cast<float>((cx - static_cast<double>(i)) * invFl);

      for (uint32_t j = 0; j < _h; ++j)
      {
        this->tanPitchLut[j] =
            static_cast<float>((static_cast<double>(_h - j - 1) - cy) * invFl);
      }
    }

    this->lutWidth = _w;
    this->lutHeight = _h;
    this->lutHfov = hfovRad;
    this->lutCustomProj = this->customProjectionMatrix;
    this->lutProjMatrix = this->projectionMatrix;
  }

  const float *depth = _depth;
  float *dst = this->rgbPointCloud.data();
  const float *tanYaw = this->tanYawLut.data();

#if defined(__aarch64__)
  const uint32x4_t absMask = vdupq_n_u32(0x7FFFFFFFu);
  const uint32x4_t infBits = vdupq_n_u32(0x7F800000u);
#endif

  if (_rgb && _rgbChannels == 4u)
  {
    const uint32_t rowStride =
        (_rgbStrideBytes >= _w * 4u) ? _rgbStrideBytes : (_w * 4u);
#if defined(__aarch64__)
    const uint32x4_t alphaLowByte = vdupq_n_u32(0x000000FFu);
#endif
    for (uint32_t j = 0; j < _h; ++j)
    {
      const float ty = this->tanPitchLut[j];
      const uint8_t *rgb = _rgb + static_cast<size_t>(j) * rowStride;
      uint32_t i = 0;
#if defined(__aarch64__)
      const float32x4_t tyVec = vdupq_n_f32(ty);
      for (; i + 4u <= _w; i += 4u)
      {
        const float32x4_t d = vld1q_f32(depth);
        const float32x4_t tx = vld1q_f32(tanYaw + i);
        const uint32x4_t fin =
            vcltq_u32(vandq_u32(vreinterpretq_u32_f32(d), absMask), infBits);
        const float32x4_t outY = vbslq_f32(fin, vmulq_f32(d, tx), d);
        const float32x4_t outZ = vbslq_f32(fin, vmulq_f32(d, tyVec), d);
        // Little-endian RGBA8 [R,G,B,A] -> vrev32q_u8 [A,B,G,R] -> or 0xFF
        // gives exact (R<<24)|(G<<16)|(B<<8)|0xFF in 2 instructions.
        const uint8x16_t raw = vld1q_u8(rgb);
        const uint32x4_t packed = vorrq_u32(
            vreinterpretq_u32_u8(vrev32q_u8(raw)), alphaLowByte);
        const float32x4x4_t out = {{d, outY, outZ, vreinterpretq_f32_u32(packed)}};
        vst4q_f32(dst, out);
        depth += 4;
        rgb += 16;
        dst += 16;
      }
#endif
      for (; i < _w; ++i)
      {
        const float d = *depth++;
        const bool fin = std::isfinite(d);
        dst[0] = d;
        dst[1] = fin ? (d * tanYaw[i]) : d;
        dst[2] = fin ? (d * ty) : d;
        const uint32_t packed =
            (static_cast<uint32_t>(rgb[0]) << 24) |
            (static_cast<uint32_t>(rgb[1]) << 16) |
            (static_cast<uint32_t>(rgb[2]) << 8) | 0xFFu;
        std::memcpy(dst + 3, &packed, sizeof(float));
        dst += 4;
        rgb += 4;
      }
    }
  }
  else if (_rgb && _rgbChannels == 3u)
  {
    const uint32_t rowStride =
        (_rgbStrideBytes >= _w * 3u) ? _rgbStrideBytes : (_w * 3u);
#if defined(__aarch64__)
    const uint8x16_t ffVec = vdupq_n_u8(0xFFu);
#endif
    for (uint32_t j = 0; j < _h; ++j)
    {
      const float ty = this->tanPitchLut[j];
      const uint8_t *rgb = _rgb + static_cast<size_t>(j) * rowStride;
      uint32_t i = 0;
#if defined(__aarch64__)
      const float32x4_t tyVec = vdupq_n_f32(ty);
      for (; i + 16u <= _w; i += 16u)
      {
        const uint8x16x3_t rgb3 = vld3q_u8(rgb);
        const uint16x8_t loFb =
            vreinterpretq_u16_u8(vzip1q_u8(ffVec, rgb3.val[2]));
        const uint16x8_t hiFb =
            vreinterpretq_u16_u8(vzip2q_u8(ffVec, rgb3.val[2]));
        const uint16x8_t loGr =
            vreinterpretq_u16_u8(vzip1q_u8(rgb3.val[1], rgb3.val[0]));
        const uint16x8_t hiGr =
            vreinterpretq_u16_u8(vzip2q_u8(rgb3.val[1], rgb3.val[0]));
        const float32x4_t c[4] = {
            vreinterpretq_f32_u16(vzip1q_u16(loFb, loGr)),
            vreinterpretq_f32_u16(vzip2q_u16(loFb, loGr)),
            vreinterpretq_f32_u16(vzip1q_u16(hiFb, hiGr)),
            vreinterpretq_f32_u16(vzip2q_u16(hiFb, hiGr))};
        for (uint32_t g = 0; g < 4u; ++g)
        {
          const float32x4_t d = vld1q_f32(depth + g * 4u);
          const float32x4_t tx = vld1q_f32(tanYaw + i + g * 4u);
          const uint32x4_t fin =
              vcltq_u32(vandq_u32(vreinterpretq_u32_f32(d), absMask), infBits);
          const float32x4_t outY = vbslq_f32(fin, vmulq_f32(d, tx), d);
          const float32x4_t outZ = vbslq_f32(fin, vmulq_f32(d, tyVec), d);
          const float32x4x4_t out = {{d, outY, outZ, c[g]}};
          vst4q_f32(dst + g * 16u, out);
        }
        depth += 16;
        rgb += 48;
        dst += 64;
      }
#endif
      for (; i < _w; ++i)
      {
        const float d = *depth++;
        const bool fin = std::isfinite(d);
        dst[0] = d;
        dst[1] = fin ? (d * tanYaw[i]) : d;
        dst[2] = fin ? (d * ty) : d;
        const uint32_t packed =
            (static_cast<uint32_t>(rgb[0]) << 24) |
            (static_cast<uint32_t>(rgb[1]) << 16) |
            (static_cast<uint32_t>(rgb[2]) << 8) | 0xFFu;
        std::memcpy(dst + 3, &packed, sizeof(float));
        dst += 4;
        rgb += 3;
      }
    }
  }
  else
  {
    const float whitePacked = PackRgbaToFloat(255u, 255u, 255u, 255u);
#if defined(__aarch64__)
    const float32x4_t whiteVec = vdupq_n_f32(whitePacked);
#endif
    for (uint32_t j = 0; j < _h; ++j)
    {
      const float ty = this->tanPitchLut[j];
      uint32_t i = 0;
#if defined(__aarch64__)
      const float32x4_t tyVec = vdupq_n_f32(ty);
      for (; i + 4u <= _w; i += 4u)
      {
        const float32x4_t d = vld1q_f32(depth);
        const float32x4_t tx = vld1q_f32(tanYaw + i);
        const uint32x4_t fin =
            vcltq_u32(vandq_u32(vreinterpretq_u32_f32(d), absMask), infBits);
        const float32x4_t outY = vbslq_f32(fin, vmulq_f32(d, tx), d);
        const float32x4_t outZ = vbslq_f32(fin, vmulq_f32(d, tyVec), d);
        const float32x4x4_t out = {{d, outY, outZ, whiteVec}};
        vst4q_f32(dst, out);
        depth += 4;
        dst += 16;
      }
#endif
      for (; i < _w; ++i)
      {
        const float d = *depth++;
        const bool fin = std::isfinite(d);
        dst[0] = d;
        dst[1] = fin ? (d * tanYaw[i]) : d;
        dst[2] = fin ? (d * ty) : d;
        dst[3] = whitePacked;
        dst += 4;
      }
    }
  }
}

void RemoteDepthCamera::ApplyBatchResult(
    const remote::SensorResultItem &_result)
{
  this->renderPassesApplied = false;
  const uint32_t w = _result.width > 0 ? _result.width : this->ImageWidth();
  const uint32_t h = _result.height > 0 ? _result.height : this->ImageHeight();
  const size_t n = static_cast<size_t>(w) * h;

  const float *depthPtr = nullptr;
  remote::SensorBufferView depthView;
  if (_result.depth_buf.IsExternal() &&
      this->AcquireExternalPlane(remote::SensorPlane::Depth, _result.depth_buf) &&
      this->ExternalPlaneData(remote::SensorPlane::Depth, &depthView) != nullptr)
  {
    const uint32_t tightRow = w * static_cast<uint32_t>(sizeof(float));
    if ((depthView.stride_bytes == 0 || depthView.stride_bytes == tightRow) &&
        depthView.byte_length >= n * sizeof(float))
    {
      this->depthUsesExternal = true;
      depthPtr = reinterpret_cast<const float *>(depthView.data);
    }
    else if (depthView.stride_bytes > tightRow &&
             static_cast<uint64_t>(depthView.stride_bytes) * h <=
                 depthView.byte_length)
    {
      this->depthUsesExternal = false;
      this->depthImage.resize(n);
      for (uint32_t y = 0; y < h; ++y)
      {
        std::memcpy(
            this->depthImage.data() + static_cast<size_t>(y) * w,
            depthView.data + static_cast<size_t>(y) * depthView.stride_bytes,
            tightRow);
      }
      depthPtr = this->depthImage.data();
    }
    else
    {
      this->depthUsesExternal = false;
      this->depthImage.assign(n, math::INF_F);
      depthPtr = this->depthImage.data();
    }
  }
  else
  {
    this->ClearExternalPlane(remote::SensorPlane::Depth);
    this->depthUsesExternal = false;
    if (_result.depth_data.size() >= n)
    {
      this->depthImage.resize(n);
      if (n > 0)
      {
        std::memcpy(
            this->depthImage.data(), _result.depth_data.data(),
            n * sizeof(float));
      }
    }
    else
    {
      this->depthImage.assign(n, math::INF_F);
    }
    depthPtr = this->depthImage.data();
  }

  const uint8_t *rgbPtr = nullptr;
  uint32_t rgbStride = 0;
  uint32_t rgbChannels = 3u;
  bool hasRgb = false;
  remote::SensorBufferView rgbView;
  if (_result.rgb_buf.IsExternal() &&
      this->AcquireExternalPlane(remote::SensorPlane::Rgb, _result.rgb_buf) &&
      this->ExternalPlaneData(remote::SensorPlane::Rgb, &rgbView) != nullptr)
  {
    const PixelFormat srcFmt = ResolveExternalPixelFormat(rgbView);
    rgbChannels = (srcFmt == PF_R8G8B8A8) ? 4u : 3u;
    rgbStride = (rgbView.stride_bytes >= w * rgbChannels)
        ? rgbView.stride_bytes : (w * rgbChannels);
    if (static_cast<uint64_t>(rgbStride) * h <= rgbView.byte_length)
    {
      this->rgbUsesExternal = true;
      rgbPtr = rgbView.data;
      hasRgb = true;
    }
    else
    {
      this->rgbUsesExternal = false;
    }
  }
  else
  {
    this->ClearExternalPlane(remote::SensorPlane::Rgb);
    this->rgbUsesExternal = false;
    hasRgb = (_result.rgb_data.size() >= n * 3u);
    if (this->depthTexture && hasRgb)
    {
      this->depthTexture->SetPixelData(
          _result.rgb_data.data(), _result.rgb_data.size(), w, h, PF_R8G8B8);
      rgbPtr = this->depthTexture->PixelData().data();
      rgbStride = w * 3u;
      rgbChannels = 3u;
    }
    else if (this->depthTexture && !hasRgb)
    {
      this->depthTexture->ClearPixelData();
    }
  }

  if (this->newRgbPointCloud.ConnectionCount() > 0u &&
      !HasActiveDepthRenderPass(this->depthTexture) &&
      !HasActiveColorRenderPass(this->depthTexture))
  {
    this->SynthesizeRgbPointCloud(w, h, depthPtr, rgbPtr, rgbStride, rgbChannels);
  }
  else
  {
    this->rgbPointCloud.clear();
  }

  this->pendingBatchHasRgb = hasRgb;
  this->hasPendingBatchResult = true;
}

void RemoteDepthCamera::ApplyBatchResultMutable(
    remote::SensorResultItem &_result)
{
  this->renderPassesApplied = false;
  const uint32_t w = _result.width > 0 ? _result.width : this->ImageWidth();
  const uint32_t h = _result.height > 0 ? _result.height : this->ImageHeight();
  const size_t n = static_cast<size_t>(w) * h;

  const float *depthPtr = nullptr;
  remote::SensorBufferView depthView;
  if (_result.depth_buf.IsExternal() &&
      this->AcquireExternalPlane(remote::SensorPlane::Depth, _result.depth_buf) &&
      this->ExternalPlaneData(remote::SensorPlane::Depth, &depthView) != nullptr)
  {
    const uint32_t tightRow = w * static_cast<uint32_t>(sizeof(float));
    if ((depthView.stride_bytes == 0 || depthView.stride_bytes == tightRow) &&
        depthView.byte_length >= n * sizeof(float))
    {
      this->depthUsesExternal = true;
      depthPtr = reinterpret_cast<const float *>(depthView.data);
    }
    else if (depthView.stride_bytes > tightRow &&
             static_cast<uint64_t>(depthView.stride_bytes) * h <=
                 depthView.byte_length)
    {
      this->depthUsesExternal = false;
      this->depthImage.resize(n);
      for (uint32_t y = 0; y < h; ++y)
      {
        std::memcpy(
            this->depthImage.data() + static_cast<size_t>(y) * w,
            depthView.data + static_cast<size_t>(y) * depthView.stride_bytes,
            tightRow);
      }
      depthPtr = this->depthImage.data();
    }
    else
    {
      this->depthUsesExternal = false;
      this->depthImage.assign(n, math::INF_F);
      depthPtr = this->depthImage.data();
    }
  }
  else
  {
    this->ClearExternalPlane(remote::SensorPlane::Depth);
    this->depthUsesExternal = false;
    if (_result.depth_data.size() >= n)
    {
      this->depthImage.swap(_result.depth_data);
      if (this->depthImage.size() > n)
        this->depthImage.resize(n);
    }
    else
    {
      this->depthImage.assign(n, math::INF_F);
    }
    depthPtr = this->depthImage.data();
  }

  const uint8_t *rgbPtr = nullptr;
  uint32_t rgbStride = 0;
  uint32_t rgbChannels = 3u;
  bool hasRgb = false;
  remote::SensorBufferView rgbView;
  if (_result.rgb_buf.IsExternal() &&
      this->AcquireExternalPlane(remote::SensorPlane::Rgb, _result.rgb_buf) &&
      this->ExternalPlaneData(remote::SensorPlane::Rgb, &rgbView) != nullptr)
  {
    const PixelFormat srcFmt = ResolveExternalPixelFormat(rgbView);
    rgbChannels = (srcFmt == PF_R8G8B8A8) ? 4u : 3u;
    rgbStride = (rgbView.stride_bytes >= w * rgbChannels)
        ? rgbView.stride_bytes : (w * rgbChannels);
    if (static_cast<uint64_t>(rgbStride) * h <= rgbView.byte_length)
    {
      this->rgbUsesExternal = true;
      rgbPtr = rgbView.data;
      hasRgb = true;
    }
    else
    {
      this->rgbUsesExternal = false;
    }
  }
  else
  {
    this->ClearExternalPlane(remote::SensorPlane::Rgb);
    this->rgbUsesExternal = false;
    hasRgb = (_result.rgb_data.size() >= n * 3u);
    if (this->depthTexture && hasRgb)
    {
      this->depthTexture->SwapPixelData(_result.rgb_data, w, h, PF_R8G8B8);
      rgbPtr = this->depthTexture->PixelData().data();
      rgbStride = w * 3u;
      rgbChannels = 3u;
    }
    else if (this->depthTexture && !hasRgb)
    {
      this->depthTexture->ClearPixelData();
    }
  }

  if (this->newRgbPointCloud.ConnectionCount() > 0u &&
      !HasActiveDepthRenderPass(this->depthTexture) &&
      !HasActiveColorRenderPass(this->depthTexture))
  {
    this->SynthesizeRgbPointCloud(w, h, depthPtr, rgbPtr, rgbStride, rgbChannels);
  }
  else
  {
    this->rgbPointCloud.clear();
  }

  this->pendingBatchHasRgb = hasRgb;
  this->hasPendingBatchResult = true;
}

//////////////////////////////////////////////////
// RemoteGpuRays
//////////////////////////////////////////////////
RemoteGpuRays::RemoteGpuRays()
{
  this->channels = 3u;
}

RemoteGpuRays::~RemoteGpuRays()
{
  this->Destroy();
}

void RemoteGpuRays::Init()
{
  BaseGpuRays<RemoteSensor>::Init();
  auto baseRt = this->scene->CreateRenderTexture();
  this->renderTexture = std::dynamic_pointer_cast<RemoteRenderTexture>(baseRt);
  this->channels = 3u;
  this->MarkSensorDirty();
}

RenderTargetPtr RemoteGpuRays::RenderTarget() const
{
  return this->renderTexture;
}

void RemoteGpuRays::SetRayCount(int _samples)
{
  BaseGpuRays<RemoteSensor>::SetRayCount(_samples);
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetVerticalRayCount(int _samples)
{
  BaseGpuRays<RemoteSensor>::SetVerticalRayCount(_samples);
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetAngleMin(double _angle)
{
  BaseGpuRays<RemoteSensor>::SetAngleMin(_angle);
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetAngleMax(double _angle)
{
  BaseGpuRays<RemoteSensor>::SetAngleMax(_angle);
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetVerticalAngleMin(const double _angle)
{
  BaseGpuRays<RemoteSensor>::SetVerticalAngleMin(_angle);
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetVerticalAngleMax(const double _angle)
{
  BaseGpuRays<RemoteSensor>::SetVerticalAngleMax(_angle);
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetNearClipPlane(const double _near)
{
  BaseGpuRays<RemoteSensor>::SetNearClipPlane(_near);
  if (this->clamping)
    this->dataMinVal = static_cast<float>(this->NearClipPlane());
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetFarClipPlane(const double _far)
{
  BaseGpuRays<RemoteSensor>::SetFarClipPlane(_far);
  if (this->clamping)
    this->dataMaxVal = static_cast<float>(this->FarClipPlane());
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetHorizontalResolution(double _resolution)
{
  BaseGpuRays<RemoteSensor>::SetHorizontalResolution(_resolution);
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetVerticalResolution(double _resolution)
{
  BaseGpuRays<RemoteSensor>::SetVerticalResolution(_resolution);
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetRayTable(const remote::RayTableSpec &_rayTable)
{
  this->rayTable = _rayTable;
  this->hasRayTable = (_rayTable.ray_count > 0);
  this->MarkSensorDirty();
}

void RemoteGpuRays::ClearRayTable()
{
  this->rayTable = remote::RayTableSpec{};
  this->hasRayTable = false;
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetRequestSemanticIds(bool _enable)
{
  this->requestSemanticIds = _enable;
  this->MarkSensorDirty();
}

void RemoteGpuRays::PreRender()
{
  BaseGpuRays<RemoteSensor>::PreRender();
}

void RemoteGpuRays::Render()
{
  if (!this->hasPendingBatchResult && this->scene)
    this->scene->ExecuteSingleSensor(this);
}

void RemoteGpuRays::PostRender()
{
  BaseGpuRays<RemoteSensor>::PostRender();
  this->hasPendingBatchResult = false;
  const unsigned int hCount = static_cast<unsigned int>(std::max(1, this->RangeCount()));
  const unsigned int vCount = static_cast<unsigned int>(std::max(1, this->VerticalRangeCount()));
  const size_t expected = static_cast<size_t>(hCount) * vCount * this->channels;

  if (this->newGpuRaysFrame.ConnectionCount() > 0u)
  {
    remote::RemoteSensorBufferLease lease;
    if (this->scanUsesExternal &&
        this->LatestExternalBuffer(remote::SensorPlane::Depth, lease) &&
        lease.ByteLength() >= expected * sizeof(float))
    {
      this->newGpuRaysFrame(
          reinterpret_cast<const float *>(lease.Data()),
          hCount, vCount, this->channels, "PF_FLOAT32_RGB");
      return;
    }
    if (this->scanBuffer.size() < expected)
      this->scanBuffer.assign(expected, math::INF_F);
    this->newGpuRaysFrame(
        this->scanBuffer.data(), hCount, vCount,
        this->channels, "PF_FLOAT32_RGB");
  }
}

void RemoteGpuRays::Destroy()
{
  this->scanUsesExternal = false;
  if (this->renderTexture)
  {
    this->renderTexture->Destroy();
    this->renderTexture.reset();
  }
  BaseGpuRays<RemoteSensor>::Destroy();
}

const float *RemoteGpuRays::Data() const
{
  if (this->scanUsesExternal)
  {
    if (const uint8_t *p = this->ExternalPlaneData(remote::SensorPlane::Depth))
      return reinterpret_cast<const float *>(p);
  }
  return this->scanBuffer.empty() ? nullptr : this->scanBuffer.data();
}

void RemoteGpuRays::Copy(float *_dataDest)
{
  if (!_dataDest)
    return;
  if (this->scanUsesExternal)
  {
    const unsigned int hCount =
        static_cast<unsigned int>(std::max(1, this->RangeCount()));
    const unsigned int vCount =
        static_cast<unsigned int>(std::max(1, this->VerticalRangeCount()));
    const size_t expectedBytes =
        static_cast<size_t>(hCount) * vCount * this->channels * sizeof(float);
    remote::RemoteSensorBufferLease lease;
    if (this->LatestExternalBuffer(remote::SensorPlane::Depth, lease) &&
        lease.ByteLength() >= expectedBytes)
    {
      std::memcpy(_dataDest, lease.Data(), expectedBytes);
      return;
    }
  }
  if (this->scanBuffer.empty())
    return;
  std::memcpy(
      _dataDest, this->scanBuffer.data(),
      this->scanBuffer.size() * sizeof(float));
}

common::ConnectionPtr RemoteGpuRays::ConnectNewGpuRaysFrame(
    std::function<void(const float *_frame, unsigned int _width,
    unsigned int _height, unsigned int _depth,
    const std::string &_format)> _subscriber)
{
  return this->newGpuRaysFrame.Connect(_subscriber);
}

remote::SensorUpsert RemoteGpuRays::ToSensorUpsert() const
{
  remote::SensorUpsert out = RemoteSensor::ToSensorUpsert();
  out.kind = remote::SensorKind::GpuRays;
  out.h_count = static_cast<uint32_t>(std::max(1, this->RangeCount()));
  out.v_count = static_cast<uint32_t>(std::max(1, this->VerticalRangeCount()));
  out.width = out.h_count;
  out.height = out.v_count;
  out.h_angle_min = this->AngleMin().Radian();
  out.h_angle_max = this->AngleMax().Radian();
  out.v_angle_min = this->VerticalAngleMin().Radian();
  out.v_angle_max = this->VerticalAngleMax().Radian();
  out.range_min = this->NearClipPlane();
  out.range_max = this->FarClipPlane();
  out.near_clip = this->NearClipPlane();
  out.far_clip = this->FarClipPlane();
  out.output_mask = remote::kSensorOutDepth | remote::kSensorOutIntensity;
  if (this->requestSemanticIds)
    out.output_mask |= remote::kSensorOutSemanticId;
  out.has_ray_table = this->hasRayTable;
  if (this->hasRayTable)
  {
    out.ray_table = this->rayTable;
    if (this->rayTable.ray_count > 0u &&
        static_cast<uint64_t>(out.h_count) * out.v_count !=
            this->rayTable.ray_count)
    {
      out.width = this->rayTable.ray_count;
      out.height = 1u;
    }
    if (this->rayTable.max_returns > 1u)
      out.output_mask |= remote::kSensorOutReturnIndex;
  }
  return out;
}

remote::SensorTriggerItem RemoteGpuRays::ToTriggerItem() const
{
  remote::SensorTriggerItem item = RemoteSensor::ToTriggerItem();
  item.width = static_cast<uint32_t>(std::max(1, this->RangeCount()));
  item.height = static_cast<uint32_t>(std::max(1, this->VerticalRangeCount()));
  item.output_mask = remote::kSensorOutDepth | remote::kSensorOutIntensity;
  if (this->requestSemanticIds)
    item.output_mask |= remote::kSensorOutSemanticId;
  if (this->hasRayTable)
  {
    if (this->rayTable.ray_count > 0u &&
        static_cast<uint64_t>(item.width) * item.height !=
            this->rayTable.ray_count)
    {
      item.width = this->rayTable.ray_count;
      item.height = 1u;
    }
    if (this->rayTable.max_returns > 1u)
      item.output_mask |= remote::kSensorOutReturnIndex;
  }
  return item;
}

void RemoteGpuRays::PopulateGpuRaysScan(
    const remote::SensorResultItem &_result)
{
  const uint32_t hCount = _result.width > 0
      ? _result.width : static_cast<uint32_t>(std::max(1, this->RangeCount()));
  const uint32_t vCount = _result.height > 0
      ? _result.height : static_cast<uint32_t>(std::max(1, this->VerticalRangeCount()));
  const size_t n = static_cast<size_t>(hCount) * vCount;

  const float *depthPtr = _result.depth_data.data();
  size_t depthN = _result.depth_data.size();
  bool depthIsInterleavedRgb = false;
  remote::SensorBufferView depthView;
  if (_result.depth_buf.IsExternal() &&
      this->AcquireExternalPlane(remote::SensorPlane::Depth, _result.depth_buf) &&
      this->ExternalPlaneData(remote::SensorPlane::Depth, &depthView) != nullptr)
  {
    if (depthView.pixel_format == static_cast<uint32_t>(PF_FLOAT32_RGB) &&
        depthView.byte_length >= n * 3u * sizeof(float))
    {
      depthIsInterleavedRgb = true;
      depthPtr = reinterpret_cast<const float *>(depthView.data);
      depthN = n;
    }
    else
    {
      depthPtr = reinterpret_cast<const float *>(depthView.data);
      depthN = static_cast<size_t>(depthView.byte_length / sizeof(float));
    }
  }
  else
  {
    this->ClearExternalPlane(remote::SensorPlane::Depth);
  }

  // Zero-copy fast path: renderer already wrote interleaved PF_FLOAT32_RGB
  // ([range, intensity, 0]) straight into the external ring slot and no
  // client-side range clamping is active.
  if (depthIsInterleavedRgb && !this->clamping)
  {
    this->ClearExternalPlane(remote::SensorPlane::Intensity);
    this->scanUsesExternal = true;
    return;
  }

  this->scanUsesExternal = false;
  this->scanBuffer.resize(n * 3u);
  float *dst = this->scanBuffer.data();

  if (depthIsInterleavedRgb)
  {
    // Clamping active on interleaved external buffer
    this->ClearExternalPlane(remote::SensorPlane::Intensity);
    const float minV = this->dataMinVal;
    const float maxV = this->dataMaxVal;
    for (size_t i = 0; i < n; ++i)
    {
      float range = depthPtr[i * 3u];
      if (range < minV) range = minV;
      if (range > maxV) range = maxV;
      dst[0] = range;
      dst[1] = depthPtr[i * 3u + 1u];
      dst[2] = depthPtr[i * 3u + 2u];
      dst += 3;
    }
    return;
  }

  const float *intPtr = _result.intensity_data.data();
  size_t intN = _result.intensity_data.size();
  remote::SensorBufferView intView;
  if (_result.intensity_buf.IsExternal() &&
      this->AcquireExternalPlane(
          remote::SensorPlane::Intensity, _result.intensity_buf) &&
      this->ExternalPlaneData(remote::SensorPlane::Intensity, &intView) != nullptr)
  {
    intPtr = reinterpret_cast<const float *>(intView.data);
    intN = static_cast<size_t>(intView.byte_length / sizeof(float));
  }
  else
  {
    this->ClearExternalPlane(remote::SensorPlane::Intensity);
  }

  const bool doClamp = this->clamping;
  const float minV = this->dataMinVal;
  const float maxV = this->dataMaxVal;

  if (!doClamp && depthN >= n && intN >= n)
  {
    size_t i = 0;
#if defined(__aarch64__)
    const float32x4_t zero = vdupq_n_f32(0.0f);
    for (; i + 4u <= n; i += 4u)
    {
      const float32x4x3_t packed = {
          {vld1q_f32(depthPtr + i), vld1q_f32(intPtr + i), zero}};
      vst3q_f32(dst, packed);
      dst += 12;
    }
#endif
    for (; i < n; ++i)
    {
      dst[0] = depthPtr[i];
      dst[1] = intPtr[i];
      dst[2] = 0.0f;
      dst += 3;
    }
  }
  else if (!doClamp && depthN >= n && intN == 0u)
  {
    size_t i = 0;
#if defined(__aarch64__)
    const float32x4_t zero = vdupq_n_f32(0.0f);
    for (; i + 4u <= n; i += 4u)
    {
      const float32x4x3_t packed = {{vld1q_f32(depthPtr + i), zero, zero}};
      vst3q_f32(dst, packed);
      dst += 12;
    }
#endif
    for (; i < n; ++i)
    {
      dst[0] = depthPtr[i];
      dst[1] = 0.0f;
      dst[2] = 0.0f;
      dst += 3;
    }
  }
  else
  {
    for (size_t i = 0; i < n; ++i)
    {
      float range = (i < depthN) ? depthPtr[i] : math::INF_F;
      if (doClamp)
      {
        if (range < minV) range = minV;
        if (range > maxV) range = maxV;
      }
      dst[0] = range;
      dst[1] = (i < intN) ? intPtr[i] : 0.0f;
      dst[2] = 0.0f;
      dst += 3;
    }
  }
}

void RemoteGpuRays::ApplyBatchResult(const remote::SensorResultItem &_result)
{
  this->PopulateGpuRaysScan(_result);

  remote::SensorBufferView semView;
  if (_result.semantic_buf.IsExternal() &&
      this->AcquireExternalPlane(
          remote::SensorPlane::Semantic, _result.semantic_buf) &&
      this->ExternalPlaneData(remote::SensorPlane::Semantic, &semView) != nullptr)
  {
    const size_t semN =
        static_cast<size_t>(semView.byte_length / sizeof(uint32_t));
    this->lastSemanticIds.resize(semN);
    if (semN > 0)
    {
      std::memcpy(
          this->lastSemanticIds.data(), semView.data, semN * sizeof(uint32_t));
    }
  }
  else
  {
    this->ClearExternalPlane(remote::SensorPlane::Semantic);
    this->lastSemanticIds = _result.semantic_id_data;
  }
  this->lastReturnIndices = _result.return_index_data;
  this->hasPendingBatchResult = true;
}

void RemoteGpuRays::ApplyBatchResultMutable(remote::SensorResultItem &_result)
{
  this->PopulateGpuRaysScan(_result);

  remote::SensorBufferView semView;
  if (_result.semantic_buf.IsExternal() &&
      this->AcquireExternalPlane(
          remote::SensorPlane::Semantic, _result.semantic_buf) &&
      this->ExternalPlaneData(remote::SensorPlane::Semantic, &semView) != nullptr)
  {
    const size_t semN =
        static_cast<size_t>(semView.byte_length / sizeof(uint32_t));
    this->lastSemanticIds.resize(semN);
    if (semN > 0)
    {
      std::memcpy(
          this->lastSemanticIds.data(), semView.data, semN * sizeof(uint32_t));
    }
  }
  else
  {
    this->ClearExternalPlane(remote::SensorPlane::Semantic);
    this->lastSemanticIds.swap(_result.semantic_id_data);
  }
  this->lastReturnIndices.swap(_result.return_index_data);
  this->hasPendingBatchResult = true;
}

//////////////////////////////////////////////////
// RemoteThermalCamera
//////////////////////////////////////////////////
RemoteThermalCamera::RemoteThermalCamera() = default;
RemoteThermalCamera::~RemoteThermalCamera() { this->Destroy(); }

void RemoteThermalCamera::Init()
{
  BaseThermalCamera<RemoteSensor>::Init();
  auto baseRt = this->scene->CreateRenderTexture();
  this->thermalTexture = std::dynamic_pointer_cast<RemoteRenderTexture>(baseRt);
  this->Reset();
  this->SetImageFormat(PF_L16);
  this->MarkSensorDirty();
}

RenderTargetPtr RemoteThermalCamera::RenderTarget() const
{
  return this->thermalTexture;
}

void RemoteThermalCamera::SetImageWidth(const unsigned int _width)
{
  BaseThermalCamera<RemoteSensor>::SetImageWidth(_width);
  this->MarkSensorDirty();
}

void RemoteThermalCamera::SetImageHeight(const unsigned int _height)
{
  BaseThermalCamera<RemoteSensor>::SetImageHeight(_height);
  this->MarkSensorDirty();
}

void RemoteThermalCamera::SetImageFormat(
    PixelFormat _format, bool _reinterpretable)
{
  BaseThermalCamera<RemoteSensor>::SetImageFormat(_format, _reinterpretable);
  this->MarkSensorDirty();
}

void RemoteThermalCamera::SetHFOV(const math::Angle &_hfov)
{
  BaseThermalCamera<RemoteSensor>::SetHFOV(_hfov);
  this->MarkSensorDirty();
}

void RemoteThermalCamera::SetAspectRatio(const double _ratio)
{
  BaseThermalCamera<RemoteSensor>::SetAspectRatio(_ratio);
  this->MarkSensorDirty();
}

void RemoteThermalCamera::SetAntiAliasing(const unsigned int _aa)
{
  BaseThermalCamera<RemoteSensor>::SetAntiAliasing(_aa);
  this->MarkSensorDirty();
}

void RemoteThermalCamera::SetNearClipPlane(const double _near)
{
  BaseThermalCamera<RemoteSensor>::SetNearClipPlane(_near);
  this->MarkSensorDirty();
}

void RemoteThermalCamera::SetFarClipPlane(const double _far)
{
  BaseThermalCamera<RemoteSensor>::SetFarClipPlane(_far);
  this->MarkSensorDirty();
}

void RemoteThermalCamera::SetProjectionType(CameraProjectionType _type)
{
  BaseThermalCamera<RemoteSensor>::SetProjectionType(_type);
  this->customProjectionMatrix = false;
  this->MarkSensorDirty();
}

void RemoteThermalCamera::SetProjectionMatrix(const math::Matrix4d &_matrix)
{
  BaseThermalCamera<RemoteSensor>::SetProjectionMatrix(_matrix);
  this->customProjectionMatrix = true;
  this->MarkSensorDirty();
}

math::Matrix4d RemoteThermalCamera::ProjectionMatrix() const
{
  if (this->customProjectionMatrix)
    return this->projectionMatrix;
  return BaseThermalCamera<RemoteSensor>::ProjectionMatrix();
}

void RemoteThermalCamera::SetAmbientTemperature(float _ambient)
{
  BaseThermalCamera<RemoteSensor>::SetAmbientTemperature(_ambient);
  this->MarkSensorDirty();
}

void RemoteThermalCamera::SetAmbientTemperatureRange(float _range)
{
  BaseThermalCamera<RemoteSensor>::SetAmbientTemperatureRange(_range);
  this->MarkSensorDirty();
}

void RemoteThermalCamera::SetMinTemperature(float _min)
{
  BaseThermalCamera<RemoteSensor>::SetMinTemperature(_min);
  this->MarkSensorDirty();
}

void RemoteThermalCamera::SetMaxTemperature(float _max)
{
  BaseThermalCamera<RemoteSensor>::SetMaxTemperature(_max);
  this->MarkSensorDirty();
}

void RemoteThermalCamera::SetLinearResolution(float _resolution)
{
  BaseThermalCamera<RemoteSensor>::SetLinearResolution(_resolution);
  this->MarkSensorDirty();
}

void RemoteThermalCamera::SetHeatSourceTemperatureRange(float _range)
{
  BaseThermalCamera<RemoteSensor>::SetHeatSourceTemperatureRange(_range);
  this->MarkSensorDirty();
}

void RemoteThermalCamera::PreRender()
{
  BaseThermalCamera<RemoteSensor>::PreRender();
}

void RemoteThermalCamera::Render()
{
  if (!this->hasPendingBatchResult && this->scene)
    this->scene->ExecuteSingleSensor(this);
}

void RemoteThermalCamera::PostRender()
{
  BaseThermalCamera<RemoteSensor>::PostRender();
  this->hasPendingBatchResult = false;
  const unsigned int w = this->ImageWidth();
  const unsigned int h = this->ImageHeight();
  const size_t n = static_cast<size_t>(w) * h;

  if (!this->renderPassesApplied &&
      HasActiveThermalRenderPass(this->thermalTexture) && n > 0u)
  {
    if (this->thermalUsesExternal)
    {
      remote::RemoteSensorBufferLease lease;
      if (this->LatestExternalBuffer(remote::SensorPlane::Thermal, lease) &&
          lease.ByteLength() >= n * sizeof(uint16_t))
      {
        this->thermalBuffer.resize(n);
        std::memcpy(
            this->thermalBuffer.data(), lease.Data(), n * sizeof(uint16_t));
      }
      lease.Release();
      this->ClearExternalPlane(remote::SensorPlane::Thermal);
      this->thermalUsesExternal = false;
    }
    if (this->thermalBuffer.size() < n)
      this->thermalBuffer.assign(n, 0u);
    auto self = std::dynamic_pointer_cast<Camera>(this->shared_from_this());
    ApplyThermalRenderPasses(
        self, this->thermalTexture, this->thermalBuffer.data(),
        w, h, this->ImageFormat());
    this->renderPassesApplied = true;
  }

  if (this->newThermalFrame.ConnectionCount() == 0u)
    return;
  remote::RemoteSensorBufferLease lease;
  if (this->thermalUsesExternal &&
      this->LatestExternalBuffer(remote::SensorPlane::Thermal, lease) &&
      lease.ByteLength() >= static_cast<uint64_t>(w) * h * sizeof(uint16_t))
  {
    this->newThermalFrame(
        reinterpret_cast<const uint16_t *>(lease.Data()),
        w, h, 1u, PixelUtil::Name(this->ImageFormat()));
    return;
  }
  if (this->thermalBuffer.size() < n)
    this->thermalBuffer.assign(n, 0u);
  this->newThermalFrame(
      this->thermalBuffer.data(), w, h, 1u, PixelUtil::Name(this->ImageFormat()));
}

void RemoteThermalCamera::Destroy()
{
  this->thermalUsesExternal = false;
  if (this->thermalTexture)
  {
    this->thermalTexture->Destroy();
    this->thermalTexture.reset();
  }
  BaseThermalCamera<RemoteSensor>::Destroy();
}

common::ConnectionPtr RemoteThermalCamera::ConnectNewThermalFrame(
    std::function<void(const uint16_t *, unsigned int, unsigned int,
    unsigned int, const std::string &)> _subscriber)
{
  return this->newThermalFrame.Connect(_subscriber);
}

remote::SensorUpsert RemoteThermalCamera::ToSensorUpsert() const
{
  remote::SensorUpsert out = RemoteSensor::ToSensorUpsert();
  out.kind = remote::SensorKind::ThermalCamera;
  out.width = this->ImageWidth();
  out.height = this->ImageHeight();
  out.pixel_format = static_cast<uint32_t>(this->ImageFormat());
  out.hfov = this->HFOV().Radian();
  out.near_clip = this->NearClipPlane();
  out.far_clip = this->FarClipPlane();
  out.thermal_min_temp = this->minTemp;
  out.thermal_max_temp = this->maxTemp;
  out.thermal_resolution = this->resolution;
  out.ambient_temp = this->ambient;
  out.output_mask = remote::kSensorOutThermal;
  out.is_orthographic =
      (this->ProjectionType() == CameraProjectionType::CPT_ORTHOGRAPHIC);
  UpsertProperty(out.properties, remote::PropertyKV::Float(
      remote::props::kThermalAmbientRange, this->ambientRange));
  UpsertProperty(out.properties, remote::PropertyKV::Float(
      remote::props::kThermalHeatSourceRange, this->heatSourceTempRange));
  AppendCameraCommonProps(
      this, this->scene.get(), this->customProjectionMatrix,
      this->projectionMatrix, out);
  return out;
}

remote::SensorTriggerItem RemoteThermalCamera::ToTriggerItem() const
{
  remote::SensorTriggerItem item = RemoteSensor::ToTriggerItem();
  item.width = this->ImageWidth();
  item.height = this->ImageHeight();
  item.output_mask = remote::kSensorOutThermal;
  return item;
}

void RemoteThermalCamera::ApplyBatchResult(
    const remote::SensorResultItem &_result)
{
  this->renderPassesApplied = false;
  const uint32_t w = _result.width > 0 ? _result.width : this->ImageWidth();
  const uint32_t h = _result.height > 0 ? _result.height : this->ImageHeight();
  const size_t n = static_cast<size_t>(w) * h;
  remote::SensorBufferView thView;
  if (_result.thermal_buf.IsExternal() &&
      this->AcquireExternalPlane(
          remote::SensorPlane::Thermal, _result.thermal_buf) &&
      this->ExternalPlaneData(remote::SensorPlane::Thermal, &thView) != nullptr)
  {
    const uint32_t tightRow = w * static_cast<uint32_t>(sizeof(uint16_t));
    const bool isPacked1ByteL8 =
        (thView.pixel_format == static_cast<uint32_t>(PF_L8)) &&
        (thView.byte_length >= n) &&
        (thView.byte_length < static_cast<uint64_t>(n) * sizeof(uint16_t) ||
         (thView.stride_bytes > 0u && thView.stride_bytes < tightRow));
    if (isPacked1ByteL8)
    {
      // External buffer is genuinely 1-byte/px L8; widen to uint16_t [0..255]
      // for ThermalCameraSensor::OnNewThermalFrame(const uint16_t *).
      const uint32_t srcStride =
          (thView.stride_bytes >= w) ? thView.stride_bytes : w;
      this->thermalUsesExternal = false;
      this->thermalBuffer.resize(n);
      if (static_cast<uint64_t>(srcStride) * h <= thView.byte_length)
      {
        for (uint32_t y = 0; y < h; ++y)
        {
          const uint8_t *row = thView.data + static_cast<size_t>(y) * srcStride;
          uint16_t *dst = this->thermalBuffer.data() + static_cast<size_t>(y) * w;
          for (uint32_t x = 0; x < w; ++x)
            dst[x] = static_cast<uint16_t>(row[x]);
        }
      }
      this->ClearExternalPlane(remote::SensorPlane::Thermal);
      this->hasPendingBatchResult = true;
      return;
    }

    if ((thView.stride_bytes == 0 || thView.stride_bytes == tightRow) &&
        thView.byte_length >= static_cast<uint64_t>(w) * h * sizeof(uint16_t))
    {
      this->thermalUsesExternal = true;
    }
    else if (thView.stride_bytes > tightRow &&
             static_cast<uint64_t>(thView.stride_bytes) * h <= thView.byte_length)
    {
      this->thermalUsesExternal = false;
      this->thermalBuffer.resize(n);
      for (uint32_t y = 0; y < h; ++y)
      {
        std::memcpy(
            this->thermalBuffer.data() + static_cast<size_t>(y) * w,
            thView.data + static_cast<size_t>(y) * thView.stride_bytes,
            tightRow);
      }
    }
    else
    {
      this->thermalUsesExternal = false;
    }
    this->hasPendingBatchResult = true;
    return;
  }
  this->ClearExternalPlane(remote::SensorPlane::Thermal);
  this->thermalUsesExternal = false;
  this->thermalBuffer = _result.thermal_data;
  if (this->ImageFormat() == PF_L8)
  {
    for (uint16_t &v : this->thermalBuffer)
    {
      if (v > 255u)
        v = 255u;
    }
  }
  this->hasPendingBatchResult = true;
}

void RemoteThermalCamera::ApplyBatchResultMutable(
    remote::SensorResultItem &_result)
{
  if (_result.thermal_buf.IsExternal())
  {
    this->ApplyBatchResult(_result);
    return;
  }
  this->renderPassesApplied = false;
  this->ClearExternalPlane(remote::SensorPlane::Thermal);
  this->thermalUsesExternal = false;
  this->thermalBuffer.swap(_result.thermal_data);
  if (this->ImageFormat() == PF_L8)
  {
    for (uint16_t &v : this->thermalBuffer)
    {
      if (v > 255u)
        v = 255u;
    }
  }
  this->hasPendingBatchResult = true;
}

//////////////////////////////////////////////////
// RemoteSegmentationCamera
//////////////////////////////////////////////////
RemoteSegmentationCamera::RemoteSegmentationCamera() = default;
RemoteSegmentationCamera::~RemoteSegmentationCamera() { this->Destroy(); }

void RemoteSegmentationCamera::Init()
{
  BaseSegmentationCamera<RemoteSensor>::Init();
  auto baseRt = this->scene->CreateRenderTexture();
  this->segTexture = std::dynamic_pointer_cast<RemoteRenderTexture>(baseRt);
  this->Reset();
  this->SetImageFormat(PF_R8G8B8);
  this->MarkSensorDirty();
}

RenderTargetPtr RemoteSegmentationCamera::RenderTarget() const
{
  return this->segTexture;
}

void RemoteSegmentationCamera::CreateSegmentationTexture()
{
  this->MarkSensorDirty();
}

uint8_t *RemoteSegmentationCamera::SegmentationData() const
{
  if (this->segUsesExternalRgb)
  {
    if (const uint8_t *p = this->ExternalPlaneData(remote::SensorPlane::Rgb))
      return const_cast<uint8_t *>(p);
  }
  return this->segBuffer.empty()
      ? nullptr : const_cast<uint8_t *>(this->segBuffer.data());
}

void RemoteSegmentationCamera::SetImageWidth(const unsigned int _width)
{
  BaseSegmentationCamera<RemoteSensor>::SetImageWidth(_width);
  this->MarkSensorDirty();
}

void RemoteSegmentationCamera::SetImageHeight(const unsigned int _height)
{
  BaseSegmentationCamera<RemoteSensor>::SetImageHeight(_height);
  this->MarkSensorDirty();
}

void RemoteSegmentationCamera::SetImageFormat(
    PixelFormat _format, bool _reinterpretable)
{
  BaseSegmentationCamera<RemoteSensor>::SetImageFormat(
      _format, _reinterpretable);
  this->MarkSensorDirty();
}

void RemoteSegmentationCamera::SetHFOV(const math::Angle &_hfov)
{
  BaseSegmentationCamera<RemoteSensor>::SetHFOV(_hfov);
  this->MarkSensorDirty();
}

void RemoteSegmentationCamera::SetAspectRatio(const double _ratio)
{
  BaseSegmentationCamera<RemoteSensor>::SetAspectRatio(_ratio);
  this->MarkSensorDirty();
}

void RemoteSegmentationCamera::SetAntiAliasing(const unsigned int _aa)
{
  BaseSegmentationCamera<RemoteSensor>::SetAntiAliasing(_aa);
  this->MarkSensorDirty();
}

void RemoteSegmentationCamera::SetNearClipPlane(const double _near)
{
  BaseSegmentationCamera<RemoteSensor>::SetNearClipPlane(_near);
  this->MarkSensorDirty();
}

void RemoteSegmentationCamera::SetFarClipPlane(const double _far)
{
  BaseSegmentationCamera<RemoteSensor>::SetFarClipPlane(_far);
  this->MarkSensorDirty();
}

void RemoteSegmentationCamera::SetProjectionType(CameraProjectionType _type)
{
  BaseSegmentationCamera<RemoteSensor>::SetProjectionType(_type);
  this->customProjectionMatrix = false;
  this->MarkSensorDirty();
}

void RemoteSegmentationCamera::SetProjectionMatrix(
    const math::Matrix4d &_matrix)
{
  BaseSegmentationCamera<RemoteSensor>::SetProjectionMatrix(_matrix);
  this->customProjectionMatrix = true;
  this->MarkSensorDirty();
}

math::Matrix4d RemoteSegmentationCamera::ProjectionMatrix() const
{
  if (this->customProjectionMatrix)
    return this->projectionMatrix;
  return BaseSegmentationCamera<RemoteSensor>::ProjectionMatrix();
}

void RemoteSegmentationCamera::SetSegmentationType(SegmentationType _type)
{
  BaseSegmentationCamera<RemoteSensor>::SetSegmentationType(_type);
  this->MarkSensorDirty();
}

void RemoteSegmentationCamera::EnableColoredMap(bool _enable)
{
  BaseSegmentationCamera<RemoteSensor>::EnableColoredMap(_enable);
  this->MarkSensorDirty();
}

void RemoteSegmentationCamera::SetBackgroundColor(const math::Color &_color)
{
  BaseSegmentationCamera<RemoteSensor>::SetBackgroundColor(_color);
  this->MarkSensorDirty();
}

void RemoteSegmentationCamera::SetBackgroundLabel(int _label)
{
  BaseSegmentationCamera<RemoteSensor>::SetBackgroundLabel(_label);
  const float c = static_cast<float>(std::clamp(_label, 0, 255)) / 255.0f;
  BaseSegmentationCamera<RemoteSensor>::SetBackgroundColor(
      math::Color(c, c, c, 1.0f));
  this->MarkSensorDirty();
}

void RemoteSegmentationCamera::LabelMapFromColoredBuffer(
    uint8_t *_labelBuffer) const
{
  if (!_labelBuffer || !this->isColoredMap)
    return;
  const size_t n =
      static_cast<size_t>(this->ImageWidth()) * this->ImageHeight();
  if (n == 0u)
    return;

  const uint8_t bg =
      static_cast<uint8_t>(std::clamp(this->backgroundLabel, 0, 255));

  remote::RemoteSensorBufferLease semLease;
  if (this->segUsesExternalSemantic &&
      this->LatestExternalBuffer(remote::SensorPlane::Semantic, semLease) &&
      semLease.ByteLength() >= sizeof(uint32_t))
  {
    std::memset(_labelBuffer, bg, n * 3u);
    const size_t semN =
        static_cast<size_t>(semLease.ByteLength() / sizeof(uint32_t));
    EncodeLabelMapFromSemanticIds(
        reinterpret_cast<const uint32_t *>(semLease.Data()),
        std::min(n, semN), this->type, this->backgroundLabel, _labelBuffer);
    return;
  }

  if (!this->lastSemanticIds.empty())
  {
    std::memset(_labelBuffer, bg, n * 3u);
    EncodeLabelMapFromSemanticIds(
        this->lastSemanticIds.data(),
        std::min(n, this->lastSemanticIds.size()),
        this->type, this->backgroundLabel, _labelBuffer);
    return;
  }

  // Fallback for legacy backends that only emitted RGB without semantic IDs
  remote::RemoteSensorBufferLease rgbLease;
  if (this->segUsesExternalRgb &&
      this->LatestExternalBuffer(remote::SensorPlane::Rgb, rgbLease))
  {
    const size_t bytes =
        std::min<size_t>(static_cast<size_t>(rgbLease.ByteLength()), n * 3u);
    std::memcpy(_labelBuffer, rgbLease.Data(), bytes);
    return;
  }
  if (!this->segBuffer.empty())
  {
    const size_t bytes = std::min<size_t>(this->segBuffer.size(), n * 3u);
    std::memcpy(_labelBuffer, this->segBuffer.data(), bytes);
  }
}

void RemoteSegmentationCamera::PreRender()
{
  BaseSegmentationCamera<RemoteSensor>::PreRender();
}

void RemoteSegmentationCamera::Render()
{
  if (!this->hasPendingBatchResult && this->scene)
    this->scene->ExecuteSingleSensor(this);
}

void RemoteSegmentationCamera::PostRender()
{
  BaseSegmentationCamera<RemoteSensor>::PostRender();
  this->hasPendingBatchResult = false;
  if (this->newSegmentationFrame.ConnectionCount() == 0u)
    return;
  const unsigned int w = this->ImageWidth();
  const unsigned int h = this->ImageHeight();
  const unsigned int ch = PixelUtil::ChannelCount(this->ImageFormat());
  const size_t expected = static_cast<size_t>(w) * h * ch;
  remote::RemoteSensorBufferLease lease;
  if (this->segUsesExternalRgb &&
      this->LatestExternalBuffer(remote::SensorPlane::Rgb, lease) &&
      lease.ByteLength() >= expected)
  {
    this->newSegmentationFrame(
        lease.Data(), w, h, ch, PixelUtil::Name(this->ImageFormat()));
    return;
  }
  if (this->segBuffer.size() < expected)
    this->segBuffer.assign(expected, 0u);
  this->newSegmentationFrame(
      this->segBuffer.data(), w, h, ch, PixelUtil::Name(this->ImageFormat()));
}

void RemoteSegmentationCamera::Destroy()
{
  this->segUsesExternalRgb = false;
  this->segUsesExternalSemantic = false;
  this->lastSemanticIds.clear();
  if (this->segTexture)
  {
    this->segTexture->Destroy();
    this->segTexture.reset();
  }
  BaseSegmentationCamera<RemoteSensor>::Destroy();
}

common::ConnectionPtr RemoteSegmentationCamera::ConnectNewSegmentationFrame(
    std::function<void(const uint8_t *, unsigned int, unsigned int,
    unsigned int, const std::string &)> _subscriber)
{
  return this->newSegmentationFrame.Connect(_subscriber);
}

remote::SensorUpsert RemoteSegmentationCamera::ToSensorUpsert() const
{
  remote::SensorUpsert out = RemoteSensor::ToSensorUpsert();
  out.kind = remote::SensorKind::SegmentationCamera;
  out.width = this->ImageWidth();
  out.height = this->ImageHeight();
  out.pixel_format = static_cast<uint32_t>(this->ImageFormat());
  out.hfov = this->HFOV().Radian();
  out.near_clip = this->NearClipPlane();
  out.far_clip = this->FarClipPlane();
  out.segmentation_type = static_cast<uint8_t>(this->type);
  out.output_mask = remote::kSensorOutSemanticId |
      (this->isColoredMap ? remote::kSensorOutRgb : 0u);
  out.is_orthographic =
      (this->ProjectionType() == CameraProjectionType::CPT_ORTHOGRAPHIC);
  UpsertProperty(out.properties, remote::PropertyKV::Int64(
      remote::props::kSegBackgroundLabel,
      static_cast<int64_t>(this->backgroundLabel)));
  UpsertProperty(out.properties, remote::PropertyKV::Vec4(
      remote::props::kSegBackgroundColor,
      this->backgroundColor.R(), this->backgroundColor.G(),
      this->backgroundColor.B(), this->backgroundColor.A()));
  UpsertProperty(out.properties, remote::PropertyKV::Bool(
      remote::props::kSegColoredMap, this->isColoredMap));
  AppendCameraCommonProps(
      this, this->scene.get(), this->customProjectionMatrix,
      this->projectionMatrix, out);
  return out;
}

remote::SensorTriggerItem RemoteSegmentationCamera::ToTriggerItem() const
{
  remote::SensorTriggerItem item = RemoteSensor::ToTriggerItem();
  item.width = this->ImageWidth();
  item.height = this->ImageHeight();
  item.output_mask = remote::kSensorOutSemanticId |
      (this->isColoredMap ? remote::kSensorOutRgb : 0u);
  return item;
}

void RemoteSegmentationCamera::ApplyBatchResult(
    const remote::SensorResultItem &_result)
{
  const uint32_t w = _result.width > 0 ? _result.width : this->ImageWidth();
  const uint32_t h = _result.height > 0 ? _result.height : this->ImageHeight();
  const size_t n = static_cast<size_t>(w) * h;

  // 1. Always capture semantic ID plane (external or inline) so
  // LabelMapFromColoredBuffer() is deterministic for both semantic & panoptic.
  const uint32_t *semPtr = nullptr;
  size_t semCount = 0u;
  remote::SensorBufferView semView;
  if (_result.semantic_buf.IsExternal() &&
      this->AcquireExternalPlane(
          remote::SensorPlane::Semantic, _result.semantic_buf) &&
      this->ExternalPlaneData(remote::SensorPlane::Semantic, &semView) != nullptr)
  {
    this->segUsesExternalSemantic = true;
    this->lastSemanticIds.clear();
    semPtr = reinterpret_cast<const uint32_t *>(semView.data);
    semCount = static_cast<size_t>(semView.byte_length / sizeof(uint32_t));
  }
  else
  {
    this->ClearExternalPlane(remote::SensorPlane::Semantic);
    this->segUsesExternalSemantic = false;
    this->lastSemanticIds = _result.semantic_id_data;
    if (!this->lastSemanticIds.empty())
    {
      semPtr = this->lastSemanticIds.data();
      semCount = this->lastSemanticIds.size();
    }
  }

  // 2. Capture RGB plane if colored map is enabled and RGB arrived.
  remote::SensorBufferView rgbView;
  if (this->isColoredMap && _result.rgb_buf.IsExternal() &&
      this->AcquireExternalPlane(remote::SensorPlane::Rgb, _result.rgb_buf) &&
      this->ExternalPlaneData(remote::SensorPlane::Rgb, &rgbView) != nullptr)
  {
    const unsigned int ch = PixelUtil::ChannelCount(this->ImageFormat());
    const uint32_t tightRow = w * ch;
    if ((rgbView.stride_bytes == 0 || rgbView.stride_bytes == tightRow) &&
        rgbView.byte_length >= static_cast<uint64_t>(tightRow) * h)
    {
      this->segUsesExternalRgb = true;
      this->hasPendingBatchResult = true;
      return;
    }
    if (rgbView.stride_bytes > tightRow &&
        static_cast<uint64_t>(rgbView.stride_bytes) * h <= rgbView.byte_length)
    {
      this->segUsesExternalRgb = false;
      this->segBuffer.resize(static_cast<size_t>(tightRow) * h);
      for (uint32_t y = 0; y < h; ++y)
      {
        std::memcpy(
            this->segBuffer.data() + static_cast<size_t>(y) * tightRow,
            rgbView.data + static_cast<size_t>(y) * rgbView.stride_bytes,
            tightRow);
      }
      this->hasPendingBatchResult = true;
      return;
    }
  }

  this->ClearExternalPlane(remote::SensorPlane::Rgb);
  this->segUsesExternalRgb = false;

  if (this->isColoredMap && !_result.rgb_data.empty())
  {
    this->segBuffer = _result.rgb_data;
  }
  else if (semPtr && semCount > 0u)
  {
    const uint8_t bg =
        static_cast<uint8_t>(std::clamp(this->backgroundLabel, 0, 255));
    if (this->isColoredMap)
    {
      SynthesizeColoredMapFromSemanticIds(
          semPtr, std::min(n, semCount), this->type,
          this->backgroundLabel, this->backgroundColor, this->segBuffer);
    }
    else
    {
      this->segBuffer.assign(n * 3u, bg);
      EncodeLabelMapFromSemanticIds(
          semPtr, std::min(n, semCount), this->type,
          this->backgroundLabel, this->segBuffer.data());
    }
  }
  else if (!_result.rgb_data.empty())
  {
    this->segBuffer = _result.rgb_data;
  }
  this->hasPendingBatchResult = true;
}

void RemoteSegmentationCamera::ApplyBatchResultMutable(
    remote::SensorResultItem &_result)
{
  if (_result.rgb_buf.IsExternal() || _result.semantic_buf.IsExternal())
  {
    this->ApplyBatchResult(_result);
    return;
  }
  const uint32_t w = _result.width > 0 ? _result.width : this->ImageWidth();
  const uint32_t h = _result.height > 0 ? _result.height : this->ImageHeight();
  const size_t n = static_cast<size_t>(w) * h;

  this->ClearExternalPlane(remote::SensorPlane::Rgb);
  this->ClearExternalPlane(remote::SensorPlane::Semantic);
  this->segUsesExternalRgb = false;
  this->segUsesExternalSemantic = false;
  this->lastSemanticIds.swap(_result.semantic_id_data);

  if (this->isColoredMap && !_result.rgb_data.empty())
  {
    this->segBuffer.swap(_result.rgb_data);
  }
  else if (!this->lastSemanticIds.empty())
  {
    const uint8_t bg =
        static_cast<uint8_t>(std::clamp(this->backgroundLabel, 0, 255));
    if (this->isColoredMap)
    {
      SynthesizeColoredMapFromSemanticIds(
          this->lastSemanticIds.data(),
          std::min(n, this->lastSemanticIds.size()),
          this->type, this->backgroundLabel, this->backgroundColor,
          this->segBuffer);
    }
    else
    {
      this->segBuffer.assign(n * 3u, bg);
      EncodeLabelMapFromSemanticIds(
          this->lastSemanticIds.data(),
          std::min(n, this->lastSemanticIds.size()),
          this->type, this->backgroundLabel, this->segBuffer.data());
    }
  }
  else if (!_result.rgb_data.empty())
  {
    this->segBuffer.swap(_result.rgb_data);
  }
  this->hasPendingBatchResult = true;
}

//////////////////////////////////////////////////
// RemoteWideAngleCamera
//////////////////////////////////////////////////
RemoteWideAngleCamera::RemoteWideAngleCamera() = default;
RemoteWideAngleCamera::~RemoteWideAngleCamera() { this->Destroy(); }

void RemoteWideAngleCamera::Init()
{
  BaseWideAngleCamera<RemoteSensor>::Init();
  auto baseRt = this->scene->CreateRenderTexture();
  this->wideTexture = std::dynamic_pointer_cast<RemoteRenderTexture>(baseRt);
  this->Reset();
  this->MarkSensorDirty();
}

RenderTargetPtr RemoteWideAngleCamera::RenderTarget() const
{
  return this->wideTexture;
}

void RemoteWideAngleCamera::SetLens(const CameraLens &_lens)
{
  BaseWideAngleCamera<RemoteSensor>::SetLens(_lens);
  this->MarkSensorDirty();
}

void RemoteWideAngleCamera::SetImageWidth(const unsigned int _width)
{
  BaseWideAngleCamera<RemoteSensor>::SetImageWidth(_width);
  this->MarkSensorDirty();
}

void RemoteWideAngleCamera::SetImageHeight(const unsigned int _height)
{
  BaseWideAngleCamera<RemoteSensor>::SetImageHeight(_height);
  this->MarkSensorDirty();
}

void RemoteWideAngleCamera::SetImageFormat(
    PixelFormat _format, bool _reinterpretable)
{
  BaseWideAngleCamera<RemoteSensor>::SetImageFormat(_format, _reinterpretable);
  this->MarkSensorDirty();
}

void RemoteWideAngleCamera::SetHFOV(const math::Angle &_hfov)
{
  BaseWideAngleCamera<RemoteSensor>::SetHFOV(_hfov);
  this->MarkSensorDirty();
}

void RemoteWideAngleCamera::SetAspectRatio(const double _ratio)
{
  BaseWideAngleCamera<RemoteSensor>::SetAspectRatio(_ratio);
  this->MarkSensorDirty();
}

void RemoteWideAngleCamera::SetAntiAliasing(const unsigned int _aa)
{
  BaseWideAngleCamera<RemoteSensor>::SetAntiAliasing(_aa);
  this->MarkSensorDirty();
}

void RemoteWideAngleCamera::SetNearClipPlane(const double _near)
{
  BaseWideAngleCamera<RemoteSensor>::SetNearClipPlane(_near);
  this->MarkSensorDirty();
}

void RemoteWideAngleCamera::SetFarClipPlane(const double _far)
{
  BaseWideAngleCamera<RemoteSensor>::SetFarClipPlane(_far);
  this->MarkSensorDirty();
}

uint32_t RemoteWideAngleCamera::EnvTextureSize() const
{
  return this->envTextureSize;
}

void RemoteWideAngleCamera::SetEnvTextureSize(uint32_t _size)
{
  if (_size == 0u)
    return;
  this->envTextureSize = _size;
  this->MarkSensorDirty();
}

math::Vector3d RemoteWideAngleCamera::Project3d(
    const math::Vector3d &_pt) const
{
  const uint32_t vpWidth = this->ImageWidth();
  const uint32_t vpHeight = this->ImageHeight();
  if (vpWidth == 0u || vpHeight == 0u)
    return math::Vector3d::Zero;

  const math::Matrix4d viewMat = this->ViewMatrix();
  const math::Vector4d v =
      MulMat4Vec4(viewMat, math::Vector4d(_pt.X(), _pt.Y(), _pt.Z(), 1.0));
  const double faceDepth = std::max(
      {std::abs(v.X()), std::abs(v.Y()), std::abs(v.Z())});
  if (faceDepth < this->NearClipPlane() || faceDepth > this->FarClipPlane() ||
      faceDepth < 1e-12)
  {
    return math::Vector3d::Zero;
  }

  // Direction in wide-angle clip frame (+X right, +Y up, +Z forward)
  math::Vector3d dir(v.X(), v.Y(), -v.Z());
  dir.Normalize();

  const double theta = std::atan2(std::hypot(dir.X(), dir.Y()), dir.Z());
  const double phi = std::atan2(dir.Y(), dir.X());

  const double c1 = this->lens.C1();
  const double c2 = this->lens.C2();
  const double c3 = this->lens.C3();
  if (std::abs(c2) < 1e-12)
    return math::Vector3d::Zero;

  double f = this->lens.F();
  const double fov = this->HFOV().Radian();
  if (this->lens.ScaleToHFOV())
  {
    const double param = (fov * 0.5) / c2 + c3;
    const double funRes =
        this->lens.ApplyMappingFunction(static_cast<float>(param));
    const double denom = c1 * funRes;
    if (std::abs(denom) > 1e-12)
      f = 1.0 / denom;
  }

  const double r = c1 * f *
      this->lens.ApplyMappingFunction(static_cast<float>(theta / c2 + c3));

  const double x = std::cos(phi) * r;
  double y = std::sin(phi) * r;
  const double asp =
      static_cast<double>(vpWidth) / static_cast<double>(vpHeight);
  y *= asp;

  math::Vector3d screenPos;
  screenPos.X() = ((x * 0.5) + 0.5) * static_cast<double>(vpWidth);
  screenPos.Y() = (1.0 - ((y * 0.5) + 0.5)) * static_cast<double>(vpHeight);
  screenPos.Z() = r;
  return screenPos;
}

void RemoteWideAngleCamera::PreRender()
{
  BaseWideAngleCamera<RemoteSensor>::PreRender();
}

void RemoteWideAngleCamera::Render()
{
  if (!this->hasPendingBatchResult && this->scene)
    this->scene->ExecuteSingleSensor(this);
}

void RemoteWideAngleCamera::PostRender()
{
  BaseWideAngleCamera<RemoteSensor>::PostRender();
  this->hasPendingBatchResult = false;

  if (!this->renderPassesApplied &&
      HasActiveColorRenderPass(this->wideTexture))
  {
    if (this->wideUsesExternal)
    {
      remote::RemoteSensorBufferLease lease;
      if (this->LatestExternalBuffer(remote::SensorPlane::Rgb, lease))
      {
        MaterializeExternalColorToTexture(lease.View(), this->wideTexture);
      }
      lease.Release();
      this->ClearExternalPlane(remote::SensorPlane::Rgb);
      this->wideUsesExternal = false;
    }
    if (this->wideTexture && !this->wideTexture->PixelData().empty())
    {
      auto self = std::dynamic_pointer_cast<Camera>(this->shared_from_this());
      ApplyColorRenderPasses(
          self, this->wideTexture,
          this->wideTexture->MutablePixelData().data(),
          this->wideTexture->CachedWidth(),
          this->wideTexture->CachedHeight(),
          this->wideTexture->CachedFormat());
    }
    this->renderPassesApplied = true;
  }

  if (this->newWideAngleFrame.ConnectionCount() == 0u)
    return;

  const unsigned int w = this->ImageWidth();
  const unsigned int h = this->ImageHeight();
  const PixelFormat dstFmt = this->ImageFormat();
  const unsigned int ch = PixelUtil::ChannelCount(dstFmt);
  const size_t expectedBytes = PixelUtil::MemorySize(dstFmt, w, h);

  remote::RemoteSensorBufferLease lease;
  if (this->wideUsesExternal &&
      this->LatestExternalBuffer(remote::SensorPlane::Rgb, lease))
  {
    const auto &v = lease.View();
    const PixelFormat srcFmt = ResolveExternalPixelFormat(v);
    const uint32_t tightRow = w * PixelUtil::BytesPerPixel(srcFmt);
    if (srcFmt == dstFmt && v.width == w && v.height == h &&
        (v.stride_bytes == 0 || v.stride_bytes == tightRow) &&
        static_cast<uint64_t>(tightRow) * h <= v.byte_length)
    {
      this->newWideAngleFrame(
          lease.Data(), w, h, ch, PixelUtil::Name(dstFmt));
      return;
    }
    Image img = this->CreateImage();
    CopyExternalPixelsToImage(v, img);
    this->newWideAngleFrame(
        img.Data<unsigned char>(), w, h, ch, PixelUtil::Name(dstFmt));
    return;
  }

  if (this->wideTexture && this->wideTexture->CachedWidth() == w &&
      this->wideTexture->CachedHeight() == h &&
      this->wideTexture->CachedFormat() == dstFmt &&
      this->wideTexture->PixelData().size() >= expectedBytes)
  {
    this->newWideAngleFrame(
        this->wideTexture->PixelData().data(), w, h, ch,
        PixelUtil::Name(dstFmt));
    return;
  }

  this->wideBuffer.resize(expectedBytes);
  if (expectedBytes > 0u)
  {
    Image dstImg = this->CreateImage();
    this->Copy(dstImg);
    std::memcpy(this->wideBuffer.data(), dstImg.Data(), expectedBytes);
  }
  this->newWideAngleFrame(
      this->wideBuffer.data(), w, h, ch, PixelUtil::Name(dstFmt));
}

void RemoteWideAngleCamera::Copy(Image &_image) const
{
  remote::RemoteSensorBufferLease lease;
  if (this->wideUsesExternal &&
      this->LatestExternalBuffer(remote::SensorPlane::Rgb, lease))
  {
    CopyExternalPixelsToImage(lease.View(), _image);
    return;
  }
  if (this->wideTexture)
    this->wideTexture->Copy(_image);
}

void RemoteWideAngleCamera::Destroy()
{
  this->wideUsesExternal = false;
  if (this->wideTexture)
  {
    this->wideTexture->Destroy();
    this->wideTexture.reset();
  }
  BaseWideAngleCamera<RemoteSensor>::Destroy();
}

common::ConnectionPtr RemoteWideAngleCamera::ConnectNewWideAngleFrame(
    std::function<void(const unsigned char *, unsigned int, unsigned int,
    unsigned int, const std::string &)> _subscriber)
{
  return this->newWideAngleFrame.Connect(_subscriber);
}

remote::SensorUpsert RemoteWideAngleCamera::ToSensorUpsert() const
{
  remote::SensorUpsert out = RemoteSensor::ToSensorUpsert();
  out.kind = remote::SensorKind::WideAngleCamera;
  out.width = this->ImageWidth();
  out.height = this->ImageHeight();
  out.pixel_format = static_cast<uint32_t>(this->ImageFormat());
  out.hfov = this->HFOV().Radian();
  out.near_clip = this->NearClipPlane();
  out.far_clip = this->FarClipPlane();
  out.output_mask = (this->ImageFormat() == PF_R8G8B8A8)
      ? remote::kSensorOutRgba : remote::kSensorOutRgb;
  UpsertProperty(out.properties, remote::PropertyKV::Int64(
      remote::props::kLensType, static_cast<int64_t>(this->lens.Type())));
  UpsertProperty(out.properties, remote::PropertyKV::Double(
      remote::props::kLensC1, this->lens.C1()));
  UpsertProperty(out.properties, remote::PropertyKV::Double(
      remote::props::kLensC2, this->lens.C2()));
  UpsertProperty(out.properties, remote::PropertyKV::Double(
      remote::props::kLensC3, this->lens.C3()));
  UpsertProperty(out.properties, remote::PropertyKV::Double(
      remote::props::kLensF, this->lens.F()));
  UpsertProperty(out.properties, remote::PropertyKV::Int64(
      remote::props::kLensFun,
      static_cast<int64_t>(this->lens.AngleFunction())));
  UpsertProperty(out.properties, remote::PropertyKV::Double(
      remote::props::kLensCutoffAngle, this->lens.CutOffAngle()));
  UpsertProperty(out.properties, remote::PropertyKV::Bool(
      remote::props::kLensScaleToHfov, this->lens.ScaleToHFOV()));
  UpsertProperty(out.properties, remote::PropertyKV::Int64(
      remote::props::kLensEnvTextureSize,
      static_cast<int64_t>(this->envTextureSize)));
  AppendCameraCommonProps(
      this, this->scene.get(), false, math::Matrix4d::Identity, out);
  return out;
}

remote::SensorTriggerItem RemoteWideAngleCamera::ToTriggerItem() const
{
  remote::SensorTriggerItem item = RemoteSensor::ToTriggerItem();
  item.width = this->ImageWidth();
  item.height = this->ImageHeight();
  item.output_mask = (this->ImageFormat() == PF_R8G8B8A8)
      ? remote::kSensorOutRgba : remote::kSensorOutRgb;
  return item;
}

void RemoteWideAngleCamera::ApplyBatchResult(
    const remote::SensorResultItem &_result)
{
  this->renderPassesApplied = false;
  if (_result.rgb_buf.IsExternal() &&
      this->AcquireExternalPlane(remote::SensorPlane::Rgb, _result.rgb_buf))
  {
    this->wideUsesExternal = true;
    this->hasPendingBatchResult = true;
    return;
  }
  this->ClearExternalPlane(remote::SensorPlane::Rgb);
  this->wideUsesExternal = false;
  if (this->wideTexture && !_result.rgb_data.empty())
  {
    const PixelFormat fmt = (_result.pixel_format != 0)
        ? static_cast<PixelFormat>(_result.pixel_format)
        : ((_result.output_mask & remote::kSensorOutRgba)
               ? PF_R8G8B8A8 : PF_R8G8B8);
    this->wideTexture->SetPixelData(
        _result.rgb_data.data(), _result.rgb_data.size(),
        _result.width, _result.height, fmt);
  }
  this->hasPendingBatchResult = true;
}

void RemoteWideAngleCamera::ApplyBatchResultMutable(
    remote::SensorResultItem &_result)
{
  this->renderPassesApplied = false;
  if (_result.rgb_buf.IsExternal() &&
      this->AcquireExternalPlane(remote::SensorPlane::Rgb, _result.rgb_buf))
  {
    this->wideUsesExternal = true;
    this->hasPendingBatchResult = true;
    return;
  }
  this->ClearExternalPlane(remote::SensorPlane::Rgb);
  this->wideUsesExternal = false;
  if (this->wideTexture && !_result.rgb_data.empty())
  {
    const PixelFormat fmt = (_result.pixel_format != 0)
        ? static_cast<PixelFormat>(_result.pixel_format)
        : ((_result.output_mask & remote::kSensorOutRgba)
               ? PF_R8G8B8A8 : PF_R8G8B8);
    this->wideTexture->SwapPixelData(
        _result.rgb_data, _result.width, _result.height, fmt);
  }
  this->hasPendingBatchResult = true;
}

//////////////////////////////////////////////////
// RemoteBoundingBoxCamera
//////////////////////////////////////////////////
RemoteBoundingBoxCamera::RemoteBoundingBoxCamera() = default;
RemoteBoundingBoxCamera::~RemoteBoundingBoxCamera() { this->Destroy(); }

void RemoteBoundingBoxCamera::Init()
{
  BaseBoundingBoxCamera<RemoteSensor>::Init();
  auto baseRt = this->scene->CreateRenderTexture();
  this->bboxTexture = std::dynamic_pointer_cast<RemoteRenderTexture>(baseRt);
  this->Reset();
  this->MarkSensorDirty();
}

RenderTargetPtr RemoteBoundingBoxCamera::RenderTarget() const
{
  return this->bboxTexture;
}

void RemoteBoundingBoxCamera::SetImageWidth(const unsigned int _width)
{
  BaseBoundingBoxCamera<RemoteSensor>::SetImageWidth(_width);
  this->MarkSensorDirty();
}

void RemoteBoundingBoxCamera::SetImageHeight(const unsigned int _height)
{
  BaseBoundingBoxCamera<RemoteSensor>::SetImageHeight(_height);
  this->MarkSensorDirty();
}

void RemoteBoundingBoxCamera::SetImageFormat(
    PixelFormat _format, bool _reinterpretable)
{
  BaseBoundingBoxCamera<RemoteSensor>::SetImageFormat(
      _format, _reinterpretable);
  this->MarkSensorDirty();
}

void RemoteBoundingBoxCamera::SetHFOV(const math::Angle &_hfov)
{
  BaseBoundingBoxCamera<RemoteSensor>::SetHFOV(_hfov);
  this->MarkSensorDirty();
}

void RemoteBoundingBoxCamera::SetAspectRatio(const double _ratio)
{
  BaseBoundingBoxCamera<RemoteSensor>::SetAspectRatio(_ratio);
  this->MarkSensorDirty();
}

void RemoteBoundingBoxCamera::SetAntiAliasing(const unsigned int _aa)
{
  BaseBoundingBoxCamera<RemoteSensor>::SetAntiAliasing(_aa);
  this->MarkSensorDirty();
}

void RemoteBoundingBoxCamera::SetNearClipPlane(const double _near)
{
  BaseBoundingBoxCamera<RemoteSensor>::SetNearClipPlane(_near);
  this->MarkSensorDirty();
}

void RemoteBoundingBoxCamera::SetFarClipPlane(const double _far)
{
  BaseBoundingBoxCamera<RemoteSensor>::SetFarClipPlane(_far);
  this->MarkSensorDirty();
}

void RemoteBoundingBoxCamera::SetProjectionType(CameraProjectionType _type)
{
  BaseBoundingBoxCamera<RemoteSensor>::SetProjectionType(_type);
  this->customProjectionMatrix = false;
  this->MarkSensorDirty();
}

void RemoteBoundingBoxCamera::SetProjectionMatrix(const math::Matrix4d &_matrix)
{
  BaseBoundingBoxCamera<RemoteSensor>::SetProjectionMatrix(_matrix);
  this->customProjectionMatrix = true;
  this->MarkSensorDirty();
}

math::Matrix4d RemoteBoundingBoxCamera::ProjectionMatrix() const
{
  if (this->customProjectionMatrix)
    return this->projectionMatrix;
  return BaseBoundingBoxCamera<RemoteSensor>::ProjectionMatrix();
}

void RemoteBoundingBoxCamera::SetBoundingBoxType(BoundingBoxType _type)
{
  BaseBoundingBoxCamera<RemoteSensor>::SetBoundingBoxType(_type);
  this->MarkSensorDirty();
}

void RemoteBoundingBoxCamera::PreRender()
{
  BaseBoundingBoxCamera<RemoteSensor>::PreRender();
}

void RemoteBoundingBoxCamera::Render()
{
  if (!this->hasPendingBatchResult && this->scene)
    this->scene->ExecuteSingleSensor(this);
}

void RemoteBoundingBoxCamera::PostRender()
{
  BaseBoundingBoxCamera<RemoteSensor>::PostRender();
  this->hasPendingBatchResult = false;
  if (this->newBoundingBoxes.ConnectionCount() > 0u)
    this->newBoundingBoxes(this->boundingBoxes);
}

void RemoteBoundingBoxCamera::Destroy()
{
  this->boundingBoxes.clear();
  if (this->bboxTexture)
  {
    this->bboxTexture->Destroy();
    this->bboxTexture.reset();
  }
  BaseBoundingBoxCamera<RemoteSensor>::Destroy();
}

common::ConnectionPtr RemoteBoundingBoxCamera::ConnectNewBoundingBoxes(
    std::function<void(const std::vector<BoundingBox> &)> _subscriber)
{
  return this->newBoundingBoxes.Connect(_subscriber);
}

remote::SensorUpsert RemoteBoundingBoxCamera::ToSensorUpsert() const
{
  remote::SensorUpsert out = RemoteSensor::ToSensorUpsert();
  out.kind = remote::SensorKind::BoundingBoxCamera;
  out.width = this->ImageWidth();
  out.height = this->ImageHeight();
  out.pixel_format = static_cast<uint32_t>(this->ImageFormat());
  out.hfov = this->HFOV().Radian();
  out.near_clip = this->NearClipPlane();
  out.far_clip = this->FarClipPlane();
  out.output_mask = remote::kSensorOutBoundingBoxes;
  out.is_orthographic =
      (this->ProjectionType() == CameraProjectionType::CPT_ORTHOGRAPHIC);

  int64_t wireKind = static_cast<int64_t>(remote::BoundingBoxKind::Visible2D);
  switch (this->type)
  {
    case BoundingBoxType::BBT_VISIBLEBOX2D:
      wireKind = static_cast<int64_t>(remote::BoundingBoxKind::Visible2D);
      break;
    case BoundingBoxType::BBT_FULLBOX2D:
      wireKind = static_cast<int64_t>(remote::BoundingBoxKind::Full2D);
      break;
    case BoundingBoxType::BBT_BOX3D:
      wireKind = static_cast<int64_t>(remote::BoundingBoxKind::Box3D);
      break;
    default:
      break;
  }
  UpsertProperty(out.properties, remote::PropertyKV::Int64(
      remote::props::kBboxType, wireKind));
  AppendCameraCommonProps(
      this, this->scene.get(), this->customProjectionMatrix,
      this->projectionMatrix, out);
  return out;
}

remote::SensorTriggerItem RemoteBoundingBoxCamera::ToTriggerItem() const
{
  remote::SensorTriggerItem item = RemoteSensor::ToTriggerItem();
  item.width = this->ImageWidth();
  item.height = this->ImageHeight();
  item.output_mask = remote::kSensorOutBoundingBoxes;
  return item;
}

void RemoteBoundingBoxCamera::ApplyBatchResult(
    const remote::SensorResultItem &_result)
{
  this->boundingBoxes.clear();
  this->boundingBoxes.reserve(_result.bounding_boxes.size());
  for (const auto &b : _result.bounding_boxes)
  {
    BoundingBox box;
    box.SetLabel(b.label);
    box.SetCenter(math::Vector3d(b.center[0], b.center[1], b.center[2]));
    box.SetSize(math::Vector3d(b.size[0], b.size[1], b.size[2]));
    // Wire orientation is (qx, qy, qz, qw); gz::math::Quaterniond is (w,x,y,z)
    box.SetOrientation(math::Quaterniond(
        b.orientation[3], b.orientation[0], b.orientation[1], b.orientation[2]));
    this->boundingBoxes.push_back(std::move(box));
  }
  this->hasPendingBatchResult = true;
}

void RemoteBoundingBoxCamera::ApplyBatchResultMutable(
    remote::SensorResultItem &_result)
{
  this->ApplyBatchResult(_result);
}

void RemoteBoundingBoxCamera::DrawBoundingBox(
    unsigned char *_data, const math::Color &_color,
    const BoundingBox &_box) const
{
  const unsigned int width = this->ImageWidth();
  const unsigned int height = this->ImageHeight();
  if (!_data || width == 0u || height == 0u)
    return;

  if (this->Type() == BoundingBoxType::BBT_BOX3D)
  {
    const auto &vertices = _box.Vertices3D();
    if (vertices.size() < 8u)
      return;

    const math::Matrix4d projMatrix = this->ProjectionMatrix();
    std::vector<math::Vector2d> vertices2d;
    vertices2d.reserve(8u);
    for (const auto &vertex : vertices)
    {
      // Skip boxes with any vertex behind the camera (positive Z in view frame)
      if (vertex.Z() > 0.0)
        return;
      const math::Vector4d proj = MulMat4Vec4(
          projMatrix,
          math::Vector4d(vertex.X(), vertex.Y(), vertex.Z(), 1.0));
      if (std::abs(proj.W()) < 1e-12)
        return;
      vertices2d.emplace_back(proj.X() / proj.W(), proj.Y() / proj.W());
    }

    std::vector<math::Vector2d> clippedVertices;
    clippedVertices.reserve(24u);
    const math::Vector4d bounds(-1.0, -1.0, 1.0, 1.0);
    // Top face
    AddClippedViewportLine(bounds, vertices2d[0], vertices2d[1], clippedVertices);
    AddClippedViewportLine(bounds, vertices2d[1], vertices2d[2], clippedVertices);
    AddClippedViewportLine(bounds, vertices2d[2], vertices2d[3], clippedVertices);
    AddClippedViewportLine(bounds, vertices2d[3], vertices2d[0], clippedVertices);
    // Bottom face
    AddClippedViewportLine(bounds, vertices2d[4], vertices2d[5], clippedVertices);
    AddClippedViewportLine(bounds, vertices2d[5], vertices2d[6], clippedVertices);
    AddClippedViewportLine(bounds, vertices2d[6], vertices2d[7], clippedVertices);
    AddClippedViewportLine(bounds, vertices2d[7], vertices2d[4], clippedVertices);
    // Vertical pillars
    AddClippedViewportLine(bounds, vertices2d[0], vertices2d[4], clippedVertices);
    AddClippedViewportLine(bounds, vertices2d[1], vertices2d[5], clippedVertices);
    AddClippedViewportLine(bounds, vertices2d[2], vertices2d[6], clippedVertices);
    AddClippedViewportLine(bounds, vertices2d[3], vertices2d[7], clippedVertices);

    std::vector<math::Vector2i> projVertices;
    projVertices.reserve(clippedVertices.size());
    for (const auto &v : clippedVertices)
    {
      double sx = ((v.X() + 1.0) * 0.5) * static_cast<double>(width);
      double sy = ((1.0 - v.Y()) * 0.5) * static_cast<double>(height);
      sx = std::clamp(sx, 0.0, static_cast<double>(width - 1u));
      sy = std::clamp(sy, 0.0, static_cast<double>(height - 1u));
      projVertices.emplace_back(static_cast<int>(sx), static_cast<int>(sy));
    }

    for (size_t i = 0; i + 1u < projVertices.size(); i += 2u)
    {
      DrawLineRgb(
          _data, width, height, projVertices[i], projVertices[i + 1u], _color);
    }
    return;
  }

  // 2D bounding box (top-left pixel coordinates)
  const int minX = std::clamp(
      static_cast<int>(_box.Center().X() - _box.Size().X() * 0.5),
      0, static_cast<int>(width) - 1);
  const int maxX = std::clamp(
      static_cast<int>(_box.Center().X() + _box.Size().X() * 0.5),
      0, static_cast<int>(width) - 1);
  const int minY = std::clamp(
      static_cast<int>(_box.Center().Y() - _box.Size().Y() * 0.5),
      0, static_cast<int>(height) - 1);
  const int maxY = std::clamp(
      static_cast<int>(_box.Center().Y() + _box.Size().Y() * 0.5),
      0, static_cast<int>(height) - 1);

  const auto r = static_cast<unsigned char>(
      std::clamp(_color.R(), 0.0f, 1.0f) * 255.0f);
  const auto g = static_cast<unsigned char>(
      std::clamp(_color.G(), 0.0f, 1.0f) * 255.0f);
  const auto b = static_cast<unsigned char>(
      std::clamp(_color.B(), 0.0f, 1.0f) * 255.0f);

  const int xEdges[2] = {minX, maxX};
  const int yEdges[2] = {minY, maxY};

  for (int y = minY; y <= maxY; ++y)
  {
    for (int x : xEdges)
    {
      const size_t idx =
          (static_cast<size_t>(y) * width + static_cast<size_t>(x)) * 3u;
      _data[idx + 0u] = r;
      _data[idx + 1u] = g;
      _data[idx + 2u] = b;
    }
  }
  for (int y : yEdges)
  {
    for (int x = minX; x <= maxX; ++x)
    {
      const size_t idx =
          (static_cast<size_t>(y) * width + static_cast<size_t>(x)) * 3u;
      _data[idx + 0u] = r;
      _data[idx + 1u] = g;
      _data[idx + 2u] = b;
    }
  }
}
