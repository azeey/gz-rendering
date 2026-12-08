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
#include <cstring>

#include "gz/rendering/remote/RemoteRenderTarget.hh"

using namespace gz;
using namespace rendering;

//////////////////////////////////////////////////
RemoteRenderTarget::RemoteRenderTarget()
{
  this->format = PF_R8G8B8;
  this->width = 1;
  this->height = 1;
}

//////////////////////////////////////////////////
RemoteRenderTarget::~RemoteRenderTarget()
{
}

//////////////////////////////////////////////////
void RemoteRenderTarget::RebuildImpl()
{
  // Remote render targets are managed on the external renderer process.
}

//////////////////////////////////////////////////
void RemoteRenderTarget::SetPixelData(
    const uint8_t *_data, size_t _bytes,
    unsigned int _width, unsigned int _height,
    PixelFormat _srcFormat)
{
  if (!_data || _bytes == 0 || _width == 0 || _height == 0)
    return;
  this->cachedPixels.resize(_bytes);
  std::memcpy(this->cachedPixels.data(), _data, _bytes);
  this->cachedWidth = _width;
  this->cachedHeight = _height;
  this->cachedFormat = _srcFormat;
}

//////////////////////////////////////////////////
void RemoteRenderTarget::SwapPixelData(
    std::vector<uint8_t> &_pixels,
    unsigned int _width, unsigned int _height,
    PixelFormat _srcFormat)
{
  if (_pixels.empty() || _width == 0 || _height == 0)
    return;
  this->cachedPixels.swap(_pixels);
  this->cachedWidth = _width;
  this->cachedHeight = _height;
  this->cachedFormat = _srcFormat;
}

//////////////////////////////////////////////////
void RemoteRenderTarget::ClearPixelData()
{
  this->cachedPixels.clear();
  this->cachedWidth = 0;
  this->cachedHeight = 0;
}

//////////////////////////////////////////////////
void RemoteRenderTarget::Copy(Image &_image) const
{
  const unsigned int dstW = _image.Width();
  const unsigned int dstH = _image.Height();
  const PixelFormat dstFmt = _image.Format();
  unsigned char *dst = _image.Data<unsigned char>();
  if (!dst || dstW == 0 || dstH == 0)
    return;

  if (this->cachedPixels.empty() ||
      this->cachedWidth != dstW || this->cachedHeight != dstH)
  {
    std::memset(dst, 0, _image.MemorySize());
    return;
  }

  if (this->cachedFormat == dstFmt)
  {
    const size_t n = std::min<size_t>(
        this->cachedPixels.size(), _image.MemorySize());
    std::memcpy(dst, this->cachedPixels.data(), n);
    return;
  }

  const size_t pixelCount = static_cast<size_t>(dstW) * dstH;
  const uint8_t *src = this->cachedPixels.data();

  auto isBayer = [](PixelFormat _fmt) -> bool
  {
    return _fmt == PF_BAYER_RGGB8 || _fmt == PF_BAYER_BGGR8 ||
           _fmt == PF_BAYER_GBRG8 || _fmt == PF_BAYER_GRBG8;
  };

  // Common conversions between RGB8 and RGBA8/BGRA8/L8/L16/FLOAT32_R/BAYER
  if (this->cachedFormat == PF_R8G8B8 &&
      this->cachedPixels.size() >= pixelCount * 3u)
  {
    if (dstFmt == PF_R8G8B8A8)
    {
      for (size_t i = 0; i < pixelCount; ++i)
      {
        dst[i * 4 + 0] = src[i * 3 + 0];
        dst[i * 4 + 1] = src[i * 3 + 1];
        dst[i * 4 + 2] = src[i * 3 + 2];
        dst[i * 4 + 3] = 255u;
      }
      return;
    }
    if (dstFmt == PF_B8G8R8)
    {
      for (size_t i = 0; i < pixelCount; ++i)
      {
        dst[i * 3 + 0] = src[i * 3 + 2];
        dst[i * 3 + 1] = src[i * 3 + 1];
        dst[i * 3 + 2] = src[i * 3 + 0];
      }
      return;
    }
    if (dstFmt == PF_L8)
    {
      for (size_t i = 0; i < pixelCount; ++i)
      {
        dst[i] = static_cast<uint8_t>(
            (77u * src[i * 3 + 0] + 150u * src[i * 3 + 1] +
             29u * src[i * 3 + 2]) >> 8);
      }
      return;
    }
    if (dstFmt == PF_L16)
    {
      auto *dst16 = reinterpret_cast<uint16_t *>(dst);
      for (size_t i = 0; i < pixelCount; ++i)
      {
        const uint32_t lum8 =
            (77u * src[i * 3 + 0] + 150u * src[i * 3 + 1] +
             29u * src[i * 3 + 2]) >> 8;
        dst16[i] = static_cast<uint16_t>(lum8 * 257u);
      }
      return;
    }
    if (dstFmt == PF_FLOAT32_R)
    {
      auto *dstF = reinterpret_cast<float *>(dst);
      constexpr float kInv255 = 1.0f / 255.0f;
      for (size_t i = 0; i < pixelCount; ++i)
      {
        dstF[i] = (0.299f * src[i * 3 + 0] + 0.587f * src[i * 3 + 1] +
                   0.114f * src[i * 3 + 2]) * kInv255;
      }
      return;
    }
    if (isBayer(dstFmt))
    {
      std::array<std::array<unsigned int, 2>, 2> tile{};
      switch (dstFmt)
      {
        case PF_BAYER_RGGB8: tile = {{{0, 1}, {1, 2}}}; break;
        case PF_BAYER_BGGR8: tile = {{{2, 1}, {1, 0}}}; break;
        case PF_BAYER_GBRG8: tile = {{{1, 2}, {0, 1}}}; break;
        case PF_BAYER_GRBG8: tile = {{{1, 0}, {2, 1}}}; break;
        default: break;
      }
      for (unsigned int r = 0; r < dstH; ++r)
      {
        for (unsigned int c = 0; c < dstW; ++c)
        {
          const size_t px = static_cast<size_t>(r) * dstW + c;
          dst[px] = src[px * 3u + tile[r & 1u][c & 1u]];
        }
      }
      return;
    }
  }

  if (this->cachedFormat == PF_R8G8B8A8 &&
      this->cachedPixels.size() >= pixelCount * 4u)
  {
    if (dstFmt == PF_R8G8B8)
    {
      for (size_t i = 0; i < pixelCount; ++i)
      {
        dst[i * 3 + 0] = src[i * 4 + 0];
        dst[i * 3 + 1] = src[i * 4 + 1];
        dst[i * 3 + 2] = src[i * 4 + 2];
      }
      return;
    }
    if (dstFmt == PF_B8G8R8)
    {
      for (size_t i = 0; i < pixelCount; ++i)
      {
        dst[i * 3 + 0] = src[i * 4 + 2];
        dst[i * 3 + 1] = src[i * 4 + 1];
        dst[i * 3 + 2] = src[i * 4 + 0];
      }
      return;
    }
    if (dstFmt == PF_L8)
    {
      for (size_t i = 0; i < pixelCount; ++i)
      {
        dst[i] = static_cast<uint8_t>(
            (77u * src[i * 4 + 0] + 150u * src[i * 4 + 1] +
             29u * src[i * 4 + 2]) >> 8);
      }
      return;
    }
    if (dstFmt == PF_L16)
    {
      auto *dst16 = reinterpret_cast<uint16_t *>(dst);
      for (size_t i = 0; i < pixelCount; ++i)
      {
        const uint32_t lum8 =
            (77u * src[i * 4 + 0] + 150u * src[i * 4 + 1] +
             29u * src[i * 4 + 2]) >> 8;
        dst16[i] = static_cast<uint16_t>(lum8 * 257u);
      }
      return;
    }
    if (dstFmt == PF_FLOAT32_R)
    {
      auto *dstF = reinterpret_cast<float *>(dst);
      constexpr float kInv255 = 1.0f / 255.0f;
      for (size_t i = 0; i < pixelCount; ++i)
      {
        dstF[i] = (0.299f * src[i * 4 + 0] + 0.587f * src[i * 4 + 1] +
                   0.114f * src[i * 4 + 2]) * kInv255;
      }
      return;
    }
    if (isBayer(dstFmt))
    {
      std::array<std::array<unsigned int, 2>, 2> tile{};
      switch (dstFmt)
      {
        case PF_BAYER_RGGB8: tile = {{{0, 1}, {1, 2}}}; break;
        case PF_BAYER_BGGR8: tile = {{{2, 1}, {1, 0}}}; break;
        case PF_BAYER_GBRG8: tile = {{{1, 2}, {0, 1}}}; break;
        case PF_BAYER_GRBG8: tile = {{{1, 0}, {2, 1}}}; break;
        default: break;
      }
      for (unsigned int r = 0; r < dstH; ++r)
      {
        for (unsigned int c = 0; c < dstW; ++c)
        {
          const size_t px = static_cast<size_t>(r) * dstW + c;
          dst[px] = src[px * 4u + tile[r & 1u][c & 1u]];
        }
      }
      return;
    }
  }

  if (this->cachedFormat == PF_L8 && this->cachedPixels.size() >= pixelCount)
  {
    if (dstFmt == PF_L16)
    {
      auto *dst16 = reinterpret_cast<uint16_t *>(dst);
      for (size_t i = 0; i < pixelCount; ++i)
        dst16[i] = static_cast<uint16_t>(static_cast<uint32_t>(src[i]) * 257u);
      return;
    }
    if (dstFmt == PF_FLOAT32_R)
    {
      auto *dstF = reinterpret_cast<float *>(dst);
      constexpr float kInv255 = 1.0f / 255.0f;
      for (size_t i = 0; i < pixelCount; ++i)
        dstF[i] = static_cast<float>(src[i]) * kInv255;
      return;
    }
    if (dstFmt == PF_R8G8B8)
    {
      for (size_t i = 0; i < pixelCount; ++i)
        dst[i * 3 + 0] = dst[i * 3 + 1] = dst[i * 3 + 2] = src[i];
      return;
    }
    if (dstFmt == PF_R8G8B8A8)
    {
      for (size_t i = 0; i < pixelCount; ++i)
      {
        dst[i * 4 + 0] = dst[i * 4 + 1] = dst[i * 4 + 2] = src[i];
        dst[i * 4 + 3] = 255u;
      }
      return;
    }
  }

  if (this->cachedFormat == PF_L16 &&
      this->cachedPixels.size() >= pixelCount * 2u)
  {
    const auto *src16 = reinterpret_cast<const uint16_t *>(src);
    if (dstFmt == PF_L8)
    {
      for (size_t i = 0; i < pixelCount; ++i)
        dst[i] = static_cast<uint8_t>(src16[i] >> 8);
      return;
    }
    if (dstFmt == PF_FLOAT32_R)
    {
      auto *dstF = reinterpret_cast<float *>(dst);
      constexpr float kInv65535 = 1.0f / 65535.0f;
      for (size_t i = 0; i < pixelCount; ++i)
        dstF[i] = static_cast<float>(src16[i]) * kInv65535;
      return;
    }
  }

  const size_t n = std::min<size_t>(
      this->cachedPixels.size(), _image.MemorySize());
  std::memcpy(dst, this->cachedPixels.data(), n);
}
