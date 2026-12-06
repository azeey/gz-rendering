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

  // Common conversions between RGB8 and RGBA8/BGRA8
  if (this->cachedFormat == PF_R8G8B8 && dstFmt == PF_R8G8B8A8 &&
      this->cachedPixels.size() >= pixelCount * 3u)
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

  if (this->cachedFormat == PF_R8G8B8A8 && dstFmt == PF_R8G8B8 &&
      this->cachedPixels.size() >= pixelCount * 4u)
  {
    for (size_t i = 0; i < pixelCount; ++i)
    {
      dst[i * 3 + 0] = src[i * 4 + 0];
      dst[i * 3 + 1] = src[i * 4 + 1];
      dst[i * 3 + 2] = src[i * 4 + 2];
    }
    return;
  }

  if (this->cachedFormat == PF_R8G8B8 && dstFmt == PF_B8G8R8 &&
      this->cachedPixels.size() >= pixelCount * 3u)
  {
    for (size_t i = 0; i < pixelCount; ++i)
    {
      dst[i * 3 + 0] = src[i * 3 + 2];
      dst[i * 3 + 1] = src[i * 3 + 1];
      dst[i * 3 + 2] = src[i * 3 + 0];
    }
    return;
  }

  if (this->cachedFormat == PF_R8G8B8 && dstFmt == PF_L8 &&
      this->cachedPixels.size() >= pixelCount * 3u)
  {
    for (size_t i = 0; i < pixelCount; ++i)
    {
      dst[i] = static_cast<uint8_t>(
          (77u * src[i * 3 + 0] + 150u * src[i * 3 + 1] + 29u * src[i * 3 + 2]) >> 8);
    }
    return;
  }

  const size_t n = std::min<size_t>(
      this->cachedPixels.size(), _image.MemorySize());
  std::memcpy(dst, this->cachedPixels.data(), n);
}
