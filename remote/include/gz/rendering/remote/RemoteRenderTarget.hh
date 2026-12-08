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
#ifndef GZ_RENDERING_REMOTE_REMOTERENDERTARGET_HH_
#define GZ_RENDERING_REMOTE_REMOTERENDERTARGET_HH_

#include <cstdint>
#include <vector>

#include "gz/rendering/Image.hh"
#include "gz/rendering/PixelFormat.hh"
#include "gz/rendering/base/BaseRenderTarget.hh"
#include "gz/rendering/remote/Export.hh"
#include "gz/rendering/remote/RemoteObject.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    /// \brief CPU-backed proxy RenderTarget storing latest received remote
    /// image bytes for Copy(Image&).
    class GZ_RENDERING_REMOTE_VISIBLE RemoteRenderTarget :
      public BaseRenderTarget<RemoteObject>
    {
      protected: RemoteRenderTarget();

      public: virtual ~RemoteRenderTarget();

      // Documentation inherited
      public: virtual void Copy(Image &_image) const override;

      /// \brief Update cached pixel data received from the external renderer.
      public: void SetPixelData(
                  const uint8_t *_data, size_t _bytes,
                  unsigned int _width, unsigned int _height,
                  PixelFormat _srcFormat);

      /// \brief Swap cached pixel buffer with caller's buffer in O(1) without
      /// copying or reallocating (returns previous capacity to caller for reuse).
      public: void SwapPixelData(
                  std::vector<uint8_t> &_pixels,
                  unsigned int _width, unsigned int _height,
                  PixelFormat _srcFormat);

      /// \brief Clear cached pixels while retaining vector capacity.
      public: void ClearPixelData();

      /// \brief Inspect cached pixel bytes directly (zero-copy read).
      public: const std::vector<uint8_t> &PixelData() const
      {
        return this->cachedPixels;
      }

      /// \brief Mutable access to cached pixel bytes for in-place render passes.
      public: std::vector<uint8_t> &MutablePixelData()
      {
        return this->cachedPixels;
      }

      /// \brief Width of cached pixel buffer.
      public: unsigned int CachedWidth() const { return this->cachedWidth; }

      /// \brief Height of cached pixel buffer.
      public: unsigned int CachedHeight() const { return this->cachedHeight; }

      /// \brief PixelFormat of cached pixel buffer.
      public: PixelFormat CachedFormat() const { return this->cachedFormat; }

      protected: virtual void RebuildImpl() override;

      private: std::vector<uint8_t> cachedPixels;
      private: unsigned int cachedWidth = 0;
      private: unsigned int cachedHeight = 0;
      private: PixelFormat cachedFormat = PF_R8G8B8;

      private: friend class RemoteScene;
      private: friend class RemoteCamera;
    };

    class GZ_RENDERING_REMOTE_VISIBLE RemoteRenderTexture :
      public BaseRenderTexture<RemoteRenderTarget>
    {
      protected: RemoteRenderTexture() = default;
      public: virtual ~RemoteRenderTexture() = default;
      private: friend class RemoteScene;
    };

    class GZ_RENDERING_REMOTE_VISIBLE RemoteRenderWindow :
      public BaseRenderWindow<RemoteRenderTarget>
    {
      protected: RemoteRenderWindow() = default;
      public: virtual ~RemoteRenderWindow() = default;
      private: friend class RemoteScene;
    };
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTERENDERTARGET_HH_
