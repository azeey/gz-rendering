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
#ifndef GZ_RENDERING_REMOTE_REMOTERENDERPASS_HH_
#define GZ_RENDERING_REMOTE_REMOTERENDERPASS_HH_

#include <cstdint>
#include <memory>
#include <mutex>
#include <random>
#include <vector>

#include <gz/math/Vector2.hh>
#include <gz/math/Vector3.hh>

#include "gz/rendering/PixelFormat.hh"
#include "gz/rendering/base/BaseDistortionPass.hh"
#include "gz/rendering/base/BaseGaussianNoisePass.hh"
#include "gz/rendering/base/BaseLensFlarePass.hh"
#include "gz/rendering/base/BaseRenderPass.hh"
#include "gz/rendering/remote/Export.hh"
#include "gz/rendering/remote/RemoteObject.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    /// \brief Base post-processing render pass executed client-side by
    /// gz-rendering-remote so DistortionPass, GaussianNoisePass, and
    /// LensFlarePass work uniformly across every external renderer backend.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteRenderPass :
      public BaseRenderPass<RemoteObject>
    {
      protected: RemoteRenderPass() = default;
      public: virtual ~RemoteRenderPass() = default;

      /// \brief True if this pass transforms color/grayscale pixel images.
      public: virtual bool ModifiesColor() const { return false; }

      /// \brief True if this pass transforms float32 depth buffers.
      public: virtual bool ModifiesDepth() const { return false; }

      /// \brief True if this pass transforms uint16 thermal buffers.
      public: virtual bool ModifiesThermal() const { return false; }

      /// \brief Apply pass in-place to a tightly packed color/grayscale buffer.
      public: virtual void ApplyToColorImage(
                  const CameraPtr &_camera,
                  uint8_t *_pixels,
                  unsigned int _width,
                  unsigned int _height,
                  PixelFormat _format) const;

      /// \brief Apply pass in-place to a float32 linear depth buffer.
      public: virtual void ApplyToDepthImage(
                  const CameraPtr &_camera,
                  float *_depth,
                  unsigned int _width,
                  unsigned int _height) const;

      /// \brief Apply pass in-place to a uint16 thermal buffer.
      public: virtual void ApplyToThermalImage(
                  const CameraPtr &_camera,
                  uint16_t *_thermal,
                  unsigned int _width,
                  unsigned int _height,
                  PixelFormat _format) const;
    };

    /// \brief Brown-Conrady radial/tangential lens distortion pass with
    /// cached lookup table (matches OgreDistortionPass).
    class GZ_RENDERING_REMOTE_VISIBLE RemoteDistortionPass :
      public BaseDistortionPass<RemoteRenderPass>
    {
      public: RemoteDistortionPass();
      public: virtual ~RemoteDistortionPass() override;

      public: virtual bool ModifiesColor() const override;
      public: virtual void ApplyToColorImage(
                  const CameraPtr &_camera,
                  uint8_t *_pixels,
                  unsigned int _width,
                  unsigned int _height,
                  PixelFormat _format) const override;

      private: void EnsureLutLocked(
                   unsigned int _width,
                   unsigned int _height,
                   double _hfov) const;

      private: mutable std::mutex lutMtx;
      private: mutable unsigned int lutWidth = 0;
      private: mutable unsigned int lutHeight = 0;
      private: mutable double lutHfov = 0.0;
      private: mutable double lutK1 = 0.0;
      private: mutable double lutK2 = 0.0;
      private: mutable double lutK3 = 0.0;
      private: mutable double lutP1 = 0.0;
      private: mutable double lutP2 = 0.0;
      private: mutable math::Vector2d lutCenter{0.5, 0.5};
      // Cached source sample coordinates (srcX, srcY) per output pixel,
      // or (-1.0f, -1.0f) for out-of-bounds black border.
      private: mutable std::vector<float> lutSrcX;
      private: mutable std::vector<float> lutSrcY;
    };

    /// \brief Additive Gaussian noise pass for color, depth, and thermal
    /// sensors (matches Ogre2GaussianNoisePass).
    class GZ_RENDERING_REMOTE_VISIBLE RemoteGaussianNoisePass :
      public BaseGaussianNoisePass<RemoteRenderPass>
    {
      public: RemoteGaussianNoisePass();
      public: virtual ~RemoteGaussianNoisePass() override;

      public: virtual bool ModifiesColor() const override;
      public: virtual bool ModifiesDepth() const override;
      public: virtual bool ModifiesThermal() const override;

      public: virtual void ApplyToColorImage(
                  const CameraPtr &_camera,
                  uint8_t *_pixels,
                  unsigned int _width,
                  unsigned int _height,
                  PixelFormat _format) const override;

      public: virtual void ApplyToDepthImage(
                  const CameraPtr &_camera,
                  float *_depth,
                  unsigned int _width,
                  unsigned int _height) const override;

      public: virtual void ApplyToThermalImage(
                  const CameraPtr &_camera,
                  uint16_t *_thermal,
                  unsigned int _width,
                  unsigned int _height,
                  PixelFormat _format) const override;

      private: mutable std::mutex rngMtx;
      private: mutable std::mt19937 rng;
    };

    /// \brief Screen-space lens flare pass with ray-query occlusion testing
    /// (matches Ogre2LensFlarePass & lens_flare_fs.glsl).
    class GZ_RENDERING_REMOTE_VISIBLE RemoteLensFlarePass :
      public BaseLensFlarePass<RemoteRenderPass>
    {
      public: RemoteLensFlarePass();
      public: virtual ~RemoteLensFlarePass() override;

      protected: using BaseObject::Init;
      public: virtual void Init(ScenePtr _scene) override;
      public: virtual void Destroy() override;
      public: virtual void PreRender(const CameraPtr &_camera) override;
      public: virtual void SetScale(double _scale) override;
      public: virtual double Scale() const override;
      public: virtual void SetColor(const math::Vector3d &_color) override;
      public: virtual const math::Vector3d &Color() const override;
      public: virtual void SetOcclusionSteps(uint32_t _occlusionSteps) override;
      public: virtual uint32_t OcclusionSteps() const override;

      public: virtual bool ModifiesColor() const override;
      public: virtual void ApplyToColorImage(
                  const CameraPtr &_camera,
                  uint8_t *_pixels,
                  unsigned int _width,
                  unsigned int _height,
                  PixelFormat _format) const override;

      private: double ComputeOcclusionScale(
                   const CameraPtr &_camera,
                   const math::Vector3d &_lightNdc,
                   const math::Vector3d &_lightWorldPos) const;

      private: ScenePtr flareScene;
      private: RayQueryPtr rayQuery;
      private: double scale = 1.0;
      private: math::Vector3d color{1.0, 1.0, 1.0};
      private: uint32_t occlusionSteps = 10u;
      private: math::Vector3d cachedLightWorldPos{0.0, 0.0, 0.0};
      private: bool hasCachedLight = false;
    };

    /// \brief Register RemoteDistortionPass, RemoteGaussianNoisePass, and
    /// RemoteLensFlarePass on the given RenderPassSystem instance (engine-local).
    GZ_RENDERING_REMOTE_VISIBLE void RegisterRemoteRenderPasses(
        const RenderPassSystemPtr &_rpSystem);
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTERENDERPASS_HH_
