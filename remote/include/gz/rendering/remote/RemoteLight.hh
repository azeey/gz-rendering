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
#ifndef GZ_RENDERING_REMOTE_REMOTELIGHT_HH_
#define GZ_RENDERING_REMOTE_REMOTELIGHT_HH_

#include <vector>

#include <gz/math/Angle.hh>
#include <gz/math/Color.hh>
#include <gz/math/Vector3.hh>

#include "gz/rendering/base/BaseLight.hh"
#include "gz/rendering/remote/Export.hh"
#include "gz/rendering/remote/RemoteNode.hh"
#include "gz/rendering/remote/RemoteProtocol.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    /// \brief Base proxy Light in gz-rendering-remote.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteLight :
      public BaseLight<RemoteNode>
    {
      protected: RemoteLight();

      public: virtual ~RemoteLight();

      public: virtual math::Color DiffuseColor() const override;
      public: virtual void SetDiffuseColor(const math::Color &_color) override;

      public: virtual math::Color SpecularColor() const override;
      public: virtual void SetSpecularColor(const math::Color &_color) override;

      public: virtual double AttenuationConstant() const override;
      public: virtual void SetAttenuationConstant(double _value) override;

      public: virtual double AttenuationLinear() const override;
      public: virtual void SetAttenuationLinear(double _value) override;

      public: virtual double AttenuationQuadratic() const override;
      public: virtual void SetAttenuationQuadratic(double _value) override;

      public: virtual double AttenuationRange() const override;
      public: virtual void SetAttenuationRange(double _range) override;

      public: virtual bool CastShadows() const override;
      public: virtual void SetCastShadows(bool _castShadows) override;

      public: virtual double Intensity() const override;
      public: virtual void SetIntensity(double _intensity) override;

      public: virtual void Destroy() override;

      // Documentation inherited
      public: virtual bool IsWireNode() const override { return false; }

      /// \brief Override wire light kind (e.g. RectArea, DiskArea, SphereArea)
      /// for photorealistic backends supporting area lights.
      public: void SetLightKind(remote::LightKind _kind);

      /// \brief Get current wire light kind.
      public: remote::LightKind LightKind() const { return this->lightKind; }

      /// \brief Attach area-light / IES PropertyKV extension.
      public: void SetExtensionProperty(const remote::PropertyKV &_prop);

      /// \brief Inspect attached Light PropertyKV extensions.
      public: const std::vector<remote::PropertyKV> &ExtensionProperties() const
      {
        return this->extProps;
      }

      /// \brief Serialize into Wire Protocol v2 LightUpsert.
      public: virtual remote::LightUpsert ToWire() const;

      protected: virtual void Init() override;
      protected: void MarkLightDirty();

      protected: remote::LightKind lightKind = remote::LightKind::Point;
      protected: math::Color diffuseColor = math::Color::White;
      protected: math::Color specularColor = math::Color::White;
      protected: double attenConstant = 1.0;
      protected: double attenLinear = 0.0;
      protected: double attenQuadratic = 0.0;
      protected: double attenRange = 20.0;
      protected: bool castShadows = true;
      protected: double intensity = 1.0;
      protected: math::Vector3d direction{0.0, 0.0, -1.0};
      protected: math::Angle innerAngle{GZ_PI / 4.5};
      protected: math::Angle outerAngle{GZ_PI / 4.0};
      protected: double falloff = 1.0;
      protected: std::vector<remote::PropertyKV> extProps;

      private: friend class RemoteScene;
    };

    class GZ_RENDERING_REMOTE_VISIBLE RemoteDirectionalLight :
      public BaseDirectionalLight<RemoteLight>
    {
      protected: RemoteDirectionalLight();
      public: virtual ~RemoteDirectionalLight();

      public: virtual math::Vector3d Direction() const override;
      public: virtual void SetDirection(const math::Vector3d &_dir) override;

      protected: virtual void Init() override;
      private: friend class RemoteScene;
    };

    class GZ_RENDERING_REMOTE_VISIBLE RemotePointLight :
      public BasePointLight<RemoteLight>
    {
      protected: RemotePointLight();
      public: virtual ~RemotePointLight();

      protected: virtual void Init() override;
      private: friend class RemoteScene;
    };

    class GZ_RENDERING_REMOTE_VISIBLE RemoteSpotLight :
      public BaseSpotLight<RemoteLight>
    {
      protected: RemoteSpotLight();
      public: virtual ~RemoteSpotLight();

      public: virtual math::Vector3d Direction() const override;
      public: virtual void SetDirection(const math::Vector3d &_dir) override;
      public: virtual math::Angle InnerAngle() const override;
      public: virtual void SetInnerAngle(const math::Angle &_angle) override;
      public: virtual math::Angle OuterAngle() const override;
      public: virtual void SetOuterAngle(const math::Angle &_angle) override;
      public: virtual double Falloff() const override;
      public: virtual void SetFalloff(double _falloff) override;

      protected: virtual void Init() override;
      private: friend class RemoteScene;
    };
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTELIGHT_HH_
