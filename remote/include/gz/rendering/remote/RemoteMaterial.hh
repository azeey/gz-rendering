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
#ifndef GZ_RENDERING_REMOTE_REMOTEMATERIAL_HH_
#define GZ_RENDERING_REMOTE_REMOTEMATERIAL_HH_

#include <memory>
#include <string>
#include <vector>

#include "gz/rendering/base/BaseMaterial.hh"
#include "gz/rendering/remote/Export.hh"
#include "gz/rendering/remote/RemoteObject.hh"
#include "gz/rendering/remote/RemoteProtocol.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    /// \brief Proxy Material supporting standard Gazebo PBR + Wire v2
    /// PropertyKV photorealism extensions (MaterialX, USD, clearcoat, etc.).
    class GZ_RENDERING_REMOTE_VISIBLE RemoteMaterial :
      public BaseMaterial<RemoteObject>
    {
      protected: RemoteMaterial();

      public: virtual ~RemoteMaterial();

      // Documentation inherited
      public: virtual void SetAmbient(const math::Color &_color) override;
      public: virtual void SetDiffuse(const math::Color &_color) override;
      public: virtual void SetSpecular(const math::Color &_color) override;
      public: virtual void SetEmissive(const math::Color &_color) override;
      public: virtual void SetTransparency(const double _transparency) override;
      public: virtual void SetAlphaFromTexture(bool _enabled,
                  double _alpha = 0.5, bool _twoSided = true) override;
      public: virtual void SetShininess(const double _shininess) override;
      public: virtual void SetReflectivity(const double _reflectivity) override;
      public: virtual void SetCastShadows(const bool _castShadows) override;
      public: virtual void SetReceiveShadows(const bool _receiveShadows) override;
      public: virtual void SetLightingEnabled(const bool _enabled) override;
      public: virtual void SetDepthCheckEnabled(bool _enabled) override;
      public: virtual void SetDepthWriteEnabled(bool _enabled) override;
      public: virtual void SetRenderOrder(const float _renderOrder) override;
      public: virtual void SetRoughness(const float _roughness) override;
      public: virtual void SetMetalness(const float _metalness) override;

      public: virtual bool HasTexture() const override;
      public: virtual std::string Texture() const override;
      public: virtual void SetTexture(const std::string &_texture,
                  const std::shared_ptr<const common::Image> &_img = nullptr) override;
      public: virtual std::shared_ptr<const common::Image> TextureData() const override;
      public: virtual void ClearTexture() override;

      public: virtual bool HasNormalMap() const override;
      public: virtual std::string NormalMap() const override;
      public: virtual void SetNormalMap(const std::string &_normalMap,
                  const std::shared_ptr<const common::Image> &_img = nullptr) override;
      public: virtual std::shared_ptr<const common::Image> NormalMapData() const override;
      public: virtual void ClearNormalMap() override;

      public: virtual bool HasRoughnessMap() const override;
      public: virtual std::string RoughnessMap() const override;
      public: virtual void SetRoughnessMap(const std::string &_roughnessMap,
                  const std::shared_ptr<const common::Image> &_img = nullptr) override;
      public: virtual std::shared_ptr<const common::Image> RoughnessMapData() const override;
      public: virtual void ClearRoughnessMap() override;

      public: virtual bool HasMetalnessMap() const override;
      public: virtual std::string MetalnessMap() const override;
      public: virtual void SetMetalnessMap(const std::string &_metalnessMap,
                  const std::shared_ptr<const common::Image> &_img = nullptr) override;
      public: virtual std::shared_ptr<const common::Image> MetalnessMapData() const override;
      public: virtual void ClearMetalnessMap() override;

      public: virtual bool HasEnvironmentMap() const override;
      public: virtual std::string EnvironmentMap() const override;
      public: virtual void SetEnvironmentMap(const std::string &_envMap,
                  const std::shared_ptr<const common::Image> &_img = nullptr) override;
      public: virtual std::shared_ptr<const common::Image> EnvironmentMapData() const override;
      public: virtual void ClearEnvironmentMap() override;

      public: virtual bool HasEmissiveMap() const override;
      public: virtual std::string EmissiveMap() const override;
      public: virtual void SetEmissiveMap(const std::string &_emissiveMap,
                  const std::shared_ptr<const common::Image> &_img = nullptr) override;
      public: virtual std::shared_ptr<const common::Image> EmissiveMapData() const override;
      public: virtual void ClearEmissiveMap() override;

      public: virtual bool HasLightMap() const override;
      public: virtual std::string LightMap() const override;
      public: virtual unsigned int LightMapTexCoordSet() const override;
      public: virtual void SetLightMap(const std::string &_lightMap,
                  const std::shared_ptr<const common::Image> &_img = nullptr,
                  unsigned int _uvSet = 0u) override;
      public: virtual std::shared_ptr<const common::Image> LightMapData() const override;
      public: virtual void ClearLightMap() override;

      public: virtual float Roughness() const override;
      public: virtual float Metalness() const override;
      public: virtual MaterialType Type() const override;

      public: virtual void CopyFrom(ConstMaterialPtr _material) override;
      public: virtual void CopyFrom(const common::Material &_material) override;
      public: virtual void Destroy() override;

      /// \brief Attach an extensible PropertyKV (clearcoat, transmission, ior,
      /// materialx_uri, usd_material_path, etc.).
      public: void SetExtensionProperty(const remote::PropertyKV &_prop);

      /// \brief Inspect attached Material PropertyKV extensions.
      public: const std::vector<remote::PropertyKV> &ExtensionProperties() const
      {
        return this->extProps;
      }

      /// \brief Serialize material into Wire Protocol v2 MaterialUpsert.
      public: remote::MaterialUpsert ToWire() const;

      protected: virtual void Init() override;

      private: void MarkDirty();

      private: std::string textureUri;
      private: std::shared_ptr<const common::Image> textureImg;
      private: std::string normalMapUri;
      private: std::shared_ptr<const common::Image> normalMapImg;
      private: std::string roughnessMapUri;
      private: std::shared_ptr<const common::Image> roughnessMapImg;
      private: std::string metalnessMapUri;
      private: std::shared_ptr<const common::Image> metalnessMapImg;
      private: std::string environmentMapUri;
      private: std::shared_ptr<const common::Image> environmentMapImg;
      private: std::string emissiveMapUri;
      private: std::shared_ptr<const common::Image> emissiveMapImg;
      private: std::string lightMapUri;
      private: std::shared_ptr<const common::Image> lightMapImg;
      private: unsigned int lightMapUvSet = 0u;
      private: float roughnessVal = 0.5f;
      private: float metalnessVal = 0.0f;
      private: bool hasPbr = false;
      private: std::vector<remote::PropertyKV> extProps;

      private: friend class RemoteScene;
    };
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTEMATERIAL_HH_
