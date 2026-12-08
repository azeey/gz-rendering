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
#include <gz/common/Material.hh>
#include <gz/common/Pbr.hh>

#include "gz/rendering/remote/RemoteMaterial.hh"
#include "gz/rendering/remote/RemoteScene.hh"

using namespace gz;
using namespace rendering;

namespace
{
  remote::AssetRef MakeTexAssetRef(
      const std::string &_uri,
      remote::AssetKind _kind = remote::AssetKind::Texture2D)
  {
    remote::AssetRef ref;
    if (!_uri.empty())
    {
      ref.asset_id = remote::HashAssetUri64(_uri);
      ref.kind = _kind;
      ref.uri = _uri;
    }
    return ref;
  }
}  // namespace

//////////////////////////////////////////////////
RemoteMaterial::RemoteMaterial()
{
  this->ambient = math::Color(0.4f, 0.4f, 0.4f, 1.0f);
  this->diffuse = math::Color(0.8f, 0.8f, 0.8f, 1.0f);
  this->specular = math::Color(0.1f, 0.1f, 0.1f, 1.0f);
  this->emissive = math::Color(0.0f, 0.0f, 0.0f, 1.0f);
  this->lightingEnabled = true;
}

//////////////////////////////////////////////////
RemoteMaterial::~RemoteMaterial()
{
}

//////////////////////////////////////////////////
void RemoteMaterial::Init()
{
  BaseMaterial<RemoteObject>::Init();
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::MarkDirty()
{
  if (this->scene)
    this->scene->MarkMaterialDirty(static_cast<uint64_t>(this->id));
}

//////////////////////////////////////////////////
void RemoteMaterial::SetAmbient(const math::Color &_color)
{
  BaseMaterial<RemoteObject>::SetAmbient(_color);
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::SetDiffuse(const math::Color &_color)
{
  BaseMaterial<RemoteObject>::SetDiffuse(_color);
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::SetSpecular(const math::Color &_color)
{
  BaseMaterial<RemoteObject>::SetSpecular(_color);
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::SetEmissive(const math::Color &_color)
{
  BaseMaterial<RemoteObject>::SetEmissive(_color);
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::SetTransparency(const double _transparency)
{
  BaseMaterial<RemoteObject>::SetTransparency(_transparency);
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::SetAlphaFromTexture(
    bool _enabled, double _alpha, bool _twoSided)
{
  BaseMaterial<RemoteObject>::SetAlphaFromTexture(_enabled, _alpha, _twoSided);
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::SetShininess(const double _shininess)
{
  BaseMaterial<RemoteObject>::SetShininess(_shininess);
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::SetReflectivity(const double _reflectivity)
{
  BaseMaterial<RemoteObject>::SetReflectivity(_reflectivity);
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::SetCastShadows(const bool _castShadows)
{
  BaseMaterial<RemoteObject>::SetCastShadows(_castShadows);
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::SetReceiveShadows(const bool _receiveShadows)
{
  BaseMaterial<RemoteObject>::SetReceiveShadows(_receiveShadows);
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::SetLightingEnabled(const bool _enabled)
{
  BaseMaterial<RemoteObject>::SetLightingEnabled(_enabled);
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::SetDepthCheckEnabled(bool _enabled)
{
  BaseMaterial<RemoteObject>::SetDepthCheckEnabled(_enabled);
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::SetDepthWriteEnabled(bool _enabled)
{
  BaseMaterial<RemoteObject>::SetDepthWriteEnabled(_enabled);
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::SetRenderOrder(const float _renderOrder)
{
  BaseMaterial<RemoteObject>::SetRenderOrder(_renderOrder);
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::SetRoughness(const float _roughness)
{
  this->roughnessVal = std::clamp(_roughness, 0.0f, 1.0f);
  this->hasPbr = true;
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::SetMetalness(const float _metalness)
{
  this->metalnessVal = std::clamp(_metalness, 0.0f, 1.0f);
  this->hasPbr = true;
  this->MarkDirty();
}

//////////////////////////////////////////////////
float RemoteMaterial::Roughness() const
{
  return this->roughnessVal;
}

//////////////////////////////////////////////////
float RemoteMaterial::Metalness() const
{
  return this->metalnessVal;
}

//////////////////////////////////////////////////
MaterialType RemoteMaterial::Type() const
{
  return this->hasPbr ? MaterialType::MT_PBS : MaterialType::MT_CLASSIC;
}

//////////////////////////////////////////////////
bool RemoteMaterial::HasTexture() const { return !this->textureUri.empty(); }
std::string RemoteMaterial::Texture() const { return this->textureUri; }
void RemoteMaterial::SetTexture(
    const std::string &_texture,
    const std::shared_ptr<const common::Image> &_img)
{
  this->textureUri = _texture;
  this->textureImg = _img;
  this->MarkDirty();
}
std::shared_ptr<const common::Image> RemoteMaterial::TextureData() const
{
  return this->textureImg;
}
void RemoteMaterial::ClearTexture()
{
  this->textureUri.clear();
  this->textureImg.reset();
  this->MarkDirty();
}

//////////////////////////////////////////////////
bool RemoteMaterial::HasNormalMap() const { return !this->normalMapUri.empty(); }
std::string RemoteMaterial::NormalMap() const { return this->normalMapUri; }
void RemoteMaterial::SetNormalMap(
    const std::string &_normalMap,
    const std::shared_ptr<const common::Image> &_img)
{
  this->normalMapUri = _normalMap;
  this->normalMapImg = _img;
  this->hasPbr = true;
  this->MarkDirty();
}
std::shared_ptr<const common::Image> RemoteMaterial::NormalMapData() const
{
  return this->normalMapImg;
}
void RemoteMaterial::ClearNormalMap()
{
  this->normalMapUri.clear();
  this->normalMapImg.reset();
  this->MarkDirty();
}

//////////////////////////////////////////////////
bool RemoteMaterial::HasRoughnessMap() const
{
  return !this->roughnessMapUri.empty();
}
std::string RemoteMaterial::RoughnessMap() const
{
  return this->roughnessMapUri;
}
void RemoteMaterial::SetRoughnessMap(
    const std::string &_roughnessMap,
    const std::shared_ptr<const common::Image> &_img)
{
  this->roughnessMapUri = _roughnessMap;
  this->roughnessMapImg = _img;
  this->hasPbr = true;
  this->MarkDirty();
}
std::shared_ptr<const common::Image> RemoteMaterial::RoughnessMapData() const
{
  return this->roughnessMapImg;
}
void RemoteMaterial::ClearRoughnessMap()
{
  this->roughnessMapUri.clear();
  this->roughnessMapImg.reset();
  this->MarkDirty();
}

//////////////////////////////////////////////////
bool RemoteMaterial::HasMetalnessMap() const
{
  return !this->metalnessMapUri.empty();
}
std::string RemoteMaterial::MetalnessMap() const
{
  return this->metalnessMapUri;
}
void RemoteMaterial::SetMetalnessMap(
    const std::string &_metalnessMap,
    const std::shared_ptr<const common::Image> &_img)
{
  this->metalnessMapUri = _metalnessMap;
  this->metalnessMapImg = _img;
  this->hasPbr = true;
  this->MarkDirty();
}
std::shared_ptr<const common::Image> RemoteMaterial::MetalnessMapData() const
{
  return this->metalnessMapImg;
}
void RemoteMaterial::ClearMetalnessMap()
{
  this->metalnessMapUri.clear();
  this->metalnessMapImg.reset();
  this->MarkDirty();
}

//////////////////////////////////////////////////
bool RemoteMaterial::HasEnvironmentMap() const
{
  return !this->environmentMapUri.empty();
}
std::string RemoteMaterial::EnvironmentMap() const
{
  return this->environmentMapUri;
}
void RemoteMaterial::SetEnvironmentMap(
    const std::string &_envMap,
    const std::shared_ptr<const common::Image> &_img)
{
  this->environmentMapUri = _envMap;
  this->environmentMapImg = _img;
  this->hasPbr = true;
  this->MarkDirty();
}
std::shared_ptr<const common::Image> RemoteMaterial::EnvironmentMapData() const
{
  return this->environmentMapImg;
}
void RemoteMaterial::ClearEnvironmentMap()
{
  this->environmentMapUri.clear();
  this->environmentMapImg.reset();
  this->MarkDirty();
}

//////////////////////////////////////////////////
bool RemoteMaterial::HasEmissiveMap() const
{
  return !this->emissiveMapUri.empty();
}
std::string RemoteMaterial::EmissiveMap() const { return this->emissiveMapUri; }
void RemoteMaterial::SetEmissiveMap(
    const std::string &_emissiveMap,
    const std::shared_ptr<const common::Image> &_img)
{
  this->emissiveMapUri = _emissiveMap;
  this->emissiveMapImg = _img;
  this->hasPbr = true;
  this->MarkDirty();
}
std::shared_ptr<const common::Image> RemoteMaterial::EmissiveMapData() const
{
  return this->emissiveMapImg;
}
void RemoteMaterial::ClearEmissiveMap()
{
  this->emissiveMapUri.clear();
  this->emissiveMapImg.reset();
  this->MarkDirty();
}

//////////////////////////////////////////////////
bool RemoteMaterial::HasLightMap() const { return !this->lightMapUri.empty(); }
std::string RemoteMaterial::LightMap() const { return this->lightMapUri; }
unsigned int RemoteMaterial::LightMapTexCoordSet() const
{
  return this->lightMapUvSet;
}
void RemoteMaterial::SetLightMap(
    const std::string &_lightMap,
    const std::shared_ptr<const common::Image> &_img,
    unsigned int _uvSet)
{
  this->lightMapUri = _lightMap;
  this->lightMapImg = _img;
  this->lightMapUvSet = _uvSet;
  this->hasPbr = true;
  this->MarkDirty();
}
std::shared_ptr<const common::Image> RemoteMaterial::LightMapData() const
{
  return this->lightMapImg;
}
void RemoteMaterial::ClearLightMap()
{
  this->lightMapUri.clear();
  this->lightMapImg.reset();
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::CopyFrom(ConstMaterialPtr _material)
{
  if (!_material)
    return;
  BaseMaterial<RemoteObject>::CopyFrom(_material);
  this->SetRoughness(_material->Roughness());
  this->SetMetalness(_material->Metalness());
  if (_material->HasTexture())
    this->SetTexture(_material->Texture(), _material->TextureData());
  if (_material->HasNormalMap())
    this->SetNormalMap(_material->NormalMap(), _material->NormalMapData());
  if (_material->HasRoughnessMap())
    this->SetRoughnessMap(
        _material->RoughnessMap(), _material->RoughnessMapData());
  if (_material->HasMetalnessMap())
    this->SetMetalnessMap(
        _material->MetalnessMap(), _material->MetalnessMapData());
  if (_material->HasEnvironmentMap())
    this->SetEnvironmentMap(
        _material->EnvironmentMap(), _material->EnvironmentMapData());
  if (_material->HasEmissiveMap())
    this->SetEmissiveMap(
        _material->EmissiveMap(), _material->EmissiveMapData());
  if (_material->HasLightMap())
    this->SetLightMap(
        _material->LightMap(), _material->LightMapData(),
        _material->LightMapTexCoordSet());
  if (auto rm = std::dynamic_pointer_cast<const RemoteMaterial>(_material))
  {
    this->extProps = rm->extProps;
    this->hasPbr = rm->hasPbr;
  }
  else
  {
    this->hasPbr = (_material->Type() == MaterialType::MT_PBS);
  }
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::CopyFrom(const common::Material &_material)
{
  BaseMaterial<RemoteObject>::CopyFrom(_material);
  if (const common::Pbr *pbr = _material.PbrMaterial())
  {
    this->hasPbr = true;
    this->roughnessVal = static_cast<float>(pbr->Roughness());
    this->metalnessVal = static_cast<float>(pbr->Metalness());
    if (!pbr->AlbedoMap().empty())
      this->textureUri = pbr->AlbedoMap();
    if (!pbr->NormalMap().empty())
      this->normalMapUri = pbr->NormalMap();
    if (!pbr->RoughnessMap().empty())
      this->roughnessMapUri = pbr->RoughnessMap();
    if (!pbr->MetalnessMap().empty())
      this->metalnessMapUri = pbr->MetalnessMap();
    if (!pbr->EnvironmentMap().empty())
      this->environmentMapUri = pbr->EnvironmentMap();
    if (!pbr->EmissiveMap().empty())
      this->emissiveMapUri = pbr->EmissiveMap();
    if (!pbr->LightMap().empty())
    {
      this->lightMapUri = pbr->LightMap();
      this->lightMapUvSet = pbr->LightMapTexCoordSet();
    }
  }
  this->MarkDirty();
}

//////////////////////////////////////////////////
void RemoteMaterial::Destroy()
{
  if (this->scene)
    this->scene->MarkMaterialDestroyed(static_cast<uint64_t>(this->id));
  BaseMaterial<RemoteObject>::Destroy();
}

//////////////////////////////////////////////////
void RemoteMaterial::SetExtensionProperty(const remote::PropertyKV &_prop)
{
  for (auto &kv : this->extProps)
  {
    if (kv.key == _prop.key)
    {
      kv = _prop;
      this->MarkDirty();
      return;
    }
  }
  this->extProps.push_back(_prop);
  this->MarkDirty();
}

//////////////////////////////////////////////////
remote::MaterialUpsert RemoteMaterial::ToWire() const
{
  remote::MaterialUpsert out;
  out.material_id = static_cast<uint64_t>(this->id);
  out.name = this->name;
  out.ambient[0] = this->ambient.R();
  out.ambient[1] = this->ambient.G();
  out.ambient[2] = this->ambient.B();
  out.ambient[3] = this->ambient.A();
  out.diffuse[0] = this->diffuse.R();
  out.diffuse[1] = this->diffuse.G();
  out.diffuse[2] = this->diffuse.B();
  out.diffuse[3] = this->diffuse.A();
  out.specular[0] = this->specular.R();
  out.specular[1] = this->specular.G();
  out.specular[2] = this->specular.B();
  out.specular[3] = this->specular.A();
  out.emissive[0] = this->emissive.R();
  out.emissive[1] = this->emissive.G();
  out.emissive[2] = this->emissive.B();
  out.emissive[3] = this->emissive.A();
  out.shininess = static_cast<float>(this->shininess);
  out.transparency = static_cast<float>(this->transparency);
  out.metallic = this->metalnessVal;
  out.roughness = this->roughnessVal;
  out.alpha_cutoff = static_cast<float>(this->alphaThreshold);
  if (this->textureAlphaEnabled)
    out.alpha_mode = remote::AlphaMode::Mask;
  else if (this->transparency > 0.001 || this->diffuse.A() < 0.999f)
    out.alpha_mode = remote::AlphaMode::Blend;
  else
    out.alpha_mode = remote::AlphaMode::Opaque;
  out.lighting_enabled = this->lightingEnabled;
  out.depth_check_enabled = this->depthCheckEnabled;
  out.depth_write_enabled = this->depthWriteEnabled;
  out.double_sided = this->twoSidedEnabled;
  out.cast_shadows = this->castShadows;
  out.receive_shadows = this->receiveShadows;
  out.render_order = static_cast<float>(this->renderOrder);
  out.albedo_map = MakeTexAssetRef(this->textureUri);
  out.normal_map = MakeTexAssetRef(this->normalMapUri);
  out.roughness_map = MakeTexAssetRef(this->roughnessMapUri);
  out.metalness_map = MakeTexAssetRef(this->metalnessMapUri);
  out.emissive_map = MakeTexAssetRef(this->emissiveMapUri);
  out.light_map = MakeTexAssetRef(this->lightMapUri);
  out.properties = this->extProps;
  if (!this->environmentMapUri.empty())
  {
    out.properties.push_back(remote::PropertyKV::String(
        remote::props::kHdriUri, this->environmentMapUri));
  }
  return out;
}
