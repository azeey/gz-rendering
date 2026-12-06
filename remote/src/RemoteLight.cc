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
#include "gz/rendering/remote/RemoteLight.hh"
#include "gz/rendering/remote/RemoteScene.hh"

using namespace gz;
using namespace rendering;

//////////////////////////////////////////////////
RemoteLight::RemoteLight() = default;
RemoteLight::~RemoteLight() = default;

void RemoteLight::Init()
{
  BaseLight<RemoteNode>::Init();
  this->Reset();
  this->MarkLightDirty();
}

void RemoteLight::MarkLightDirty()
{
  if (this->scene && !this->mirrored)
    this->scene->MarkLightDirty(static_cast<uint64_t>(this->id));
}

math::Color RemoteLight::DiffuseColor() const { return this->diffuseColor; }
void RemoteLight::SetDiffuseColor(const math::Color &_color)
{
  this->diffuseColor = _color;
  this->MarkLightDirty();
}

math::Color RemoteLight::SpecularColor() const { return this->specularColor; }
void RemoteLight::SetSpecularColor(const math::Color &_color)
{
  this->specularColor = _color;
  this->MarkLightDirty();
}

double RemoteLight::AttenuationConstant() const { return this->attenConstant; }
void RemoteLight::SetAttenuationConstant(double _value)
{
  this->attenConstant = _value;
  this->MarkLightDirty();
}

double RemoteLight::AttenuationLinear() const { return this->attenLinear; }
void RemoteLight::SetAttenuationLinear(double _value)
{
  this->attenLinear = _value;
  this->MarkLightDirty();
}

double RemoteLight::AttenuationQuadratic() const { return this->attenQuadratic; }
void RemoteLight::SetAttenuationQuadratic(double _value)
{
  this->attenQuadratic = _value;
  this->MarkLightDirty();
}

double RemoteLight::AttenuationRange() const { return this->attenRange; }
void RemoteLight::SetAttenuationRange(double _range)
{
  this->attenRange = _range;
  this->MarkLightDirty();
}

bool RemoteLight::CastShadows() const { return this->castShadows; }
void RemoteLight::SetCastShadows(bool _castShadows)
{
  this->castShadows = _castShadows;
  this->MarkLightDirty();
}

double RemoteLight::Intensity() const { return this->intensity; }
void RemoteLight::SetIntensity(double _intensity)
{
  this->intensity = _intensity;
  this->MarkLightDirty();
}

void RemoteLight::Destroy()
{
  if (this->scene && !this->mirrored)
    this->scene->MarkLightDestroyed(static_cast<uint64_t>(this->id));
  BaseLight<RemoteNode>::Destroy();
}

void RemoteLight::SetLightKind(remote::LightKind _kind)
{
  this->lightKind = _kind;
  this->MarkLightDirty();
}

void RemoteLight::SetExtensionProperty(const remote::PropertyKV &_prop)
{
  for (auto &kv : this->extProps)
  {
    if (kv.key == _prop.key)
    {
      kv = _prop;
      this->MarkLightDirty();
      return;
    }
  }
  this->extProps.push_back(_prop);
  this->MarkLightDirty();
}

remote::LightUpsert RemoteLight::ToWire() const
{
  remote::LightUpsert out;
  out.light_id = static_cast<uint64_t>(this->id);
  const uint64_t rootId = (this->scene && this->scene->RootVisual())
      ? static_cast<uint64_t>(this->scene->RootVisual()->Id()) : 0ull;
  math::Pose3d wirePose;
  math::Vector3d wireScale;
  this->ComputeWireTransform(rootId, out.parent_id, wirePose, wireScale);
  out.name = this->name;
  out.kind = this->lightKind;
  out.local_pose.px = wirePose.Pos().X();
  out.local_pose.py = wirePose.Pos().Y();
  out.local_pose.pz = wirePose.Pos().Z();
  out.local_pose.qx = wirePose.Rot().X();
  out.local_pose.qy = wirePose.Rot().Y();
  out.local_pose.qz = wirePose.Rot().Z();
  out.local_pose.qw = wirePose.Rot().W();
  out.direction.x = static_cast<float>(this->direction.X());
  out.direction.y = static_cast<float>(this->direction.Y());
  out.direction.z = static_cast<float>(this->direction.Z());
  out.diffuse[0] = this->diffuseColor.R();
  out.diffuse[1] = this->diffuseColor.G();
  out.diffuse[2] = this->diffuseColor.B();
  out.diffuse[3] = this->diffuseColor.A();
  out.specular[0] = this->specularColor.R();
  out.specular[1] = this->specularColor.G();
  out.specular[2] = this->specularColor.B();
  out.specular[3] = this->specularColor.A();
  out.intensity = static_cast<float>(this->intensity);
  out.range = static_cast<float>(this->attenRange);
  out.atten_constant = static_cast<float>(this->attenConstant);
  out.atten_linear = static_cast<float>(this->attenLinear);
  out.atten_quadratic = static_cast<float>(this->attenQuadratic);
  out.spot_inner_angle = static_cast<float>(this->innerAngle.Radian());
  out.spot_outer_angle = static_cast<float>(this->outerAngle.Radian());
  out.spot_falloff = static_cast<float>(this->falloff);
  out.cast_shadows = this->castShadows;
  out.properties = this->extProps;
  return out;
}

//////////////////////////////////////////////////
RemoteDirectionalLight::RemoteDirectionalLight()
{
  this->lightKind = remote::LightKind::Directional;
}
RemoteDirectionalLight::~RemoteDirectionalLight() = default;

void RemoteDirectionalLight::Init()
{
  this->lightKind = remote::LightKind::Directional;
  BaseDirectionalLight<RemoteLight>::Init();
  this->Reset();
  this->MarkLightDirty();
}

math::Vector3d RemoteDirectionalLight::Direction() const
{
  return this->direction;
}

void RemoteDirectionalLight::SetDirection(const math::Vector3d &_dir)
{
  this->direction = _dir;
  this->MarkLightDirty();
}

//////////////////////////////////////////////////
RemotePointLight::RemotePointLight()
{
  this->lightKind = remote::LightKind::Point;
}
RemotePointLight::~RemotePointLight() = default;

void RemotePointLight::Init()
{
  this->lightKind = remote::LightKind::Point;
  BasePointLight<RemoteLight>::Init();
  this->MarkLightDirty();
}

//////////////////////////////////////////////////
RemoteSpotLight::RemoteSpotLight()
{
  this->lightKind = remote::LightKind::Spot;
}
RemoteSpotLight::~RemoteSpotLight() = default;

void RemoteSpotLight::Init()
{
  this->lightKind = remote::LightKind::Spot;
  BaseSpotLight<RemoteLight>::Init();
  this->Reset();
  this->MarkLightDirty();
}

math::Vector3d RemoteSpotLight::Direction() const { return this->direction; }
void RemoteSpotLight::SetDirection(const math::Vector3d &_dir)
{
  this->direction = _dir;
  this->MarkLightDirty();
}

math::Angle RemoteSpotLight::InnerAngle() const { return this->innerAngle; }
void RemoteSpotLight::SetInnerAngle(const math::Angle &_angle)
{
  this->innerAngle = _angle;
  this->MarkLightDirty();
}

math::Angle RemoteSpotLight::OuterAngle() const { return this->outerAngle; }
void RemoteSpotLight::SetOuterAngle(const math::Angle &_angle)
{
  this->outerAngle = _angle;
  this->MarkLightDirty();
}

double RemoteSpotLight::Falloff() const { return this->falloff; }
void RemoteSpotLight::SetFalloff(double _falloff)
{
  this->falloff = _falloff;
  this->MarkLightDirty();
}
