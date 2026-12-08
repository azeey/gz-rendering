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
#include <cmath>
#include <limits>

#include "gz/rendering/Utils.hh"
#include "gz/rendering/remote/RemoteMaterial.hh"
#include "gz/rendering/remote/RemoteScene.hh"
#include "gz/rendering/remote/RemoteVisual.hh"

using namespace gz;
using namespace rendering;

namespace
{
  bool IsValidAxisAlignedBox(const math::AxisAlignedBox &_box)
  {
    const auto &mn = _box.Min();
    const auto &mx = _box.Max();
    if (!mn.IsFinite() || !mx.IsFinite())
      return false;
    if (mn.X() > mx.X() || mn.Y() > mx.Y() || mn.Z() > mx.Z())
      return false;
    return !(mn == math::Vector3d::Zero && mx == math::Vector3d::Zero);
  }
}  // namespace

//////////////////////////////////////////////////
// RemoteVisual
//////////////////////////////////////////////////
RemoteVisual::RemoteVisual()
{
}

RemoteVisual::~RemoteVisual()
{
}

void RemoteVisual::Init()
{
  BaseVisual<RemoteNode>::Init();
  this->geometries = std::make_shared<RemoteGeometryStore>();
}

RemoteVisualPtr RemoteVisual::SharedThis()
{
  return std::dynamic_pointer_cast<RemoteVisual>(this->shared_from_this());
}

GeometryStorePtr RemoteVisual::Geometries() const
{
  return this->geometries;
}

bool RemoteVisual::AttachChild(NodePtr _child)
{
  if (!RemoteNode::AttachChild(_child))
    return false;
  if (auto childVis = std::dynamic_pointer_cast<RemoteVisual>(_child))
  {
    if (!childVis->IsMirrored() &&
        (this->guiOnly || this->visibilityFlags == GZ_VISIBILITY_GUI))
    {
      childVis->SetGuiOnly(true);
    }
  }
  return true;
}

bool RemoteVisual::AttachGeometry(GeometryPtr _geometry)
{
  auto derived = std::dynamic_pointer_cast<RemoteGeometry>(_geometry);
  if (!derived)
    return false;
  derived->SetParent(this->SharedThis());
  if (this->scene && !this->mirrored)
    this->scene->MarkNodeCreated(static_cast<uint64_t>(this->id));
  return true;
}

bool RemoteVisual::DetachGeometry(GeometryPtr _geometry)
{
  auto derived = std::dynamic_pointer_cast<RemoteGeometry>(_geometry);
  if (!derived)
    return false;
  derived->SetParent(nullptr);
  if (this->scene && !this->mirrored)
    this->scene->MarkNodeCreated(static_cast<uint64_t>(this->id));
  return true;
}

void RemoteVisual::SetMaterial(MaterialPtr _material, bool _unique)
{
  BaseVisual<RemoteNode>::SetMaterial(_material, _unique);
  if (!this->scene)
    return;

  if (this->mirrored)
  {
    // Emit a VisualFlagsUpdate for mirrored world/* visuals (e.g. SetTransparent)
    remote::VisualFlagsUpdate f;
    f.visual_id = this->RemoteVisualId();
    f.entity_id = this->remoteEntityId;
    if (this->material)
    {
      f.mask_bits |= remote::kVisualFlagTransparency |
                     remote::kVisualFlagDepthCheck |
                     remote::kVisualFlagMaterial;
      f.transparency_override = static_cast<float>(this->material->Transparency());
      f.depth_check_enabled = this->material->DepthCheckEnabled();
      f.material_id = static_cast<uint64_t>(this->material->Id());
    }
    this->scene->QueueVisualFlagsUpdate(f);
  }
  else
  {
    this->scene->MarkNodeCreated(static_cast<uint64_t>(this->id));
  }
}

void RemoteVisual::SetWireframe(bool _show)
{
  this->wireframe = _show;
  if (this->scene)
  {
    remote::VisualFlagsUpdate f;
    f.visual_id = this->RemoteVisualId();
    f.entity_id = this->remoteEntityId;
    f.mask_bits = remote::kVisualFlagWireframe;
    f.wireframe = _show;
    this->scene->QueueVisualFlagsUpdate(f);
  }

  // Cascade wireframe mode to child visuals (e.g. SceneManager's "<name>_geom"
  // offset sub-visuals), while preserving GUI-only debug overlays (COM,
  // Inertia, Joint, Frame, WireBox) attached under non-GUI links/visuals.
  const bool selfGuiOnly =
      this->guiOnly || this->visibilityFlags == GZ_VISIBILITY_GUI;
  if (this->children)
  {
    for (unsigned int i = 0; i < this->children->Size(); ++i)
    {
      auto childVis = std::dynamic_pointer_cast<RemoteVisual>(
          this->children->GetByIndex(i));
      if (!childVis)
        continue;
      const bool childGuiOnly =
          childVis->IsGuiOnly() ||
          childVis->VisibilityFlags() == GZ_VISIBILITY_GUI;
      if (!selfGuiOnly && childGuiOnly)
        continue;
      childVis->SetWireframe(_show);
    }
  }
}

bool RemoteVisual::Wireframe() const
{
  return this->wireframe;
}

void RemoteVisual::SetVisible(bool _visible)
{
  if (this->visible != _visible)
  {
    this->visible = _visible;
    if (this->scene)
    {
      remote::VisualFlagsUpdate f;
      f.visual_id = this->RemoteVisualId();
      f.entity_id = this->remoteEntityId;
      f.mask_bits = remote::kVisualFlagVisible;
      f.visible = _visible;
      this->scene->QueueVisualFlagsUpdate(f);
    }
  }

  // Match Ogre2Visual::SetVisible(): cascade visibility to child visuals so
  // composite visuals (e.g. BaseArrowVisual) toggle Head/Shaft while letting
  // overrides keep Rotation hidden.
  if (this->children)
  {
    for (unsigned int i = 0; i < this->children->Size(); ++i)
    {
      auto childVis = std::dynamic_pointer_cast<Visual>(
          this->children->GetByIndex(i));
      if (childVis)
        childVis->SetVisible(_visible);
    }
  }
}

void RemoteVisual::SetStatic(bool _static)
{
  this->isStatic = _static;
}

bool RemoteVisual::Static() const
{
  return this->isStatic;
}

void RemoteVisual::SetVisibilityFlags(uint32_t _flags)
{
  BaseVisual<RemoteNode>::SetVisibilityFlags(_flags);
  if (!this->scene)
    return;
  remote::VisualFlagsUpdate f;
  f.visual_id = this->RemoteVisualId();
  f.entity_id = this->remoteEntityId;
  f.mask_bits = remote::kVisualFlagVisibilityMask;
  f.visibility_mask = _flags;
  this->scene->QueueVisualFlagsUpdate(f);
}

void RemoteVisual::SetGuiOnly(bool _guiOnly)
{
  const bool changed = (this->guiOnly != _guiOnly);
  RemoteNode::SetGuiOnly(_guiOnly);
  if (!_guiOnly)
    return;

  // Enforce GZ_VISIBILITY_GUI and cast_shadows=false across this visual and
  // its subtree so GUI-only helpers never leak into sensors or cast shadows.
  if (this->visibilityFlags != GZ_VISIBILITY_GUI)
  {
    this->SetVisibilityFlags(GZ_VISIBILITY_GUI);
  }
  else if (changed && this->scene)
  {
    remote::VisualFlagsUpdate f;
    f.visual_id = this->RemoteVisualId();
    f.entity_id = this->remoteEntityId;
    f.mask_bits = remote::kVisualFlagVisibilityMask;
    f.visibility_mask = GZ_VISIBILITY_GUI;
    this->scene->QueueVisualFlagsUpdate(f);
  }

  if (this->scene)
  {
    remote::VisualFlagsUpdate sf;
    sf.visual_id = this->RemoteVisualId();
    sf.entity_id = this->remoteEntityId;
    sf.mask_bits = remote::kVisualFlagCastShadows;
    sf.cast_shadows = false;
    this->scene->QueueVisualFlagsUpdate(sf);
  }

  if (this->children)
  {
    for (unsigned int i = 0; i < this->children->Size(); ++i)
    {
      auto childVis = std::dynamic_pointer_cast<RemoteVisual>(
          this->children->GetByIndex(i));
      if (childVis && !childVis->IsMirrored())
        childVis->SetGuiOnly(true);
    }
  }
}

math::AxisAlignedBox RemoteVisual::BoundingBox() const
{
  if (this->hasCachedWorldBounds &&
      IsValidAxisAlignedBox(this->cachedWorldBounds))
  {
    return this->cachedWorldBounds;
  }
  if (this->hasCachedLocalBounds &&
      IsValidAxisAlignedBox(this->cachedLocalBounds))
  {
    return transformAxisAlignedBox(this->cachedLocalBounds, this->WorldPose());
  }
  math::AxisAlignedBox box;
  this->BoundsHelper(box, /*_local=*/false, this->WorldPose(), /*_isRoot=*/true);
  return box;
}

math::AxisAlignedBox RemoteVisual::LocalBoundingBox() const
{
  if (this->hasCachedLocalBounds &&
      IsValidAxisAlignedBox(this->cachedLocalBounds))
  {
    return this->cachedLocalBounds;
  }

  math::AxisAlignedBox box;
  this->BoundsHelper(box, /*_local=*/true, this->WorldPose(), /*_isRoot=*/true);
  if (IsValidAxisAlignedBox(box))
    return box;

  if (this->hasCachedWorldBounds &&
      IsValidAxisAlignedBox(this->cachedWorldBounds))
  {
    // Never return raw world-space bounds as local bounds; transform into
    // this visual's local frame as a conservative fallback.
    return transformAxisAlignedBox(
        this->cachedWorldBounds, this->WorldPose().Inverse());
  }
  return box;
}

void RemoteVisual::BoundsHelper(
    math::AxisAlignedBox &_box, bool _local,
    const math::Pose3d &_rootPose, bool _isRoot) const
{
  if (this->mirrored)
  {
    if (!_isRoot)
    {
      if (_local && this->hasCachedLocalBounds &&
          IsValidAxisAlignedBox(this->cachedLocalBounds))
      {
        const math::Pose3d relPose = _rootPose.Inverse() * this->WorldPose();
        _box.Merge(transformAxisAlignedBox(this->cachedLocalBounds, relPose));
        return;
      }
      if (!_local && this->hasCachedWorldBounds &&
          IsValidAxisAlignedBox(this->cachedWorldBounds))
      {
        _box.Merge(this->cachedWorldBounds);
        return;
      }
    }

    bool mergedFromMirroredChildren = false;
    if (this->children)
    {
      for (unsigned int i = 0; i < this->children->Size(); ++i)
      {
        auto childVis = std::dynamic_pointer_cast<RemoteVisual>(
            this->children->GetByIndex(i));
        // Ignore non-mirrored GUI overlay children (e.g. selection WireBox)
        // when computing a mirrored world entity's bounding box.
        if (childVis && childVis->IsMirrored())
        {
          math::AxisAlignedBox childAcc;
          childVis->BoundsHelper(childAcc, _local, _rootPose, /*_isRoot=*/false);
          if (IsValidAxisAlignedBox(childAcc))
          {
            _box.Merge(childAcc);
            mergedFromMirroredChildren = true;
          }
        }
      }
    }

    if (!mergedFromMirroredChildren && !_isRoot)
    {
      if (_local && this->hasCachedWorldBounds &&
          IsValidAxisAlignedBox(this->cachedWorldBounds))
      {
        _box.Merge(transformAxisAlignedBox(
            this->cachedWorldBounds, _rootPose.Inverse()));
      }
      else if (!_local && this->hasCachedLocalBounds &&
               IsValidAxisAlignedBox(this->cachedLocalBounds))
      {
        _box.Merge(transformAxisAlignedBox(
            this->cachedLocalBounds, this->WorldPose()));
      }
    }
    return;
  }

  // Non-mirrored local shadow-graph visual
  if (!_isRoot && (this->visibilityFlags == GZ_VISIBILITY_GUI || this->guiOnly))
    return;

  const math::Vector3d scale = this->WorldScale();
  if (this->geometries)
  {
    const math::Pose3d transform =
        _local ? (_rootPose.Inverse() * this->WorldPose()) : this->WorldPose();
    for (unsigned int i = 0; i < this->geometries->Size(); ++i)
    {
      auto geom = std::dynamic_pointer_cast<RemoteGeometry>(
          this->geometries->GetByIndex(i));
      if (!geom)
        continue;
      const auto lb = geom->LocalBoundingBox();
      if (!IsValidAxisAlignedBox(lb))
        continue;
      const math::AxisAlignedBox scaled(lb.Min() * scale, lb.Max() * scale);
      _box.Merge(transformAxisAlignedBox(scaled, transform));
    }
  }
  if (this->children)
  {
    for (unsigned int i = 0; i < this->children->Size(); ++i)
    {
      auto childVis = std::dynamic_pointer_cast<RemoteVisual>(
          this->children->GetByIndex(i));
      if (childVis)
      {
        childVis->BoundsHelper(_box, _local, _rootPose, /*_isRoot=*/false);
      }
    }
  }
}

void RemoteVisual::Destroy()
{
  BaseVisual<RemoteNode>::Destroy();
  if (this->geometries)
    this->geometries->RemoveAll();
}

remote::NodeUpsert RemoteVisual::ToNodeUpsert() const
{
  remote::NodeUpsert out;
  out.node_id = static_cast<uint64_t>(this->id);

  const uint64_t rootId = (this->scene && this->scene->RootVisual())
      ? static_cast<uint64_t>(this->scene->RootVisual()->Id()) : 0ull;
  math::Pose3d wirePose;
  math::Vector3d wireScale;
  this->ComputeWireTransform(rootId, out.parent_id, wirePose, wireScale);

  out.entity_id = this->remoteEntityId;
  out.name = this->name;
  out.is_visual = true;

  out.local_pose.px = wirePose.Pos().X();
  out.local_pose.py = wirePose.Pos().Y();
  out.local_pose.pz = wirePose.Pos().Z();
  out.local_pose.qx = wirePose.Rot().X();
  out.local_pose.qy = wirePose.Rot().Y();
  out.local_pose.qz = wirePose.Rot().Z();
  out.local_pose.qw = wirePose.Rot().W();

  out.local_scale.x = wireScale.X();
  out.local_scale.y = wireScale.Y();
  out.local_scale.z = wireScale.Z();

  // Resolve effective material from visual OR first attached geometry
  // (SceneManager::CreateVisual / CreateCollision attach material to geom).
  MaterialPtr effMat = this->material;
  RemoteGeometryPtr primaryGeom;
  if (this->geometries && this->geometries->Size() > 0u)
  {
    primaryGeom = std::dynamic_pointer_cast<RemoteGeometry>(
        this->geometries->GetByIndex(0u));
    if (!effMat && primaryGeom)
      effMat = primaryGeom->Material();
  }
  if (effMat)
  {
    out.material_id = static_cast<uint64_t>(effMat->Id());
    out.cast_shadows = effMat->CastShadows();
    out.depth_check_enabled = effMat->DepthCheckEnabled();
    out.transparency = static_cast<float>(effMat->Transparency());
  }

  const bool effectiveGuiOnly =
      this->guiOnly || this->visibilityFlags == GZ_VISIBILITY_GUI;
  out.visibility_flags =
      effectiveGuiOnly ? GZ_VISIBILITY_GUI : this->visibilityFlags;
  out.visible = this->visible;
  out.wireframe = this->wireframe;

  auto extractFloat = [](const Variant &_v, float &_out) -> bool
  {
    if (const auto *pFloat = std::get_if<float>(&_v))
    {
      _out = *pFloat;
      return true;
    }
    if (const auto *pDouble = std::get_if<double>(&_v))
    {
      _out = static_cast<float>(*pDouble);
      return true;
    }
    if (const auto *pInt = std::get_if<int>(&_v))
    {
      _out = static_cast<float>(*pInt);
      return true;
    }
    if (const auto *pUint = std::get_if<unsigned int>(&_v))
    {
      _out = static_cast<float>(*pUint);
      return true;
    }
    return false;
  };

  if (this->HasUserData("label"))
  {
    const Variant v = this->UserData("label");
    if (const auto *pInt = std::get_if<int>(&v))
      out.label = static_cast<uint32_t>(*pInt);
    else if (const auto *pUint = std::get_if<unsigned int>(&v))
      out.label = static_cast<uint32_t>(*pUint);
    else if (const auto *pI64 = std::get_if<int64_t>(&v))
      out.label = static_cast<uint32_t>(*pI64);
    else if (const auto *pU64 = std::get_if<uint64_t>(&v))
      out.label = static_cast<uint32_t>(*pU64);
  }

  if (this->HasUserData("temperature"))
  {
    const Variant v = this->UserData("temperature");
    float tempVal = 0.0f;
    if (extractFloat(v, tempVal))
    {
      out.has_temperature = true;
      out.temperature = tempVal;
    }
    else if (const auto *pStr = std::get_if<std::string>(&v))
    {
      if (!pStr->empty())
      {
        out.properties.push_back(remote::PropertyKV::String(
            remote::props::kTemperatureMapUri, *pStr));
      }
    }
  }

  if (this->HasUserData("minTemp"))
  {
    float minT = 0.0f;
    if (extractFloat(this->UserData("minTemp"), minT))
    {
      out.properties.push_back(remote::PropertyKV::Float(
          remote::props::kTemperatureMin, minT));
    }
  }

  if (this->HasUserData("maxTemp"))
  {
    float maxT = 0.0f;
    if (extractFloat(this->UserData("maxTemp"), maxT))
    {
      out.properties.push_back(remote::PropertyKV::Float(
          remote::props::kTemperatureMax, maxT));
    }
  }

  if (this->HasUserData("laser_retro"))
  {
    float retro = 0.0f;
    if (extractFloat(this->UserData("laser_retro"), retro))
    {
      retro = std::clamp(retro, 0.0f, 2000.0f);
      out.properties.push_back(remote::PropertyKV::Float(
          remote::props::kLaserRetro, retro));
    }
  }

  // Top-level model visual ID directly under scene root (used by backends for
  // panoptic instance grouping and multi-link bounding-box merging).
  {
    uint64_t topId = static_cast<uint64_t>(this->id);
    if (rootId != 0ull && topId != rootId)
    {
      NodePtr cur = this->Parent();
      int guard = 0;
      while (cur && static_cast<uint64_t>(cur->Id()) != rootId && guard++ < 64)
      {
        topId = static_cast<uint64_t>(cur->Id());
        cur = cur->Parent();
      }
    }
    out.properties.push_back(remote::PropertyKV::Int64(
        remote::props::kTopLevelNodeId, static_cast<int64_t>(topId)));
  }

  if (primaryGeom)
    primaryGeom->PopulateNodeUpsert(out);

  if (effectiveGuiOnly)
    out.cast_shadows = false;
  return out;
}

//////////////////////////////////////////////////
// RemoteJointVisual
//////////////////////////////////////////////////
void RemoteJointVisual::Init()
{
  BaseJointVisual<RemoteVisual>::Init();
  this->SetGuiOnly(true);
}

//////////////////////////////////////////////////
// RemoteCOMVisual
//////////////////////////////////////////////////
void RemoteCOMVisual::Init()
{
  BaseCOMVisual<RemoteVisual>::Init();
  this->SetGuiOnly(true);
}

void RemoteCOMVisual::Destroy()
{
  if (this->sphereVis)
  {
    this->sphereVis->Destroy();
    this->sphereVis.reset();
  }
  if (this->crossLines)
  {
    this->crossLines->Destroy();
    this->crossLines.reset();
  }
  if (this->ownsComMaterial && this->comMaterial && this->scene)
  {
    this->scene->DestroyMaterial(this->comMaterial);
  }
  this->comMaterial.reset();
  this->ownsComMaterial = false;
  BaseCOMVisual<RemoteVisual>::Destroy();
}

void RemoteCOMVisual::SetMaterial(MaterialPtr _material, bool _unique)
{
  if (!_material)
    return;
  MaterialPtr mat = _unique ? _material->Clone() : _material;
  auto derived = std::dynamic_pointer_cast<RemoteMaterial>(mat);
  if (!derived)
    return;
  if (this->ownsComMaterial && this->comMaterial && this->scene &&
      this->comMaterial != derived)
  {
    this->scene->DestroyMaterial(this->comMaterial);
  }
  this->comMaterial = derived;
  this->ownsComMaterial = _unique;
  if (this->crossLines)
    this->crossLines->SetMaterial(this->comMaterial, false);
}

MaterialPtr RemoteCOMVisual::Material() const
{
  return this->comMaterial;
}

void RemoteCOMVisual::CreateVisual()
{
  if (!this->scene)
    return;

  if (!this->crossLines)
  {
    this->crossLines = std::make_shared<RemoteDynamicGeometry>(
        this->scene, this->scene->NextDynamicGeomId());
    this->scene->RegisterDynamicGeometry(this->crossLines);
    this->crossLines->SetParentVisualId(static_cast<uint64_t>(this->id));
  }

  if (!this->sphereVis)
  {
    this->sphereVis = std::dynamic_pointer_cast<RemoteVisual>(
        this->scene->CreateVisual());
    if (this->sphereVis)
    {
      auto sphere = this->scene->CreateSphere();
      this->sphereVis->AddGeometry(sphere);
      if (auto mat = this->scene->Material("Default/CoM"))
        this->sphereVis->SetMaterial(mat, false);
      this->sphereVis->SetInheritScale(false);
      this->sphereVis->SetVisible(this->visible);
      this->AddChild(this->sphereVis);
    }
  }

  const double r = this->SphereRadius();
  if (this->sphereVis)
  {
    this->sphereVis->SetLocalScale(math::Vector3d(r * 2.0, r * 2.0, r * 2.0));
    this->sphereVis->SetLocalPosition(this->inertiaPose.Pos());
    this->sphereVis->SetLocalRotation(this->inertiaPose.Rot());
  }

  if (!this->comMaterial)
  {
    if (auto baseMat = this->scene->Material("Default/TransGreen"))
      this->SetMaterial(baseMat, true);
  }
  else if (this->crossLines)
  {
    this->crossLines->SetMaterial(this->comMaterial, false);
  }

  // Span parent link's LocalBoundingBox (matching Ogre2COMVisual), with a
  // visible fallback extent if parent bounds are empty/degenerate.
  VisualPtr parentVis = std::dynamic_pointer_cast<Visual>(this->Parent());
  if (!parentVis && !this->parentName.empty())
    parentVis = this->scene->VisualByName(this->parentName);

  math::AxisAlignedBox box;
  if (parentVis)
    box = parentVis->LocalBoundingBox();

  const math::Vector3d pos = this->inertiaPose.Pos();
  const double minExt = std::max(r * 2.5, 0.15);
  double minX = pos.X() - minExt;
  double maxX = pos.X() + minExt;
  double minY = pos.Y() - minExt;
  double maxY = pos.Y() + minExt;
  double minZ = pos.Z() - minExt;
  double maxZ = pos.Z() + minExt;
  if (IsValidAxisAlignedBox(box))
  {
    minX = std::min(box.Min().X(), minX);
    maxX = std::max(box.Max().X(), maxX);
    minY = std::min(box.Min().Y(), minY);
    maxY = std::max(box.Max().Y(), maxY);
    minZ = std::min(box.Min().Z(), minZ);
    maxZ = std::max(box.Max().Z(), maxZ);
  }

  const math::Color col = this->comMaterial
      ? this->comMaterial->Diffuse() : math::Color::Green;
  this->crossLines->Clear();
  this->crossLines->SetOperationType(MarkerType::MT_LINE_LIST);
  this->crossLines->AddPoint(math::Vector3d(pos.X(), pos.Y(), minZ), col);
  this->crossLines->AddPoint(math::Vector3d(pos.X(), pos.Y(), maxZ), col);
  this->crossLines->AddPoint(math::Vector3d(pos.X(), minY, pos.Z()), col);
  this->crossLines->AddPoint(math::Vector3d(pos.X(), maxY, pos.Z()), col);
  this->crossLines->AddPoint(math::Vector3d(minX, pos.Y(), pos.Z()), col);
  this->crossLines->AddPoint(math::Vector3d(maxX, pos.Y(), pos.Z()), col);
  this->crossLines->Update();
}

void RemoteCOMVisual::PreRender()
{
  BaseCOMVisual<RemoteVisual>::PreRender();
  if (this->HasParent() && this->parentName.empty())
    this->parentName = this->Parent()->Name();

  if (this->dirtyCOMVisual && !this->parentName.empty())
  {
    if (this->HasParent())
      this->parentName = this->Parent()->Name();
    this->CreateVisual();
    this->dirtyCOMVisual = false;
  }
}

VisualPtr RemoteCOMVisual::SphereVisual() const
{
  return this->sphereVis;
}

//////////////////////////////////////////////////
// RemoteInertiaVisual
//////////////////////////////////////////////////
void RemoteInertiaVisual::Init()
{
  BaseInertiaVisual<RemoteVisual>::Init();
  this->SetGuiOnly(true);
}

void RemoteInertiaVisual::Destroy()
{
  if (this->boxVis)
  {
    this->boxVis->Destroy();
    this->boxVis.reset();
  }
  if (this->crossLines)
  {
    this->crossLines->Destroy();
    this->crossLines.reset();
  }
  if (this->ownsInertiaMaterial && this->inertiaMaterial && this->scene)
  {
    this->scene->DestroyMaterial(this->inertiaMaterial);
  }
  this->inertiaMaterial.reset();
  this->ownsInertiaMaterial = false;
  BaseInertiaVisual<RemoteVisual>::Destroy();
}

void RemoteInertiaVisual::SetMaterial(MaterialPtr _material, bool _unique)
{
  if (!_material)
    return;
  MaterialPtr mat = _unique ? _material->Clone() : _material;
  auto derived = std::dynamic_pointer_cast<RemoteMaterial>(mat);
  if (!derived)
    return;
  if (this->ownsInertiaMaterial && this->inertiaMaterial && this->scene &&
      this->inertiaMaterial != derived)
  {
    this->scene->DestroyMaterial(this->inertiaMaterial);
  }
  this->inertiaMaterial = derived;
  this->ownsInertiaMaterial = _unique;
  if (this->crossLines)
    this->crossLines->SetMaterial(this->inertiaMaterial, false);
}

MaterialPtr RemoteInertiaVisual::Material() const
{
  return this->inertiaMaterial;
}

void RemoteInertiaVisual::Load(
    const math::Pose3d &_pose, const math::Vector3d &_scale)
{
  if (!this->scene)
    return;

  if (!this->crossLines)
  {
    this->crossLines = std::make_shared<RemoteDynamicGeometry>(
        this->scene, this->scene->NextDynamicGeomId());
    this->scene->RegisterDynamicGeometry(this->crossLines);
    this->crossLines->SetParentVisualId(static_cast<uint64_t>(this->id));
  }

  if (!this->boxVis)
  {
    this->boxVis = std::dynamic_pointer_cast<RemoteVisual>(
        this->scene->CreateVisual());
    if (this->boxVis)
    {
      auto box = this->scene->CreateBox();
      this->boxVis->AddGeometry(box);
      if (auto mat = this->scene->Material("Default/TransPurple"))
        this->boxVis->SetMaterial(mat, false);
      this->boxVis->SetInheritScale(false);
      this->boxVis->SetVisible(this->visible);
      this->AddChild(this->boxVis);
    }
  }

  if (!this->inertiaMaterial)
  {
    if (auto baseMat = this->scene->Material("Default/TransGreen"))
      this->SetMaterial(baseMat, true);
  }
  else if (this->crossLines)
  {
    this->crossLines->SetMaterial(this->inertiaMaterial, false);
  }

  // 6 principal-axis crosshair endpoints matching Ogre2InertiaVisual
  math::Vector3d p1(0.0, 0.0, -2.0 * _scale.Z());
  math::Vector3d p2(0.0, 0.0,  2.0 * _scale.Z());
  math::Vector3d p3(0.0, -2.0 * _scale.Y(), 0.0);
  math::Vector3d p4(0.0,  2.0 * _scale.Y(), 0.0);
  math::Vector3d p5(-2.0 * _scale.X(), 0.0, 0.0);
  math::Vector3d p6( 2.0 * _scale.X(), 0.0, 0.0);
  p1 = _pose.Rot().RotateVector(p1) + _pose.Pos();
  p2 = _pose.Rot().RotateVector(p2) + _pose.Pos();
  p3 = _pose.Rot().RotateVector(p3) + _pose.Pos();
  p4 = _pose.Rot().RotateVector(p4) + _pose.Pos();
  p5 = _pose.Rot().RotateVector(p5) + _pose.Pos();
  p6 = _pose.Rot().RotateVector(p6) + _pose.Pos();

  const math::Color col = this->inertiaMaterial
      ? this->inertiaMaterial->Diffuse() : math::Color::Green;
  this->crossLines->Clear();
  this->crossLines->SetOperationType(MarkerType::MT_LINE_LIST);
  this->crossLines->AddPoint(p1, col);
  this->crossLines->AddPoint(p2, col);
  this->crossLines->AddPoint(p3, col);
  this->crossLines->AddPoint(p4, col);
  this->crossLines->AddPoint(p5, col);
  this->crossLines->AddPoint(p6, col);
  this->crossLines->Update();

  if (this->boxVis)
  {
    this->boxVis->SetLocalScale(_scale);
    this->boxVis->SetLocalPosition(_pose.Pos());
    this->boxVis->SetLocalRotation(_pose.Rot());
  }
}

void RemoteInertiaVisual::PreRender()
{
  BaseInertiaVisual<RemoteVisual>::PreRender();
}

VisualPtr RemoteInertiaVisual::BoxVisual() const
{
  return this->boxVis;
}

//////////////////////////////////////////////////
// RemoteLightVisual
//////////////////////////////////////////////////
void RemoteLightVisual::Init()
{
  BaseLightVisual<RemoteVisual>::Init();
  this->SetGuiOnly(true);
  if (this->scene)
  {
    this->lines = std::make_shared<RemoteDynamicGeometry>(
        this->scene, this->scene->NextDynamicGeomId());
    this->scene->RegisterDynamicGeometry(this->lines);
    this->lines->SetParentVisualId(static_cast<uint64_t>(this->id));
    if (auto defaultMat = this->scene->Material("Default/TransGreen"))
      this->SetMaterial(defaultMat, false);
  }
}

void RemoteLightVisual::Destroy()
{
  if (this->lines)
  {
    this->lines->Destroy();
    this->lines.reset();
  }
  if (this->ownsLightMaterial && this->lightMaterial && this->scene)
  {
    this->scene->DestroyMaterial(this->lightMaterial);
  }
  this->lightMaterial.reset();
  this->ownsLightMaterial = false;
  BaseLightVisual<RemoteVisual>::Destroy();
}

void RemoteLightVisual::SetMaterial(MaterialPtr _material, bool _unique)
{
  if (!_material)
    return;
  MaterialPtr mat = _unique ? _material->Clone() : _material;
  auto derived = std::dynamic_pointer_cast<RemoteMaterial>(mat);
  if (!derived)
    return;
  if (this->ownsLightMaterial && this->lightMaterial && this->scene &&
      this->lightMaterial != derived)
  {
    this->scene->DestroyMaterial(this->lightMaterial);
  }
  this->lightMaterial = derived;
  this->ownsLightMaterial = _unique;
  if (this->lines)
    this->lines->SetMaterial(this->lightMaterial, false);
  this->dirtyLightVisual = true;
}

MaterialPtr RemoteLightVisual::Material() const
{
  return this->lightMaterial;
}

void RemoteLightVisual::PreRender()
{
  BaseLightVisual<RemoteVisual>::PreRender();
  if (this->dirtyLightVisual && this->lines)
  {
    if (!this->lightMaterial && this->scene)
    {
      if (auto defaultMat = this->scene->Material("Default/TransGreen"))
        this->SetMaterial(defaultMat, false);
    }
    const math::Color col = this->lightMaterial
        ? this->lightMaterial->Diffuse() : math::Color::Green;
    this->lines->Clear();
    this->lines->SetOperationType(MarkerType::MT_LINE_LIST);
    const auto pts = this->CreateVisualLines();
    for (const auto &pt : pts)
      this->lines->AddPoint(pt, col);
    this->lines->Update();
    this->dirtyLightVisual = false;
  }
}

//////////////////////////////////////////////////
// RemoteLidarVisual
//////////////////////////////////////////////////
void RemoteLidarVisual::Init()
{
  BaseLidarVisual<RemoteVisual>::Init();
  this->SetGuiOnly(true);
  if (this->scene)
  {
    this->pointsGeom = std::make_shared<RemoteDynamicGeometry>(
        this->scene, this->scene->NextDynamicGeomId());
    this->scene->RegisterDynamicGeometry(this->pointsGeom);
    this->pointsGeom->SetParentVisualId(static_cast<uint64_t>(this->id));
  }
}

void RemoteLidarVisual::PreRender()
{
  BaseLidarVisual<RemoteVisual>::PreRender();
  if (this->lidarDirty)
  {
    this->Update();
    this->lidarDirty = false;
  }
}

void RemoteLidarVisual::Destroy()
{
  if (this->pointsGeom)
  {
    this->pointsGeom->Destroy();
    this->pointsGeom.reset();
  }
  BaseLidarVisual<RemoteVisual>::Destroy();
}

void RemoteLidarVisual::ClearPoints()
{
  this->rawPoints.clear();
  this->rawColors.clear();
  if (this->pointsGeom)
  {
    this->pointsGeom->Clear();
    this->pointsGeom->Update();
  }
}

void RemoteLidarVisual::SetPoints(const std::vector<double> &_points)
{
  this->rawPoints = _points;
  this->rawColors.clear();
  this->lidarDirty = true;
}

void RemoteLidarVisual::SetPoints(
    const std::vector<double> &_points,
    const std::vector<math::Color> &_colors)
{
  this->rawPoints = _points;
  this->rawColors = _colors;
  this->lidarDirty = true;
}

void RemoteLidarVisual::Update()
{
  if (!this->pointsGeom)
    return;
  this->pointsGeom->Clear();
  const bool asLines = (this->lidarVisualType == LidarVisualType::LVT_RAY_LINES);
  this->pointsGeom->SetOperationType(
      asLines ? MarkerType::MT_LINE_LIST : MarkerType::MT_POINTS);

  const unsigned int hCount = std::max(1u, this->horizontalCount);
  const unsigned int vCount = std::max(1u, this->verticalCount);
  for (unsigned int v = 0; v < vCount; ++v)
  {
    const double vAngle = this->minVerticalAngle +
        static_cast<double>(v) * this->verticalAngleStep;
    for (unsigned int h = 0; h < hCount; ++h)
    {
      const size_t idx = static_cast<size_t>(v) * hCount + h;
      if (idx >= this->rawPoints.size())
        break;
      const double r = this->rawPoints[idx];
      if (!std::isfinite(r) || r < this->minRange || r > this->maxRange)
      {
        if (!this->displayNonHitting)
          continue;
      }
      const double clampedR = std::isfinite(r) ? r : this->maxRange;
      const double hAngle = this->minHorizontalAngle +
          static_cast<double>(h) * this->horizontalAngleStep;
      const math::Vector3d pt(
          clampedR * std::cos(vAngle) * std::cos(hAngle),
          clampedR * std::cos(vAngle) * std::sin(hAngle),
          clampedR * std::sin(vAngle));
      const math::Color col = (idx < this->rawColors.size())
          ? this->rawColors[idx] : math::Color(0.2f, 0.8f, 1.0f, 1.0f);
      if (asLines)
      {
        this->pointsGeom->AddPoint(this->offset.Pos(), col);
        this->pointsGeom->AddPoint(this->offset.CoordPositionAdd(pt), col);
      }
      else
      {
        this->pointsGeom->AddPoint(this->offset.CoordPositionAdd(pt), col);
      }
    }
  }
  this->pointsGeom->Update();
}

//////////////////////////////////////////////////
// RemoteFrustumVisual
//////////////////////////////////////////////////
void RemoteFrustumVisual::Init()
{
  BaseFrustumVisual<RemoteVisual>::Init();
  this->SetGuiOnly(true);
  if (this->scene)
  {
    this->linesGeom = std::make_shared<RemoteDynamicGeometry>(
        this->scene, this->scene->NextDynamicGeomId());
    this->scene->RegisterDynamicGeometry(this->linesGeom);
    this->linesGeom->SetParentVisualId(static_cast<uint64_t>(this->id));
    if (auto mat = this->scene->Material("Frustum/BlueRay"))
      this->linesGeom->SetMaterial(mat, false);
  }
  this->frustumDirty = true;
}

void RemoteFrustumVisual::SetNearClipPlane(double _near)
{
  BaseFrustumVisual<RemoteVisual>::SetNearClipPlane(_near);
  this->frustumDirty = true;
}

void RemoteFrustumVisual::SetFarClipPlane(double _far)
{
  BaseFrustumVisual<RemoteVisual>::SetFarClipPlane(_far);
  this->frustumDirty = true;
}

void RemoteFrustumVisual::SetHFOV(const math::Angle &_hfov)
{
  BaseFrustumVisual<RemoteVisual>::SetHFOV(_hfov);
  this->frustumDirty = true;
}

void RemoteFrustumVisual::SetAspectRatio(double _aspectRatio)
{
  BaseFrustumVisual<RemoteVisual>::SetAspectRatio(_aspectRatio);
  this->frustumDirty = true;
}

void RemoteFrustumVisual::PreRender()
{
  BaseFrustumVisual<RemoteVisual>::PreRender();
  if (this->frustumDirty)
  {
    this->Update();
    this->frustumDirty = false;
  }
}

void RemoteFrustumVisual::Destroy()
{
  if (this->linesGeom)
  {
    this->linesGeom->Destroy();
    this->linesGeom.reset();
  }
  BaseFrustumVisual<RemoteVisual>::Destroy();
}

void RemoteFrustumVisual::Update()
{
  if (!this->linesGeom)
    return;
  this->linesGeom->Clear();
  this->linesGeom->SetOperationType(MarkerType::MT_LINE_LIST);
  const double halfW = std::tan(this->hfov.Radian() * 0.5);
  const double halfH = halfW / std::max(0.01, this->aspectRatio);
  const double n = this->nearClip;
  const double f = this->farClip;

  const math::Vector3d ntl(n,  n * halfW,  n * halfH);
  const math::Vector3d ntr(n, -n * halfW,  n * halfH);
  const math::Vector3d nbl(n,  n * halfW, -n * halfH);
  const math::Vector3d nbr(n, -n * halfW, -n * halfH);
  const math::Vector3d ftl(f,  f * halfW,  f * halfH);
  const math::Vector3d ftr(f, -f * halfW,  f * halfH);
  const math::Vector3d fbl(f,  f * halfW, -f * halfH);
  const math::Vector3d fbr(f, -f * halfW, -f * halfH);

  const math::Color c = (this->linesGeom && this->linesGeom->Material())
      ? this->linesGeom->Material()->Diffuse()
      : math::Color(0.0f, 0.0f, 1.0f, 1.0f);
  auto seg = [&](const math::Vector3d &_a, const math::Vector3d &_b)
  {
    this->linesGeom->AddPoint(_a, c);
    this->linesGeom->AddPoint(_b, c);
  };
  seg(ntl, ntr); seg(ntr, nbr); seg(nbr, nbl); seg(nbl, ntl);
  seg(ftl, ftr); seg(ftr, fbr); seg(fbr, fbl); seg(fbl, ftl);
  seg(ntl, ftl); seg(ntr, ftr); seg(nbl, fbl); seg(nbr, fbr);
  this->linesGeom->Update();
}
