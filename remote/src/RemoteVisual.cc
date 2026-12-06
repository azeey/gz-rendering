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
  if (!this->scene)
    return;
  remote::VisualFlagsUpdate f;
  f.visual_id = this->RemoteVisualId();
  f.entity_id = this->remoteEntityId;
  f.mask_bits = remote::kVisualFlagWireframe;
  f.wireframe = _show;
  this->scene->QueueVisualFlagsUpdate(f);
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
  if (!_isRoot && this->visibilityFlags == GZ_VISIBILITY_GUI)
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

  if (this->material)
  {
    out.material_id = static_cast<uint64_t>(this->material->Id());
    out.cast_shadows = this->material->CastShadows();
    out.depth_check_enabled = this->material->DepthCheckEnabled();
    out.transparency = static_cast<float>(this->material->Transparency());
  }

  out.visibility_flags = this->visibilityFlags;
  out.visible = this->visible;
  out.wireframe = this->wireframe;

  if (this->HasUserData("label"))
  {
    const Variant v = this->UserData("label");
    if (const auto *p = std::get_if<int>(&v))
      out.label = static_cast<uint32_t>(*p);
    else if (const auto *p = std::get_if<unsigned int>(&v))
      out.label = static_cast<uint32_t>(*p);
  }

  if (this->HasUserData("temperature"))
  {
    const Variant v = this->UserData("temperature");
    if (const auto *p = std::get_if<float>(&v))
    {
      out.has_temperature = true;
      out.temperature = *p;
    }
    else if (const auto *p = std::get_if<double>(&v))
    {
      out.has_temperature = true;
      out.temperature = static_cast<float>(*p);
    }
  }

  if (this->geometries && this->geometries->Size() > 0u)
  {
    auto geom = std::dynamic_pointer_cast<RemoteGeometry>(
        this->geometries->GetByIndex(0u));
    if (geom)
      geom->PopulateNodeUpsert(out);
  }
  return out;
}

//////////////////////////////////////////////////
// RemoteCOMVisual
//////////////////////////////////////////////////
void RemoteCOMVisual::Init()
{
  BaseCOMVisual<RemoteVisual>::Init();
  if (!this->scene)
    return;
  this->sphereVis = std::dynamic_pointer_cast<RemoteVisual>(
      this->scene->CreateVisual());
  if (this->sphereVis)
  {
    auto sphere = this->scene->CreateSphere();
    this->sphereVis->AddGeometry(sphere);
    auto mat = this->scene->Material("Default/TransGreen");
    if (mat)
      this->sphereVis->SetMaterial(mat, false);
    this->AddChild(this->sphereVis);
  }
  this->crossLines = std::make_shared<RemoteDynamicGeometry>(
      this->scene, this->scene->NextDynamicGeomId());
  this->scene->RegisterDynamicGeometry(this->crossLines);
  this->crossLines->SetParentVisualId(static_cast<uint64_t>(this->id));
}

void RemoteCOMVisual::PreRender()
{
  BaseCOMVisual<RemoteVisual>::PreRender();
  if (this->dirtyCOMVisual)
  {
    const double r = this->SphereRadius();
    if (this->sphereVis)
    {
      this->sphereVis->SetLocalPose(this->inertiaPose);
      this->sphereVis->SetLocalScale(math::Vector3d(r * 2.0, r * 2.0, r * 2.0));
    }
    if (this->crossLines)
    {
      this->crossLines->Clear();
      this->crossLines->SetOperationType(MarkerType::MT_LINE_LIST);
      const math::Vector3d p = this->inertiaPose.Pos();
      const double d = r * 2.0;
      this->crossLines->AddPoint(p - math::Vector3d(d, 0, 0), math::Color::Red);
      this->crossLines->AddPoint(p + math::Vector3d(d, 0, 0), math::Color::Red);
      this->crossLines->AddPoint(p - math::Vector3d(0, d, 0), math::Color::Green);
      this->crossLines->AddPoint(p + math::Vector3d(0, d, 0), math::Color::Green);
      this->crossLines->AddPoint(p - math::Vector3d(0, 0, d), math::Color::Blue);
      this->crossLines->AddPoint(p + math::Vector3d(0, 0, d), math::Color::Blue);
      this->crossLines->Update();
    }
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
  if (!this->scene)
    return;
  this->boxVis = std::dynamic_pointer_cast<RemoteVisual>(
      this->scene->CreateVisual());
  if (this->boxVis)
  {
    auto box = this->scene->CreateBox();
    this->boxVis->AddGeometry(box);
    auto mat = this->scene->Material("Default/TransPurple");
    if (mat)
      this->boxVis->SetMaterial(mat, false);
    this->AddChild(this->boxVis);
  }
}

void RemoteInertiaVisual::Load(
    const math::Pose3d &_pose, const math::Vector3d &_scale)
{
  if (this->boxVis)
  {
    this->boxVis->SetLocalPose(_pose);
    this->boxVis->SetLocalScale(_scale);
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
  if (this->scene)
  {
    this->lines = std::make_shared<RemoteDynamicGeometry>(
        this->scene, this->scene->NextDynamicGeomId());
    this->scene->RegisterDynamicGeometry(this->lines);
    this->lines->SetParentVisualId(static_cast<uint64_t>(this->id));
  }
}

void RemoteLightVisual::PreRender()
{
  BaseLightVisual<RemoteVisual>::PreRender();
  if (this->dirtyLightVisual && this->lines)
  {
    this->lines->Clear();
    this->lines->SetOperationType(MarkerType::MT_LINE_LIST);
    const auto pts = this->CreateVisualLines();
    for (const auto &pt : pts)
      this->lines->AddPoint(pt, math::Color::Yellow);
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
  if (this->scene)
  {
    this->linesGeom = std::make_shared<RemoteDynamicGeometry>(
        this->scene, this->scene->NextDynamicGeomId());
    this->scene->RegisterDynamicGeometry(this->linesGeom);
    this->linesGeom->SetParentVisualId(static_cast<uint64_t>(this->id));
  }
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

  const math::Color c(0.1f, 0.8f, 0.2f, 1.0f);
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
