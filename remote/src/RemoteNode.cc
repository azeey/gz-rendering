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

#include "gz/rendering/remote/RemoteNode.hh"
#include "gz/rendering/remote/RemoteScene.hh"

using namespace gz;
using namespace rendering;

namespace
{
  uint64_t ExtractUint64(const Variant &_v)
  {
    if (const auto *p = std::get_if<uint64_t>(&_v)) return *p;
    if (const auto *p = std::get_if<int64_t>(&_v))
      return (*p >= 0) ? static_cast<uint64_t>(*p) : 0ull;
    if (const auto *p = std::get_if<unsigned int>(&_v))
      return static_cast<uint64_t>(*p);
    if (const auto *p = std::get_if<int>(&_v))
      return (*p >= 0) ? static_cast<uint64_t>(*p) : 0ull;
    return 0ull;
  }
}  // namespace

//////////////////////////////////////////////////
RemoteNode::RemoteNode()
{
}

//////////////////////////////////////////////////
RemoteNode::~RemoteNode()
{
}

//////////////////////////////////////////////////
bool RemoteNode::HasParent() const
{
  return !this->parent.expired();
}

//////////////////////////////////////////////////
NodePtr RemoteNode::Parent() const
{
  return this->parent.lock();
}

//////////////////////////////////////////////////
void RemoteNode::Destroy()
{
  if (this->scene && !this->mirrored)
  {
    this->scene->MarkNodeDestroyed(static_cast<uint64_t>(this->id));
  }
  BaseNode<RemoteObject>::Destroy();
  if (this->children)
  {
    this->children->RemoveAll();
  }
  this->parent.reset();
}

//////////////////////////////////////////////////
math::Vector3d RemoteNode::LocalScale() const
{
  return this->localScale;
}

//////////////////////////////////////////////////
bool RemoteNode::InheritScale() const
{
  return this->inheritScale;
}

//////////////////////////////////////////////////
void RemoteNode::SetInheritScale(bool _inherit)
{
  if (this->inheritScale == _inherit)
    return;
  this->inheritScale = _inherit;
  if (!this->mirrored)
    this->MarkNodeDirtyTransform(/*_reparent=*/true);
}

//////////////////////////////////////////////////
void RemoteNode::SetGuiOnly(bool _guiOnly)
{
  this->guiOnly = _guiOnly;
}

//////////////////////////////////////////////////
void RemoteNode::SetUserData(const std::string &_key, Variant _value)
{
  BaseNode<RemoteObject>::SetUserData(_key, _value);
  if (_key == "gazebo-entity")
  {
    this->remoteEntityId = ExtractUint64(_value);
    if (!this->mirrored)
      this->MarkNodeDirtyCreate();
  }
  else if (_key == "label" || _key == "temperature" ||
           _key == "minTemp" || _key == "maxTemp" ||
           _key == "laser_retro")
  {
    if (!this->mirrored)
      this->MarkNodeDirtyCreate();
  }
  else if (_key == "gui-only")
  {
    bool flag = false;
    if (const auto *b = std::get_if<bool>(&_value))
      flag = *b;
    else if (const auto *i = std::get_if<int>(&_value))
      flag = (*i != 0);
    this->SetGuiOnly(flag);
  }
}

//////////////////////////////////////////////////
void RemoteNode::SetMirroredLocalPose(const math::Pose3d &_pose)
{
  if (!this->initialLocalPoseSet)
  {
    this->initialLocalPose = _pose;
    this->initialLocalPoseSet = true;
  }
  const bool changed =
      !this->localPose.Pos().Equal(_pose.Pos(), 1e-6) ||
      !this->localPose.Rot().Equal(_pose.Rot(), 1e-6);
  this->localPose = _pose;
  if (changed)
    this->MarkNonMirroredDescendantsDirty();
}

//////////////////////////////////////////////////
void RemoteNode::MarkNonMirroredDescendantsDirty()
{
  if (!this->children)
    return;
  for (unsigned int i = 0; i < this->children->Size(); ++i)
  {
    auto child = std::dynamic_pointer_cast<RemoteNode>(
        this->children->GetByIndex(i));
    if (!child)
      continue;
    if (child->IsMirrored() || !child->IsWireNode())
      child->MarkNonMirroredDescendantsDirty();
    else
      child->MarkNodeDirtyTransform(false);
  }
}

//////////////////////////////////////////////////
void RemoteNode::MarkFlattenedDescendantsDirty(
    bool _includeNonInheritScale, bool _reparent)
{
  if (!this->children)
    return;
  const bool forceDirect = this->mirrored || !this->IsWireNode();
  for (unsigned int i = 0; i < this->children->Size(); ++i)
  {
    auto child = std::dynamic_pointer_cast<RemoteNode>(
        this->children->GetByIndex(i));
    if (!child)
      continue;
    if (child->IsMirrored() || !child->IsWireNode())
    {
      child->MarkFlattenedDescendantsDirty(_includeNonInheritScale, _reparent);
    }
    else if (forceDirect)
    {
      child->MarkNodeDirtyTransform(_reparent);
    }
    else if (_includeNonInheritScale)
    {
      if (!child->InheritScale())
        child->MarkNodeDirtyTransform(/*_reparent=*/true);
      child->MarkFlattenedDescendantsDirty(/*_includeNonInheritScale=*/true,
                                           /*_reparent=*/true);
    }
  }
}

//////////////////////////////////////////////////
math::Vector3d RemoteNode::RawWorldScale() const
{
  math::Vector3d scale = this->localScale;
  if (!this->inheritScale)
    return scale;
  auto p = this->parent.lock();
  int guard = 0;
  while (p && guard++ < 64)
  {
    scale *= p->localScale;
    if (!p->inheritScale)
      break;
    p = p->parent.lock();
  }
  return scale;
}

//////////////////////////////////////////////////
void RemoteNode::ComputeWireTransform(
    uint64_t _rootId,
    uint64_t &_outParentId,
    math::Pose3d &_outPose,
    math::Vector3d &_outScale) const
{
  _outParentId = 0ull;
  _outPose = this->RawLocalPose();
  // Use raw node scale (this->localScale), NOT virtual LocalScale(), so
  // composite visuals like BaseAxisVisual (which scales its child arrows
  // while leaving its own scene node at unit scale) never double-scale.
  _outScale = this->localScale;

  auto p = this->parent.lock();
  if (!p)
    return;

  const uint64_t pid = static_cast<uint64_t>(p->Id());
  if (pid == _rootId)
  {
    _outParentId = 0ull;
    return;
  }

  auto isUnitScale = [](const math::Vector3d &_s) -> bool
  {
    return _s.Equal(math::Vector3d::One, 1e-6);
  };

  const math::Vector3d pScale = p->RawWorldScale();
  const bool pIsValidWireParent =
      !p->IsMirrored() && p->IsWireNode() &&
      (this->InheritScale() || isUnitScale(pScale));

  if (pIsValidWireParent)
  {
    _outParentId = pid;
    return;
  }

  // Flatten across mirrored world/* parents, non-wire nodes (e.g. RemoteLight),
  // or non-unit-scale ancestors when InheritScale() is false.
  const math::Pose3d pWorld = p->WorldPose();
  math::Pose3d rawWorldPose;
  if (this->InheritScale())
  {
    math::Pose3d scaledLocal = this->RawLocalPose();
    scaledLocal.Pos() *= pScale;
    rawWorldPose = pWorld * scaledLocal;
  }
  else
  {
    math::Pose3d localNoOrigin = this->LocalPose();
    localNoOrigin.Pos() *= pScale;
    rawWorldPose = pWorld * localNoOrigin;
    rawWorldPose.Pos() -=
        rawWorldPose.Rot() * (this->localScale * this->Origin());
  }
  const math::Vector3d effWorldScale =
      this->InheritScale() ? (pScale * this->localScale) : this->localScale;

  RemoteNodePtr anc = p->parent.lock();
  int guard = 0;
  while (anc && static_cast<uint64_t>(anc->Id()) != _rootId && guard++ < 64)
  {
    if (!anc->IsMirrored() && anc->IsWireNode() &&
        (this->InheritScale() || isUnitScale(anc->RawWorldScale())))
    {
      break;
    }
    anc = anc->parent.lock();
  }

  if (!anc || static_cast<uint64_t>(anc->Id()) == _rootId || guard >= 64)
  {
    _outParentId = 0ull;
    _outPose = rawWorldPose;
    _outScale = effWorldScale;
    return;
  }

  _outParentId = static_cast<uint64_t>(anc->Id());
  const math::Pose3d ancWorld = anc->WorldPose();
  const math::Vector3d ancScale = anc->RawWorldScale();
  math::Pose3d relPose = ancWorld.Inverse() * rawWorldPose;
  if (!isUnitScale(ancScale))
  {
    auto safeDiv = [](double _a, double _b) -> double
    {
      return (std::abs(_b) > 1e-9) ? (_a / _b) : _a;
    };
    relPose.Pos().Set(
        safeDiv(relPose.Pos().X(), ancScale.X()),
        safeDiv(relPose.Pos().Y(), ancScale.Y()),
        safeDiv(relPose.Pos().Z(), ancScale.Z()));
    _outScale.Set(
        safeDiv(effWorldScale.X(), ancScale.X()),
        safeDiv(effWorldScale.Y(), ancScale.Y()),
        safeDiv(effWorldScale.Z(), ancScale.Z()));
  }
  else
  {
    _outScale = effWorldScale;
  }
  _outPose = relPose;
}

//////////////////////////////////////////////////
void RemoteNode::SetLocalScaleImpl(const math::Vector3d &_scale)
{
  if (this->localScale == _scale)
    return;
  this->localScale = _scale;
  if (this->mirrored)
  {
    this->MarkNonMirroredDescendantsDirty();
  }
  else
  {
    this->MarkNodeDirtyTransform(false);
    this->MarkFlattenedDescendantsDirty(/*_includeNonInheritScale=*/true,
                                        /*_reparent=*/true);
  }
}

//////////////////////////////////////////////////
NodeStorePtr RemoteNode::Children() const
{
  return this->children;
}

//////////////////////////////////////////////////
bool RemoteNode::AttachChild(NodePtr _child)
{
  RemoteNodePtr derived = std::dynamic_pointer_cast<RemoteNode>(_child);
  if (!derived)
    return false;

  derived->SetParent(this->SharedThis());
  if (this->guiOnly && !derived->IsMirrored())
    derived->SetGuiOnly(true);
  if (derived->IsMirrored())
  {
    derived->MarkNonMirroredDescendantsDirty();
  }
  else
  {
    derived->MarkNodeDirtyTransform(true);
    if (!derived->IsWireNode())
      derived->MarkFlattenedDescendantsDirty(/*_includeNonInheritScale=*/false,
                                             /*_reparent=*/true);
  }
  return true;
}

//////////////////////////////////////////////////
bool RemoteNode::DetachChild(NodePtr _child)
{
  RemoteNodePtr derived = std::dynamic_pointer_cast<RemoteNode>(_child);
  if (!derived)
    return false;

  derived->SetParent(nullptr);
  if (derived->IsMirrored())
    derived->MarkNonMirroredDescendantsDirty();
  else
    derived->MarkNodeDirtyTransform(true);
  return true;
}

//////////////////////////////////////////////////
math::Pose3d RemoteNode::RawLocalPose() const
{
  return this->localPose;
}

//////////////////////////////////////////////////
void RemoteNode::SetRawLocalPose(const math::Pose3d &_pose)
{
  if (this->localPose == _pose)
    return;
  this->localPose = _pose;
  if (this->mirrored)
  {
    this->MarkNonMirroredDescendantsDirty();
  }
  else
  {
    this->MarkNodeDirtyTransform(false);
    const bool nonUnitScale =
        !this->RawWorldScale().Equal(math::Vector3d::One, 1e-6);
    if (!this->IsWireNode() || nonUnitScale)
      this->MarkFlattenedDescendantsDirty(nonUnitScale, /*_reparent=*/false);
  }
}

//////////////////////////////////////////////////
void RemoteNode::SetParent(RemoteNodePtr _parent)
{
  this->parent = _parent;
}

//////////////////////////////////////////////////
void RemoteNode::Load()
{
  BaseNode<RemoteObject>::Load();
}

//////////////////////////////////////////////////
void RemoteNode::Init()
{
  BaseNode<RemoteObject>::Init();
  this->children = std::make_shared<RemoteNodeStore>();
}

//////////////////////////////////////////////////
void RemoteNode::MarkNodeDirtyTransform(bool _reparent)
{
  if (this->scene && !this->mirrored)
  {
    this->scene->MarkNodeTransformDirty(
        static_cast<uint64_t>(this->id), _reparent);
  }
}

//////////////////////////////////////////////////
void RemoteNode::MarkNodeDirtyCreate()
{
  if (this->scene && !this->mirrored)
  {
    this->scene->MarkNodeCreated(static_cast<uint64_t>(this->id));
  }
}

//////////////////////////////////////////////////
RemoteNodePtr RemoteNode::SharedThis()
{
  return std::dynamic_pointer_cast<RemoteNode>(this->shared_from_this());
}
