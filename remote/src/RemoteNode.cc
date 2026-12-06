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
  this->inheritScale = _inherit;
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
  else if (_key == "label" || _key == "temperature")
  {
    if (!this->mirrored)
      this->MarkNodeDirtyCreate();
  }
}

//////////////////////////////////////////////////
void RemoteNode::SetMirroredLocalPose(const math::Pose3d &_pose)
{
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
    if (child->IsMirrored())
      child->MarkNonMirroredDescendantsDirty();
    else
      child->MarkNodeDirtyTransform(false);
  }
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
  _outScale = this->LocalScale();

  auto p = this->parent.lock();
  if (!p)
    return;

  const uint64_t pid = static_cast<uint64_t>(p->Id());
  if (pid == _rootId)
  {
    _outParentId = 0ull;
    return;
  }

  if (p->IsMirrored())
  {
    // Mirrored parents exist only in the authoritative "world" namespace, not
    // in this client's "gui/<cid>" namespace. Flatten into namespace root
    // (parent_id = 0) with effective world pose and scale.
    _outParentId = 0ull;
    const math::Pose3d parentWorld = p->WorldPose();
    const math::Vector3d parentScale = p->WorldScale();
    math::Pose3d scaledLocal = _outPose;
    scaledLocal.Pos() *= parentScale;
    _outPose = parentWorld * scaledLocal;
    if (this->InheritScale())
      _outScale = parentScale * _outScale;
    return;
  }

  _outParentId = pid;
}

//////////////////////////////////////////////////
void RemoteNode::SetLocalScaleImpl(const math::Vector3d &_scale)
{
  if (this->localScale == _scale)
    return;
  this->localScale = _scale;
  if (this->mirrored)
    this->MarkNonMirroredDescendantsDirty();
  else
    this->MarkNodeDirtyTransform(false);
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
  if (derived->IsMirrored())
    derived->MarkNonMirroredDescendantsDirty();
  else
    derived->MarkNodeDirtyTransform(true);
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
    this->MarkNonMirroredDescendantsDirty();
  else
    this->MarkNodeDirtyTransform(false);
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
