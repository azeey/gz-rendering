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
  this->localPose = _pose;
}

//////////////////////////////////////////////////
void RemoteNode::SetLocalScaleImpl(const math::Vector3d &_scale)
{
  this->localScale = _scale;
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
  this->localPose = _pose;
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
