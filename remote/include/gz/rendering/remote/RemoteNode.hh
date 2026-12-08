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
#ifndef GZ_RENDERING_REMOTE_REMOTENODE_HH_
#define GZ_RENDERING_REMOTE_REMOTENODE_HH_

#include <cstdint>
#include <string>

#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>

#include "gz/rendering/base/BaseNode.hh"
#include "gz/rendering/remote/Export.hh"
#include "gz/rendering/remote/RemoteObject.hh"
#include "gz/rendering/remote/RemoteRenderTypes.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    typedef BaseNodeStore<RemoteNode> RemoteNodeStore;
    typedef std::shared_ptr<RemoteNodeStore> RemoteNodeStorePtr;

    /// \brief CPU shadow-graph node for gz-rendering-remote.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteNode :
      public BaseNode<RemoteObject>
    {
      protected: RemoteNode();

      public: virtual ~RemoteNode();

      // Documentation inherited
      public: virtual bool HasParent() const override;

      // Documentation inherited
      public: virtual NodePtr Parent() const override;

      // Documentation inherited
      public: virtual void Destroy() override;

      // Documentation inherited
      public: virtual math::Vector3d LocalScale() const override;

      // Documentation inherited
      public: virtual bool InheritScale() const override;

      // Documentation inherited
      public: virtual void SetInheritScale(bool _inherit) override;

      // Documentation inherited
      public: virtual void SetUserData(
                  const std::string &_key, Variant _value) override;

      /// \brief True if this node is a read-only mirror of an authoritative
      /// `world/*` entity (created via SyncSceneMeta in overlay_client mode).
      public: bool IsMirrored() const { return this->mirrored; }
      public: void SetMirrored(bool _mirrored) { this->mirrored = _mirrored; }

      /// \brief True if this node is emitted in SceneDeltaBatch::nodes (visuals),
      /// false for lights/sensors emitted only in batch.lights / batch.sensors.
      public: virtual bool IsWireNode() const { return true; }

      /// \brief True if this node (or an ancestor) is tagged "gui-only".
      public: bool IsGuiOnly() const { return this->guiOnly; }

      /// \brief Mark this node (and optionally child visuals) as GUI-only.
      public: virtual void SetGuiOnly(bool _guiOnly);

      /// \brief Remote entity ID if associated with a Gazebo entity.
      public: uint64_t RemoteEntityId() const { return this->remoteEntityId; }
      public: void SetRemoteEntityId(uint64_t _eid) { this->remoteEntityId = _eid; }

      /// \brief Remote visual ID (for mirrored entities whose remote ID differs
      /// from local ID).
      public: uint64_t RemoteVisualId() const
      {
        return this->remoteVisualId != 0 ? this->remoteVisualId
                                         : static_cast<uint64_t>(this->id);
      }
      public: void SetRemoteVisualId(uint64_t _vid) { this->remoteVisualId = _vid; }

      /// \brief Set raw pose silently (used during mirror sync without marking
      /// this mirrored node dirty; marks any attached non-mirrored overlay
      /// descendants transform-dirty if the pose changed).
      public: void SetMirroredLocalPose(const math::Pose3d &_pose);

      /// \brief Mark direct non-mirrored overlay descendants (traversing
      /// through mirrored subtrees) transform-dirty so their flattened wire
      /// poses track this mirrored ancestor's motion.
      public: void MarkNonMirroredDescendantsDirty();

      /// \brief Mark descendants whose wire parent skips over this node (e.g.
      /// children of RemoteLight, or !InheritScale() descendants under a scaled
      /// node) transform-dirty so their flattened wire transforms stay in sync.
      public: void MarkFlattenedDescendantsDirty(
                  bool _includeNonInheritScale, bool _reparent = false);

      /// \brief Compute effective world scale from raw node localScale values
      /// (avoiding BaseAxisVisual::LocalScale() double-scaling on wire).
      public: math::Vector3d RawWorldScale() const;

      /// \brief Compute wire (parent_id, pose, scale) for a non-mirrored node,
      /// using RawLocalPose() (preserving SetOrigin()) and flattening to
      /// parent_id = 0 with effective world pose/scale when immediate parent
      /// is a mirrored world/* node or the scene root.
      public: void ComputeWireTransform(
                  uint64_t _rootId,
                  uint64_t &_outParentId,
                  math::Pose3d &_outPose,
                  math::Vector3d &_outScale) const;

      // Documentation inherited
      protected: virtual void SetLocalScaleImpl(
                     const math::Vector3d &_scale) override;

      // Documentation inherited
      protected: virtual NodeStorePtr Children() const override;

      // Documentation inherited
      protected: virtual bool AttachChild(NodePtr _child) override;

      // Documentation inherited
      protected: virtual bool DetachChild(NodePtr _child) override;

      // Documentation inherited
      protected: virtual math::Pose3d RawLocalPose() const override;

      // Documentation inherited
      protected: virtual void SetRawLocalPose(
                     const math::Pose3d &_pose) override;

      protected: virtual void SetParent(RemoteNodePtr _parent);

      protected: virtual void Load() override;

      protected: virtual void Init() override;

      protected: virtual void MarkNodeDirtyTransform(bool _reparent = false);

      protected: virtual void MarkNodeDirtyCreate();

      private: RemoteNodePtr SharedThis();

      protected: std::weak_ptr<RemoteNode> parent;
      protected: RemoteNodeStorePtr children;
      protected: math::Pose3d localPose = math::Pose3d::Zero;
      protected: math::Vector3d localScale = math::Vector3d::One;
      protected: bool inheritScale = true;
      protected: bool mirrored = false;
      protected: bool guiOnly = false;
      protected: uint64_t remoteEntityId = 0;
      protected: uint64_t remoteVisualId = 0;

      private: friend class RemoteVisual;
      private: friend class RemoteScene;
      private: friend class RemoteLight;
      private: friend class RemoteSensor;
    };
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTENODE_HH_
