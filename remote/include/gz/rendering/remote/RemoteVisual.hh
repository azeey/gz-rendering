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
#ifndef GZ_RENDERING_REMOTE_REMOTEVISUAL_HH_
#define GZ_RENDERING_REMOTE_REMOTEVISUAL_HH_

#include <memory>
#include <string>
#include <vector>

#include <gz/math/AxisAlignedBox.hh>

#include "gz/rendering/base/BaseArrowVisual.hh"
#include "gz/rendering/base/BaseAxisVisual.hh"
#include "gz/rendering/base/BaseCOMVisual.hh"
#include "gz/rendering/base/BaseFrustumVisual.hh"
#include "gz/rendering/base/BaseGizmoVisual.hh"
#include "gz/rendering/base/BaseInertiaVisual.hh"
#include "gz/rendering/base/BaseJointVisual.hh"
#include "gz/rendering/base/BaseLidarVisual.hh"
#include "gz/rendering/base/BaseLightVisual.hh"
#include "gz/rendering/base/BaseParticleEmitter.hh"
#include "gz/rendering/base/BaseProjector.hh"
#include "gz/rendering/base/BaseStorage.hh"
#include "gz/rendering/base/BaseVisual.hh"
#include "gz/rendering/remote/Export.hh"
#include "gz/rendering/remote/RemoteGeometry.hh"
#include "gz/rendering/remote/RemoteNode.hh"
#include "gz/rendering/remote/RemoteProtocol.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    typedef BaseGeometryStore<RemoteGeometry> RemoteGeometryStore;
    typedef std::shared_ptr<RemoteGeometryStore> RemoteGeometryStorePtr;

    /// \brief Proxy Visual implementing shadow graph bounds, material & flag
    /// dirty tracking, and mirrored world/* flag overrides.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteVisual :
      public BaseVisual<RemoteNode>
    {
      protected: RemoteVisual();

      public: virtual ~RemoteVisual();

      // Documentation inherited
      public: virtual void SetMaterial(
                  MaterialPtr _material, bool _unique = true) override;

      // Documentation inherited
      public: virtual void SetWireframe(bool _show) override;

      // Documentation inherited
      public: virtual bool Wireframe() const override;

      // Documentation inherited
      public: virtual void SetVisible(bool _visible) override;

      // Documentation inherited
      public: virtual void SetStatic(bool _static) override;

      // Documentation inherited
      public: virtual bool Static() const override;

      // Documentation inherited
      public: virtual void SetVisibilityFlags(uint32_t _flags) override;

      // Documentation inherited
      public: virtual void SetGuiOnly(bool _guiOnly) override;

      // Documentation inherited
      public: virtual math::AxisAlignedBox BoundingBox() const override;

      // Documentation inherited
      public: virtual math::AxisAlignedBox LocalBoundingBox() const override;

      // Documentation inherited
      public: virtual void Destroy() override;

      /// \brief Set cached world-space AABB from SceneMeta mirror.
      public: void SetCachedBoundingBox(const math::AxisAlignedBox &_box)
      {
        this->SetCachedWorldBoundingBox(_box);
      }

      /// \brief Set cached world-space AABB from SceneMeta mirror.
      public: void SetCachedWorldBoundingBox(const math::AxisAlignedBox &_box)
      {
        this->cachedWorldBounds = _box;
        this->hasCachedWorldBounds = true;
      }

      /// \brief Clear cached world-space AABB.
      public: void ClearCachedWorldBoundingBox()
      {
        this->cachedWorldBounds = math::AxisAlignedBox();
        this->hasCachedWorldBounds = false;
      }

      /// \brief True if a valid world-space AABB is cached.
      public: bool HasCachedWorldBoundingBox() const
      {
        return this->hasCachedWorldBounds;
      }

      /// \brief Set cached visual-local-space AABB from SceneMeta mirror.
      public: void SetCachedLocalBoundingBox(const math::AxisAlignedBox &_box)
      {
        this->cachedLocalBounds = _box;
        this->hasCachedLocalBounds = true;
      }

      /// \brief Clear cached visual-local-space AABB.
      public: void ClearCachedLocalBoundingBox()
      {
        this->cachedLocalBounds = math::AxisAlignedBox();
        this->hasCachedLocalBounds = false;
      }

      /// \brief True if a valid local-space AABB is cached.
      public: bool HasCachedLocalBoundingBox() const
      {
        return this->hasCachedLocalBounds;
      }

      /// \brief Serialize visual into a Wire Protocol v2 NodeUpsert.
      public: remote::NodeUpsert ToNodeUpsert() const;

      protected: virtual GeometryStorePtr Geometries() const override;
      protected: virtual bool AttachChild(NodePtr _child) override;
      protected: virtual bool AttachGeometry(GeometryPtr _geometry) override;
      protected: virtual bool DetachGeometry(GeometryPtr _geometry) override;
      protected: virtual void Init() override;

      private: RemoteVisualPtr SharedThis();
      private: void BoundsHelper(
                   math::AxisAlignedBox &_box, bool _local,
                   const math::Pose3d &_rootPose, bool _isRoot = true) const;

      protected: RemoteGeometryStorePtr geometries;
      protected: bool visible = true;
      protected: bool isStatic = false;
      protected: math::AxisAlignedBox cachedWorldBounds;
      protected: bool hasCachedWorldBounds = false;
      protected: math::AxisAlignedBox cachedLocalBounds;
      protected: bool hasCachedLocalBounds = false;

      private: friend class RemoteScene;
    };

    // ========================================================================
    // Composite Overlay Visuals (reusing gz-rendering Base* templates)
    // ========================================================================

    class GZ_RENDERING_REMOTE_VISIBLE RemoteArrowVisual :
      public BaseArrowVisual<RemoteVisual>
    {
      protected: RemoteArrowVisual() = default;
      public: virtual ~RemoteArrowVisual() = default;
      private: friend class RemoteScene;
    };

    class GZ_RENDERING_REMOTE_VISIBLE RemoteAxisVisual :
      public BaseAxisVisual<RemoteVisual>
    {
      protected: RemoteAxisVisual() = default;
      public: virtual ~RemoteAxisVisual() = default;
      private: friend class RemoteScene;
    };

    class GZ_RENDERING_REMOTE_VISIBLE RemoteGizmoVisual :
      public BaseGizmoVisual<RemoteVisual>
    {
      protected: RemoteGizmoVisual() = default;
      public: virtual ~RemoteGizmoVisual() = default;
      private: friend class RemoteScene;
    };

    class GZ_RENDERING_REMOTE_VISIBLE RemoteJointVisual :
      public BaseJointVisual<RemoteVisual>
    {
      protected: RemoteJointVisual() = default;
      public: virtual ~RemoteJointVisual() = default;
      protected: virtual void Init() override;
      private: friend class RemoteScene;
    };

    class GZ_RENDERING_REMOTE_VISIBLE RemoteCOMVisual :
      public BaseCOMVisual<RemoteVisual>
    {
      protected: RemoteCOMVisual() = default;
      public: virtual ~RemoteCOMVisual() = default;
      protected: virtual void Init() override;
      protected: virtual void PreRender() override;
      public: virtual void Destroy() override;
      public: using BaseCOMVisual<RemoteVisual>::SetMaterial;
      public: virtual void SetMaterial(
                  MaterialPtr _material, bool _unique = true) override;
      public: virtual MaterialPtr Material() const override;
      public: virtual VisualPtr SphereVisual() const override;
      private: void CreateVisual();
      private: RemoteVisualPtr sphereVis;
      private: std::shared_ptr<RemoteDynamicGeometry> crossLines;
      private: RemoteMaterialPtr comMaterial;
      private: bool ownsComMaterial = false;
      private: friend class RemoteScene;
    };

    class GZ_RENDERING_REMOTE_VISIBLE RemoteInertiaVisual :
      public BaseInertiaVisual<RemoteVisual>
    {
      protected: RemoteInertiaVisual() = default;
      public: virtual ~RemoteInertiaVisual() = default;
      protected: virtual void Init() override;
      protected: virtual void PreRender() override;
      public: virtual void Destroy() override;
      public: using BaseInertiaVisual<RemoteVisual>::SetMaterial;
      public: virtual void SetMaterial(
                  MaterialPtr _material, bool _unique = true) override;
      public: virtual MaterialPtr Material() const override;
      public: virtual void Load(const math::Pose3d &_pose,
                  const math::Vector3d &_scale) override;
      public: virtual VisualPtr BoxVisual() const override;
      private: RemoteVisualPtr boxVis;
      private: std::shared_ptr<RemoteDynamicGeometry> crossLines;
      private: RemoteMaterialPtr inertiaMaterial;
      private: bool ownsInertiaMaterial = false;
      private: friend class RemoteScene;
    };

    class GZ_RENDERING_REMOTE_VISIBLE RemoteLightVisual :
      public BaseLightVisual<RemoteVisual>
    {
      protected: RemoteLightVisual() = default;
      public: virtual ~RemoteLightVisual() = default;
      protected: virtual void Init() override;
      protected: virtual void PreRender() override;
      public: virtual void Destroy() override;
      public: using BaseLightVisual<RemoteVisual>::SetMaterial;
      public: virtual void SetMaterial(
                  MaterialPtr _material, bool _unique = true) override;
      public: virtual MaterialPtr Material() const override;
      private: std::shared_ptr<RemoteDynamicGeometry> lines;
      private: RemoteMaterialPtr lightMaterial;
      private: bool ownsLightMaterial = false;
      private: friend class RemoteScene;
    };

    class GZ_RENDERING_REMOTE_VISIBLE RemoteLidarVisual :
      public BaseLidarVisual<RemoteVisual>
    {
      protected: RemoteLidarVisual() = default;
      public: virtual ~RemoteLidarVisual() = default;
      public: virtual void Init() override;
      public: virtual void PreRender() override;
      public: virtual void Destroy() override;
      public: virtual void Update() override;
      public: virtual void ClearPoints() override;
      public: virtual void SetPoints(
                  const std::vector<double> &_points) override;
      public: virtual void SetPoints(
                  const std::vector<double> &_points,
                  const std::vector<math::Color> &_colors) override;
      private: std::shared_ptr<RemoteDynamicGeometry> pointsGeom;
      private: std::vector<double> rawPoints;
      private: std::vector<math::Color> rawColors;
      private: bool lidarDirty = false;
      private: friend class RemoteScene;
    };

    class GZ_RENDERING_REMOTE_VISIBLE RemoteFrustumVisual :
      public BaseFrustumVisual<RemoteVisual>
    {
      protected: RemoteFrustumVisual() = default;
      public: virtual ~RemoteFrustumVisual() = default;
      public: virtual void Init() override;
      public: virtual void PreRender() override;
      public: virtual void Destroy() override;
      public: virtual void Update() override;
      public: virtual void SetNearClipPlane(double _near) override;
      public: virtual void SetFarClipPlane(double _far) override;
      public: virtual void SetHFOV(const math::Angle &_hfov) override;
      public: virtual void SetAspectRatio(double _aspectRatio) override;
      private: std::shared_ptr<RemoteDynamicGeometry> linesGeom;
      private: bool frustumDirty = true;
      private: friend class RemoteScene;
    };

    class GZ_RENDERING_REMOTE_VISIBLE RemoteParticleEmitter :
      public BaseParticleEmitter<RemoteVisual>
    {
      protected: RemoteParticleEmitter() = default;
      public: virtual ~RemoteParticleEmitter() = default;
      private: friend class RemoteScene;
    };

    class GZ_RENDERING_REMOTE_VISIBLE RemoteProjector :
      public BaseProjector<RemoteVisual>
    {
      protected: RemoteProjector() = default;
      public: virtual ~RemoteProjector() = default;
      private: friend class RemoteScene;
    };
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTEVISUAL_HH_
