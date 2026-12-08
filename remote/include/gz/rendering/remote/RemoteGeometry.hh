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
#ifndef GZ_RENDERING_REMOTE_REMOTEGEOMETRY_HH_
#define GZ_RENDERING_REMOTE_REMOTEGEOMETRY_HH_

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <gz/math/AxisAlignedBox.hh>
#include <gz/math/Color.hh>
#include <gz/math/Vector3.hh>

#include "gz/rendering/base/BaseCapsule.hh"
#include "gz/rendering/base/BaseGeometry.hh"
#include "gz/rendering/base/BaseGrid.hh"
#include "gz/rendering/base/BaseHeightmap.hh"
#include "gz/rendering/base/BaseMarker.hh"
#include "gz/rendering/base/BaseMesh.hh"
#include "gz/rendering/base/BaseStorage.hh"
#include "gz/rendering/base/BaseText.hh"
#include "gz/rendering/base/BaseWireBox.hh"
#include "gz/rendering/remote/Export.hh"
#include "gz/rendering/remote/RemoteObject.hh"
#include "gz/rendering/remote/RemoteProtocol.hh"
#include "gz/rendering/remote/RemoteRenderTypes.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    typedef BaseSubMeshStore<RemoteSubMesh> RemoteSubMeshStore;
    typedef std::shared_ptr<RemoteSubMeshStore> RemoteSubMeshStorePtr;

    /// \brief Base proxy Geometry in gz-rendering-remote.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteGeometry :
      public BaseGeometry<RemoteObject>
    {
      protected: RemoteGeometry();

      public: virtual ~RemoteGeometry();

      // Documentation inherited
      public: virtual bool HasParent() const override
      {
        return !this->parent.expired();
      }

      // Documentation inherited
      public: virtual VisualPtr Parent() const override;

      // Documentation inherited
      public: virtual MaterialPtr Material() const override;

      // Documentation inherited
      public: virtual void SetMaterial(
                  MaterialPtr _material, bool _unique = true) override;

      // Documentation inherited
      public: virtual GeometryPtr Clone() const override;

      // Documentation inherited
      public: virtual void Destroy() override;

      public: virtual remote::GeometryKind WireGeometryKind() const
      {
        return this->geomKind;
      }

      public: void SetWireGeometryKind(remote::GeometryKind _kind)
      {
        this->geomKind = _kind;
      }

      public: virtual math::AxisAlignedBox LocalBoundingBox() const;

      public: virtual void PopulateNodeUpsert(remote::NodeUpsert &_out) const;

      public: virtual void SetParent(RemoteVisualPtr _parent);

      protected: std::weak_ptr<RemoteVisual> parent;
      protected: RemoteMaterialPtr material;
      protected: bool ownsMaterial = false;
      protected: remote::GeometryKind geomKind = remote::GeometryKind::None;
      protected: float geomParams[4] = {1.0f, 1.0f, 1.0f, 0.0f};
      protected: math::AxisAlignedBox localBounds{
          math::Vector3d(-0.5, -0.5, -0.5), math::Vector3d(0.5, 0.5, 0.5)};

      private: friend class RemoteVisual;
      private: friend class RemoteScene;
    };

    /// \brief Proxy SubMesh.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteSubMesh :
      public BaseSubMesh<RemoteObject>
    {
      protected: RemoteSubMesh();

      public: virtual ~RemoteSubMesh();

      // Documentation inherited
      public: virtual void SetMaterialImpl(MaterialPtr _material) override;

      private: friend class RemoteMesh;
      private: friend class RemoteScene;
    };

    /// \brief Proxy Mesh with URI-first AssetRef and optional inline mesh data.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteMesh :
      public BaseMesh<RemoteGeometry>
    {
      protected: RemoteMesh();

      public: virtual ~RemoteMesh();

      // Documentation inherited
      public: virtual void SetMaterial(
                  MaterialPtr _material, bool _unique = true) override;

      // Documentation inherited
      public: virtual MaterialPtr Material() const override;

      // Documentation inherited
      public: virtual GeometryPtr Clone() const override;

      // Documentation inherited
      public: virtual void Destroy() override;

      // Documentation inherited
      public: virtual void PopulateNodeUpsert(
                  remote::NodeUpsert &_out) const override;

      protected: virtual SubMeshStorePtr SubMeshes() const override;

      protected: virtual void Init() override;

      protected: void LoadFromDescriptor(const MeshDescriptor &_desc);

      protected: RemoteSubMeshStorePtr subMeshes;
      protected: remote::AssetRef assetRef;
      protected: bool hasInlineMesh = false;
      protected: remote::InlineMeshData inlineMesh;

      private: friend class RemoteScene;
    };

    /// \brief Proxy Capsule geometry.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteCapsule :
      public BaseCapsule<RemoteGeometry>
    {
      protected: RemoteCapsule();

      public: virtual ~RemoteCapsule();

      public: virtual void SetRadius(double _radius) override;
      public: virtual void SetLength(double _length) override;
      public: virtual void PreRender() override;
      public: virtual void PopulateNodeUpsert(
                  remote::NodeUpsert &_out) const override;

      private: friend class RemoteScene;
    };

    /// \brief Proxy DynamicGeometry emitting Wire Protocol v2
    /// DynamicGeometryUpsert packets (Overlay Primitive 1).
    class GZ_RENDERING_REMOTE_VISIBLE RemoteDynamicGeometry
    {
      public: explicit RemoteDynamicGeometry(
                  RemoteScenePtr _scene, uint64_t _geomId);

      public: ~RemoteDynamicGeometry();

      public: uint64_t Id() const { return this->geomId; }

      public: void SetParentVisualId(uint64_t _parentVisualId);
      public: uint64_t ParentVisualId() const { return this->parentVisualId; }

      public: void SetOperationType(MarkerType _opType);
      public: MarkerType OperationType() const { return this->opType; }

      public: void SetLineWidth(float _width);

      public: void AddPoint(const math::Vector3d &_pt,
                  const math::Color &_color = math::Color::White);

      public: void AddPoint(double _x, double _y, double _z,
                  const math::Color &_color = math::Color::White);

      public: void SetPoint(unsigned int _index, const math::Vector3d &_pt);

      public: void SetColor(unsigned int _index, const math::Color &_color);

      public: math::Vector3d Point(unsigned int _index) const;

      public: unsigned int PointCount() const;

      public: void Clear();

      public: void SetMaterial(MaterialPtr _material, bool _unique = true);

      public: MaterialPtr Material() const;

      public: void Update();

      public: void Destroy();

      public: remote::DynamicGeometryUpsert ToWire() const;

      private: RemoteScenePtr scene;
      private: uint64_t geomId = 0;
      private: uint64_t parentVisualId = 0;
      private: MarkerType opType = MarkerType::MT_LINE_LIST;
      private: float lineWidth = 1.0f;
      private: std::vector<float> positions;
      private: std::vector<float> colors;
      private: RemoteMaterialPtr material;
      private: bool ownsMaterial = false;
      private: bool dirty = false;
      private: bool destroyed = false;
    };

    /// \brief Proxy Grid backed by RemoteDynamicGeometry.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteGrid :
      public BaseGrid<RemoteGeometry>
    {
      protected: RemoteGrid();

      public: virtual ~RemoteGrid();

      public: virtual void Init() override;
      public: virtual void PreRender() override;
      public: virtual void Destroy() override;
      public: virtual void SetMaterial(
                  MaterialPtr _material, bool _unique = true) override;
      public: virtual void SetParent(RemoteVisualPtr _parent) override;

      private: void RebuildDynamic();

      private: std::shared_ptr<RemoteDynamicGeometry> dynGeom;
      private: friend class RemoteScene;
    };

    /// \brief Proxy Marker backed by RemoteDynamicGeometry.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteMarker :
      public BaseMarker<RemoteGeometry>
    {
      protected: RemoteMarker();

      public: virtual ~RemoteMarker();

      public: virtual void Init() override;
      public: virtual void PreRender() override;
      public: virtual void Destroy() override;
      public: virtual void SetMaterial(
                  MaterialPtr _material, bool _unique = true) override;
      public: virtual void SetParent(RemoteVisualPtr _parent) override;
      public: virtual void SetPoint(
                  unsigned int _index, const math::Vector3d &_value) override;
      public: virtual void AddPoint(
                  const math::Vector3d &_pt, const math::Color &_color) override;
      public: virtual void ClearPoints() override;
      public: virtual void SetType(const MarkerType _markerType) override;
      public: virtual MarkerType Type() const override;

      private: void RebuildDynamic();

      private: std::shared_ptr<RemoteDynamicGeometry> dynGeom;
      private: friend class RemoteScene;
    };

    /// \brief Proxy WireBox backed by RemoteDynamicGeometry.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteWireBox :
      public BaseWireBox<RemoteGeometry>
    {
      protected: RemoteWireBox();

      public: virtual ~RemoteWireBox();

      public: virtual void Init() override;
      public: virtual void PreRender() override;
      public: virtual void Destroy() override;
      public: virtual void SetMaterial(
                  MaterialPtr _material, bool _unique = true) override;
      public: virtual void SetParent(RemoteVisualPtr _parent) override;

      private: void RebuildDynamic();

      private: std::shared_ptr<RemoteDynamicGeometry> dynGeom;
      private: friend class RemoteScene;
    };

    /// \brief Proxy Text geometry.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteText :
      public BaseText<RemoteGeometry>
    {
      protected: RemoteText();

      public: virtual ~RemoteText();

      public: virtual void PreRender() override;
      public: virtual void PopulateNodeUpsert(
                  remote::NodeUpsert &_out) const override;

      private: friend class RemoteScene;
    };

    /// \brief Proxy Heightmap geometry.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteHeightmap :
      public BaseHeightmap<RemoteGeometry>
    {
      protected: explicit RemoteHeightmap(const HeightmapDescriptor &_desc);

      public: virtual ~RemoteHeightmap();

      public: virtual void Init() override;
      public: virtual void PopulateNodeUpsert(
                  remote::NodeUpsert &_out) const override;

      private: friend class RemoteScene;
    };
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTEGEOMETRY_HH_
