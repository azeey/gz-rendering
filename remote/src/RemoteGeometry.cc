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
#include <cctype>
#include <cmath>
#include <cstring>
#include <limits>
#include <mutex>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <gz/common/Mesh.hh>
#include <gz/common/MeshManager.hh>
#include <gz/common/SubMesh.hh>

#include "gz/rendering/remote/RemoteGeometry.hh"
#include "gz/rendering/remote/RemoteMaterial.hh"
#include "gz/rendering/remote/RemoteScene.hh"
#include "gz/rendering/remote/RemoteVisual.hh"

using namespace gz;
using namespace rendering;

namespace
{
  struct CachedMeshMeta
  {
    math::AxisAlignedBox localBounds;
    std::vector<std::pair<unsigned int, std::string>> subMeshes;
  };

  struct MeshMetaCacheKey
  {
    std::string meshName;
    std::string subMeshFilter;
    unsigned int subMeshCount = 0;
    unsigned int vertexCount = 0;

    bool operator==(const MeshMetaCacheKey &_o) const
    {
      return subMeshCount == _o.subMeshCount &&
             vertexCount == _o.vertexCount &&
             meshName == _o.meshName &&
             subMeshFilter == _o.subMeshFilter;
    }
  };

  struct MeshMetaCacheKeyHash
  {
    size_t operator()(const MeshMetaCacheKey &_k) const noexcept
    {
      size_t h = std::hash<std::string>{}(_k.meshName);
      auto mix = [&h](size_t _v) noexcept
      {
        h ^= _v + static_cast<size_t>(0x9e3779b97f4a7c15ull) +
             (h << 6) + (h >> 2);
      };
      mix(std::hash<std::string>{}(_k.subMeshFilter));
      mix(std::hash<unsigned int>{}(_k.subMeshCount));
      mix(std::hash<unsigned int>{}(_k.vertexCount));
      return h;
    }
  };

  /// \brief Cache AABB + disambiguated submesh names per unique common::Mesh so
  /// instanced visuals (e.g. Warehouse shelves/pallets) never rescan 487k+
  /// vertices on every CreateMesh() call.
  CachedMeshMeta GetOrExtractMeshMeta(
      const common::Mesh *_cmesh, const std::string &_subMeshFilter)
  {
    MeshMetaCacheKey key;
    key.meshName = _cmesh->Name();
    key.subMeshFilter = _subMeshFilter;
    key.subMeshCount = _cmesh->SubMeshCount();
    key.vertexCount = _cmesh->VertexCount();

    static std::mutex cacheMtx;
    static std::unordered_map<MeshMetaCacheKey, CachedMeshMeta,
                              MeshMetaCacheKeyHash> metaCache;

    const bool cacheable = !key.meshName.empty();
    if (cacheable)
    {
      std::lock_guard<std::mutex> lk(cacheMtx);
      auto it = metaCache.find(key);
      if (it != metaCache.end())
        return it->second;
    }

    CachedMeshMeta meta;
    meta.localBounds = math::AxisAlignedBox(_cmesh->Min(), _cmesh->Max());
    const unsigned int count = _cmesh->SubMeshCount();
    meta.subMeshes.reserve(count);
    std::unordered_set<std::string> usedNames;
    usedNames.reserve(count * 2u + 1u);

    for (unsigned int i = 0; i < count; ++i)
    {
      auto sm = _cmesh->SubMeshByIndex(i).lock();
      if (!sm)
        continue;
      if (!_subMeshFilter.empty() && sm->Name() != _subMeshFilter)
        continue;

      std::string rsmName = sm->Name();
      if (rsmName.empty())
        rsmName = "SubMesh(" + std::to_string(i) + ")";
      if (usedNames.count(rsmName) > 0u)
      {
        const std::string base = rsmName;
        unsigned int suffix = i;
        do
        {
          rsmName = base + "(" + std::to_string(suffix++) + ")";
        } while (usedNames.count(rsmName) > 0u);
      }
      usedNames.insert(rsmName);
      meta.subMeshes.emplace_back(i, std::move(rsmName));
    }

    if (cacheable)
    {
      std::lock_guard<std::mutex> lk(cacheMtx);
      if (metaCache.size() >= 1024u)
        metaCache.clear();
      metaCache.emplace(std::move(key), meta);
    }
    return meta;
  }

  bool LooksLikeMeshFileOrUri(const std::string &_uri, remote::AssetKind _kind)
  {
    if (_uri.empty())
      return false;
    if (_kind != remote::AssetKind::Unknown)
      return true;
    return _uri.find('/') != std::string::npos ||
           _uri.find('\\') != std::string::npos ||
           _uri.find("://") != std::string::npos;
  }

  remote::AssetKind GuessMeshAssetKind(const std::string &_uri)
  {
    std::string lower = _uri;
    std::transform(lower.begin(), lower.end(), lower.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    auto endsWith = [&](const char *_ext)
    {
      const size_t elen = std::strlen(_ext);
      return lower.size() >= elen &&
             lower.compare(lower.size() - elen, elen, _ext) == 0;
    };
    if (endsWith(".glb") || endsWith(".gltf")) return remote::AssetKind::MeshGltf;
    if (endsWith(".usd") || endsWith(".usda") || endsWith(".usdc"))
      return remote::AssetKind::MeshUsd;
    if (endsWith(".dae")) return remote::AssetKind::MeshCollada;
    if (endsWith(".obj")) return remote::AssetKind::MeshObj;
    if (endsWith(".stl")) return remote::AssetKind::MeshStl;
    return remote::AssetKind::Unknown;
  }

  remote::DynamicPrimType ConvertMarkerType(MarkerType _opType)
  {
    switch (_opType)
    {
      case MarkerType::MT_POINTS: return remote::DynamicPrimType::Points;
      case MarkerType::MT_LINE_STRIP: return remote::DynamicPrimType::LineStrip;
      case MarkerType::MT_TRIANGLE_LIST: return remote::DynamicPrimType::Triangles;
      case MarkerType::MT_TRIANGLE_STRIP:
        return remote::DynamicPrimType::TriangleStrip;
      case MarkerType::MT_TRIANGLE_FAN:
        return remote::DynamicPrimType::TriangleFan;
      case MarkerType::MT_LINE_LIST:
      default:
        return remote::DynamicPrimType::Lines;
    }
  }
}  // namespace

//////////////////////////////////////////////////
// RemoteGeometry
//////////////////////////////////////////////////
RemoteGeometry::RemoteGeometry()
{
}

//////////////////////////////////////////////////
RemoteGeometry::~RemoteGeometry()
{
}

//////////////////////////////////////////////////
VisualPtr RemoteGeometry::Parent() const
{
  return this->parent.lock();
}

//////////////////////////////////////////////////
MaterialPtr RemoteGeometry::Material() const
{
  return this->material;
}

//////////////////////////////////////////////////
void RemoteGeometry::SetMaterial(MaterialPtr _material, bool _unique)
{
  if (!_material)
    return;
  MaterialPtr mat = (_unique && _material) ? _material->Clone() : _material;
  this->material = std::dynamic_pointer_cast<RemoteMaterial>(mat);
  this->ownsMaterial = _unique;

  if (auto p = this->parent.lock())
  {
    if (this->scene && !p->IsMirrored())
      this->scene->MarkNodeCreated(static_cast<uint64_t>(p->Id()));
  }
}

//////////////////////////////////////////////////
GeometryPtr RemoteGeometry::Clone() const
{
  if (!this->scene)
    return nullptr;
  GeometryPtr copy;
  switch (this->geomKind)
  {
    case remote::GeometryKind::Box: copy = this->scene->CreateBox(); break;
    case remote::GeometryKind::Sphere: copy = this->scene->CreateSphere(); break;
    case remote::GeometryKind::Cylinder: copy = this->scene->CreateCylinder(); break;
    case remote::GeometryKind::Cone: copy = this->scene->CreateCone(); break;
    case remote::GeometryKind::Plane: copy = this->scene->CreatePlane(); break;
    default: return nullptr;
  }
  if (copy && this->material)
    copy->SetMaterial(this->material, true);
  return copy;
}

//////////////////////////////////////////////////
void RemoteGeometry::Destroy()
{
  if (this->ownsMaterial && this->material && this->scene)
    this->scene->DestroyMaterial(this->material);
  this->material.reset();
  BaseGeometry<RemoteObject>::Destroy();
  this->parent.reset();
}

//////////////////////////////////////////////////
math::AxisAlignedBox RemoteGeometry::LocalBoundingBox() const
{
  return this->localBounds;
}

//////////////////////////////////////////////////
void RemoteGeometry::PopulateNodeUpsert(remote::NodeUpsert &_out) const
{
  _out.geom_kind = this->geomKind;
  for (int i = 0; i < 4; ++i)
    _out.geom_params[i] = this->geomParams[i];
  if (this->material && _out.material_id == 0)
    _out.material_id = static_cast<uint64_t>(this->material->Id());
}

//////////////////////////////////////////////////
void RemoteGeometry::SetParent(RemoteVisualPtr _parent)
{
  this->parent = _parent;
}

//////////////////////////////////////////////////
// RemoteSubMesh
//////////////////////////////////////////////////
RemoteSubMesh::RemoteSubMesh() = default;
RemoteSubMesh::~RemoteSubMesh() = default;

void RemoteSubMesh::SetMaterialImpl(MaterialPtr _material)
{
  this->material = _material;
}

//////////////////////////////////////////////////
// RemoteMesh
//////////////////////////////////////////////////
RemoteMesh::RemoteMesh()
{
  this->geomKind = remote::GeometryKind::MeshUri;
}

//////////////////////////////////////////////////
RemoteMesh::~RemoteMesh()
{
}

//////////////////////////////////////////////////
void RemoteMesh::Init()
{
  BaseMesh<RemoteGeometry>::Init();
  this->subMeshes = std::make_shared<RemoteSubMeshStore>();
}

//////////////////////////////////////////////////
SubMeshStorePtr RemoteMesh::SubMeshes() const
{
  return this->subMeshes;
}

//////////////////////////////////////////////////
MaterialPtr RemoteMesh::Material() const
{
  if (this->material)
    return this->material;
  return RemoteGeometry::Material();
}

//////////////////////////////////////////////////
void RemoteMesh::SetMaterial(MaterialPtr _material, bool _unique)
{
  BaseMesh<RemoteGeometry>::SetMaterial(_material, _unique);
  RemoteGeometry::SetMaterial(this->material ? this->material : _material, false);
}

//////////////////////////////////////////////////
GeometryPtr RemoteMesh::Clone() const
{
  if (!this->scene)
    return nullptr;
  auto cloned = this->scene->CreateMesh(this->meshDescriptor);
  if (cloned && this->Material())
    cloned->SetMaterial(this->Material(), true);
  return cloned;
}

//////////////////////////////////////////////////
void RemoteMesh::Destroy()
{
  BaseMesh<RemoteGeometry>::Destroy();
  if (this->subMeshes)
    this->subMeshes->RemoveAll();
}

//////////////////////////////////////////////////
void RemoteMesh::LoadFromDescriptor(const MeshDescriptor &_desc)
{
  this->meshDescriptor = _desc;

  // Populate meshName from explicit common::Mesh if caller left meshName empty.
  if (this->meshDescriptor.mesh && this->meshDescriptor.meshName.empty())
    this->meshDescriptor.meshName = this->meshDescriptor.mesh->Name();

  // URI-first AssetRef: never force MeshDescriptor::Load() (which logs gzerr
  // or pulls in MeshManager lookups) when the caller passes a URI-only
  // MeshDescriptor for remote rendering!
  const remote::AssetKind guessedKind =
      GuessMeshAssetKind(this->meshDescriptor.meshName);
  const bool isUriBacked =
      LooksLikeMeshFileOrUri(this->meshDescriptor.meshName, guessedKind);

  if (!this->meshDescriptor.mesh && !isUriBacked &&
      !this->meshDescriptor.meshName.empty())
  {
    this->meshDescriptor.Load();
  }

  if (!this->meshDescriptor.meshName.empty())
  {
    this->geomKind = remote::GeometryKind::MeshUri;
    this->assetRef.uri = this->meshDescriptor.meshName;
    this->assetRef.asset_id = remote::HashAssetUri64(this->assetRef.uri);
    this->assetRef.kind = guessedKind;
    this->assetRef.submesh_name = this->meshDescriptor.subMeshName;
    this->assetRef.center_submesh = this->meshDescriptor.centerSubMesh;
  }

  // Extract cached local AABB & submesh table from common::Mesh if already
  // loaded in memory (without triggering any disk/Assimp load).
  if (this->subMeshes)
    this->subMeshes->RemoveAll();

  const common::Mesh *cmesh = this->meshDescriptor.mesh;
  if (!cmesh && !this->meshDescriptor.meshName.empty())
  {
    cmesh = common::MeshManager::Instance()->MeshByName(
        this->meshDescriptor.meshName);
  }
  if (cmesh)
  {
    const auto meta =
        GetOrExtractMeshMeta(cmesh, this->meshDescriptor.subMeshName);
    this->localBounds = meta.localBounds;
    if (this->subMeshes)
    {
      for (const auto &[smId, smName] : meta.subMeshes)
      {
        auto rsm = RemoteSubMeshPtr(new RemoteSubMesh());
        rsm->scene = this->scene;
        rsm->id = smId;
        rsm->name = smName;
        this->subMeshes->Add(rsm);
      }
    }

    // If mesh has no on-disk URI (e.g. procedurally constructed common::Mesh),
    // also attach compact inline vertex/index buffers as fallback.
    if (!isUriBacked)
    {
      const unsigned int count = cmesh->SubMeshCount();
      this->geomKind = remote::GeometryKind::MeshInline;
      this->hasInlineMesh = true;
      this->inlineMesh.mesh_id =
          this->assetRef.asset_id != 0 ? this->assetRef.asset_id
                                       : static_cast<uint64_t>(this->id);
      this->inlineMesh.positions.clear();
      this->inlineMesh.normals.clear();
      this->inlineMesh.uvs.clear();
      this->inlineMesh.indices.clear();
      uint32_t baseVertex = 0;
      for (unsigned int i = 0; i < count; ++i)
      {
        auto sm = cmesh->SubMeshByIndex(i).lock();
        if (!sm)
          continue;
        const unsigned int vcount = sm->VertexCount();
        const bool hasN = sm->NormalCount() == vcount;
        const bool hasUv = sm->TexCoordCount() == vcount;
        for (unsigned int v = 0; v < vcount; ++v)
        {
          const auto &p = sm->Vertex(v);
          this->inlineMesh.positions.push_back(static_cast<float>(p.X()));
          this->inlineMesh.positions.push_back(static_cast<float>(p.Y()));
          this->inlineMesh.positions.push_back(static_cast<float>(p.Z()));
          if (hasN)
          {
            const auto &n = sm->Normal(v);
            this->inlineMesh.normals.push_back(static_cast<float>(n.X()));
            this->inlineMesh.normals.push_back(static_cast<float>(n.Y()));
            this->inlineMesh.normals.push_back(static_cast<float>(n.Z()));
          }
          if (hasUv)
          {
            const auto &uv = sm->TexCoord(v);
            this->inlineMesh.uvs.push_back(static_cast<float>(uv.X()));
            this->inlineMesh.uvs.push_back(static_cast<float>(uv.Y()));
          }
        }
        const unsigned int icount = sm->IndexCount();
        for (unsigned int idx = 0; idx < icount; ++idx)
        {
          this->inlineMesh.indices.push_back(baseVertex + sm->Index(idx));
        }
        baseVertex += vcount;
      }
    }
  }
}

//////////////////////////////////////////////////
void RemoteMesh::PopulateNodeUpsert(remote::NodeUpsert &_out) const
{
  RemoteGeometry::PopulateNodeUpsert(_out);
  _out.geom_kind = this->geomKind;
  _out.mesh_asset = this->assetRef;
  _out.has_inline_mesh = this->hasInlineMesh;
  if (this->hasInlineMesh)
    _out.inline_mesh = this->inlineMesh;
}

//////////////////////////////////////////////////
// RemoteCapsule
//////////////////////////////////////////////////
RemoteCapsule::RemoteCapsule()
{
  this->geomKind = remote::GeometryKind::Capsule;
  this->geomParams[0] = static_cast<float>(this->radius);
  this->geomParams[1] = static_cast<float>(this->length);
}

RemoteCapsule::~RemoteCapsule() = default;

void RemoteCapsule::SetRadius(double _radius)
{
  BaseCapsule<RemoteGeometry>::SetRadius(_radius);
  this->geomParams[0] = static_cast<float>(_radius);
  const double halfZ = 0.5 * this->length + this->radius;
  this->localBounds = math::AxisAlignedBox(
      math::Vector3d(-this->radius, -this->radius, -halfZ),
      math::Vector3d(this->radius, this->radius, halfZ));
  if (auto p = this->parent.lock())
    if (this->scene && !p->IsMirrored())
      this->scene->MarkNodeCreated(static_cast<uint64_t>(p->Id()));
}

void RemoteCapsule::SetLength(double _length)
{
  BaseCapsule<RemoteGeometry>::SetLength(_length);
  this->geomParams[1] = static_cast<float>(_length);
  const double halfZ = 0.5 * this->length + this->radius;
  this->localBounds = math::AxisAlignedBox(
      math::Vector3d(-this->radius, -this->radius, -halfZ),
      math::Vector3d(this->radius, this->radius, halfZ));
  if (auto p = this->parent.lock())
    if (this->scene && !p->IsMirrored())
      this->scene->MarkNodeCreated(static_cast<uint64_t>(p->Id()));
}

void RemoteCapsule::PreRender()
{
  BaseCapsule<RemoteGeometry>::PreRender();
  if (this->capsuleDirty)
  {
    this->geomParams[0] = static_cast<float>(this->radius);
    this->geomParams[1] = static_cast<float>(this->length);
    this->capsuleDirty = false;
  }
}

void RemoteCapsule::PopulateNodeUpsert(remote::NodeUpsert &_out) const
{
  RemoteGeometry::PopulateNodeUpsert(_out);
  _out.geom_kind = remote::GeometryKind::Capsule;
  _out.geom_params[0] = static_cast<float>(this->radius);
  _out.geom_params[1] = static_cast<float>(this->length);
}

//////////////////////////////////////////////////
// RemoteDynamicGeometry
//////////////////////////////////////////////////
RemoteDynamicGeometry::RemoteDynamicGeometry(
    RemoteScenePtr _scene, uint64_t _geomId)
  : scene(std::move(_scene)), geomId(_geomId)
{
}

RemoteDynamicGeometry::~RemoteDynamicGeometry()
{
  this->Destroy();
}

void RemoteDynamicGeometry::SetParentVisualId(uint64_t _parentVisualId)
{
  if (this->parentVisualId != _parentVisualId)
  {
    this->parentVisualId = _parentVisualId;
    this->dirty = true;
    this->Update();
  }
}

void RemoteDynamicGeometry::SetOperationType(MarkerType _opType)
{
  this->opType = _opType;
  this->dirty = true;
}

void RemoteDynamicGeometry::SetLineWidth(float _width)
{
  this->lineWidth = _width;
  this->dirty = true;
}

void RemoteDynamicGeometry::AddPoint(
    const math::Vector3d &_pt, const math::Color &_color)
{
  this->positions.push_back(static_cast<float>(_pt.X()));
  this->positions.push_back(static_cast<float>(_pt.Y()));
  this->positions.push_back(static_cast<float>(_pt.Z()));
  this->colors.push_back(_color.R());
  this->colors.push_back(_color.G());
  this->colors.push_back(_color.B());
  this->colors.push_back(_color.A());
  this->dirty = true;
}

void RemoteDynamicGeometry::AddPoint(
    double _x, double _y, double _z, const math::Color &_color)
{
  this->AddPoint(math::Vector3d(_x, _y, _z), _color);
}

void RemoteDynamicGeometry::SetPoint(
    unsigned int _index, const math::Vector3d &_pt)
{
  const size_t base = static_cast<size_t>(_index) * 3u;
  if (base + 2u >= this->positions.size())
    return;
  this->positions[base + 0u] = static_cast<float>(_pt.X());
  this->positions[base + 1u] = static_cast<float>(_pt.Y());
  this->positions[base + 2u] = static_cast<float>(_pt.Z());
  this->dirty = true;
}

void RemoteDynamicGeometry::SetColor(
    unsigned int _index, const math::Color &_color)
{
  const size_t base = static_cast<size_t>(_index) * 4u;
  if (base + 3u >= this->colors.size())
    return;
  this->colors[base + 0u] = _color.R();
  this->colors[base + 1u] = _color.G();
  this->colors[base + 2u] = _color.B();
  this->colors[base + 3u] = _color.A();
  this->dirty = true;
}

math::Vector3d RemoteDynamicGeometry::Point(unsigned int _index) const
{
  const size_t base = static_cast<size_t>(_index) * 3u;
  if (base + 2u >= this->positions.size())
    return math::Vector3d(math::INF_D, math::INF_D, math::INF_D);
  return math::Vector3d(
      this->positions[base], this->positions[base + 1u],
      this->positions[base + 2u]);
}

unsigned int RemoteDynamicGeometry::PointCount() const
{
  return static_cast<unsigned int>(this->positions.size() / 3u);
}

void RemoteDynamicGeometry::Clear()
{
  this->positions.clear();
  this->colors.clear();
  this->dirty = true;
}

void RemoteDynamicGeometry::SetMaterial(MaterialPtr _material, bool _unique)
{
  if (!_material)
    return;
  MaterialPtr mat = _unique ? _material->Clone() : _material;
  this->material = std::dynamic_pointer_cast<RemoteMaterial>(mat);
  this->ownsMaterial = _unique;
  this->dirty = true;
  this->Update();
}

MaterialPtr RemoteDynamicGeometry::Material() const
{
  return this->material;
}

void RemoteDynamicGeometry::Update()
{
  if (this->destroyed)
    return;
  if (this->dirty && this->scene)
  {
    this->scene->MarkDynamicGeometryDirty(this->geomId);
    this->dirty = false;
  }
}

void RemoteDynamicGeometry::Destroy()
{
  if (this->destroyed)
    return;
  this->destroyed = true;
  if (this->scene)
    this->scene->MarkDynamicGeometryDestroyed(this->geomId);
  if (this->ownsMaterial && this->material && this->scene)
    this->scene->DestroyMaterial(this->material);
  this->material.reset();
}

remote::DynamicGeometryUpsert RemoteDynamicGeometry::ToWire() const
{
  remote::DynamicGeometryUpsert out;
  out.geom_id = this->geomId;
  out.parent_visual_id = this->parentVisualId;
  out.material_id = this->material
      ? static_cast<uint64_t>(this->material->Id()) : 0ull;
  out.prim_type = ConvertMarkerType(this->opType);
  out.line_width = this->lineWidth;
  out.positions = this->positions;
  out.colors = this->colors;
  return out;
}

//////////////////////////////////////////////////
// RemoteGrid
//////////////////////////////////////////////////
RemoteGrid::RemoteGrid() = default;
RemoteGrid::~RemoteGrid() { this->Destroy(); }

void RemoteGrid::Init()
{
  BaseGrid<RemoteGeometry>::Init();
  if (this->scene)
  {
    this->dynGeom = std::make_shared<RemoteDynamicGeometry>(
        this->scene, this->scene->NextDynamicGeomId());
    this->scene->RegisterDynamicGeometry(this->dynGeom);
  }
  this->gridDirty = true;
  this->RebuildDynamic();
}

void RemoteGrid::PreRender()
{
  BaseGrid<RemoteGeometry>::PreRender();
  if (this->dynGeom)
  {
    if (auto p = this->parent.lock())
      this->dynGeom->SetParentVisualId(static_cast<uint64_t>(p->Id()));
  }
  if (this->gridDirty)
  {
    this->RebuildDynamic();
    this->gridDirty = false;
  }
}

void RemoteGrid::Destroy()
{
  if (this->dynGeom)
  {
    this->dynGeom->Destroy();
    this->dynGeom.reset();
  }
  BaseGrid<RemoteGeometry>::Destroy();
}

void RemoteGrid::SetMaterial(MaterialPtr _material, bool _unique)
{
  RemoteGeometry::SetMaterial(_material, _unique);
  if (this->dynGeom)
    this->dynGeom->SetMaterial(this->material, false);
}

void RemoteGrid::SetParent(RemoteVisualPtr _parent)
{
  RemoteGeometry::SetParent(_parent);
  if (this->dynGeom)
  {
    this->dynGeom->SetParentVisualId(
        _parent ? static_cast<uint64_t>(_parent->Id()) : 0ull);
  }
}

void RemoteGrid::RebuildDynamic()
{
  if (!this->dynGeom)
    return;
  if (auto p = this->parent.lock())
    this->dynGeom->SetParentVisualId(static_cast<uint64_t>(p->Id()));
  this->dynGeom->Clear();
  this->dynGeom->SetOperationType(MarkerType::MT_LINE_LIST);

  const double baseExtent =
      (this->cellLength *
       static_cast<double>(this->cellCount - this->cellCount % 2u)) * 0.5;
  const math::Color c = this->material
      ? this->material->Diffuse() : math::Color(0.7f, 0.7f, 0.7f, 1.0f);

  for (unsigned int h = 0; h <= this->verticalCellCount; ++h)
  {
    double hReal = this->heightOffset +
        (static_cast<double>(this->verticalCellCount / 2u) -
         static_cast<double>(h)) * this->cellLength;
    if (this->verticalCellCount % 2u)
      hReal += this->cellLength;

    for (unsigned int i = 0; i <= this->cellCount; ++i)
    {
      double extent = baseExtent;
      if (this->cellCount % 2u)
        extent += this->cellLength;
      const double inc = extent - (static_cast<double>(i) * this->cellLength);
      this->dynGeom->AddPoint(inc, -baseExtent, hReal, c);
      this->dynGeom->AddPoint(inc, extent, hReal, c);
      this->dynGeom->AddPoint(-baseExtent, inc, hReal, c);
      this->dynGeom->AddPoint(extent, inc, hReal, c);
    }
  }
  this->dynGeom->Update();
}

//////////////////////////////////////////////////
// RemoteMarker
//////////////////////////////////////////////////
RemoteMarker::RemoteMarker() = default;
RemoteMarker::~RemoteMarker() { this->Destroy(); }

void RemoteMarker::Init()
{
  BaseMarker<RemoteGeometry>::Init();
  if (this->scene)
  {
    this->dynGeom = std::make_shared<RemoteDynamicGeometry>(
        this->scene, this->scene->NextDynamicGeomId());
    this->scene->RegisterDynamicGeometry(this->dynGeom);
  }
}

void RemoteMarker::PreRender()
{
  BaseMarker<RemoteGeometry>::PreRender();
  if (this->dynGeom)
  {
    if (auto p = this->parent.lock())
      this->dynGeom->SetParentVisualId(static_cast<uint64_t>(p->Id()));
    if (this->markerDirty)
    {
      this->RebuildDynamic();
      this->markerDirty = false;
    }
  }
}

void RemoteMarker::Destroy()
{
  if (this->dynGeom)
  {
    this->dynGeom->Destroy();
    this->dynGeom.reset();
  }
  BaseMarker<RemoteGeometry>::Destroy();
}

void RemoteMarker::SetMaterial(MaterialPtr _material, bool _unique)
{
  RemoteGeometry::SetMaterial(_material, _unique);
  if (this->dynGeom)
    this->dynGeom->SetMaterial(this->material, false);
}

void RemoteMarker::SetParent(RemoteVisualPtr _parent)
{
  RemoteGeometry::SetParent(_parent);
  if (this->dynGeom)
  {
    this->dynGeom->SetParentVisualId(
        _parent ? static_cast<uint64_t>(_parent->Id()) : 0ull);
  }
}

void RemoteMarker::SetPoint(unsigned int _index, const math::Vector3d &_value)
{
  if (this->dynGeom)
    this->dynGeom->SetPoint(_index, _value);
  this->markerDirty = true;
}

void RemoteMarker::AddPoint(
    const math::Vector3d &_pt, const math::Color &_color)
{
  if (this->dynGeom)
    this->dynGeom->AddPoint(_pt, _color);
  this->markerDirty = true;
}

void RemoteMarker::ClearPoints()
{
  if (this->dynGeom)
    this->dynGeom->Clear();
  this->markerDirty = true;
}

void RemoteMarker::SetType(const MarkerType _markerType)
{
  BaseMarker<RemoteGeometry>::SetType(_markerType);
  if (this->dynGeom)
    this->dynGeom->SetOperationType(_markerType);
}

MarkerType RemoteMarker::Type() const
{
  return this->markerType;
}

void RemoteMarker::RebuildDynamic()
{
  if (!this->dynGeom)
    return;
  this->dynGeom->SetOperationType(this->markerType);
  this->dynGeom->SetLineWidth(static_cast<float>(this->size));
  this->dynGeom->Update();
}

//////////////////////////////////////////////////
// RemoteWireBox
//////////////////////////////////////////////////
RemoteWireBox::RemoteWireBox() = default;
RemoteWireBox::~RemoteWireBox() { this->Destroy(); }

void RemoteWireBox::Init()
{
  BaseWireBox<RemoteGeometry>::Init();
  if (this->scene)
  {
    this->dynGeom = std::make_shared<RemoteDynamicGeometry>(
        this->scene, this->scene->NextDynamicGeomId());
    this->scene->RegisterDynamicGeometry(this->dynGeom);
  }
  this->wireBoxDirty = true;
}

void RemoteWireBox::PreRender()
{
  BaseWireBox<RemoteGeometry>::PreRender();
  if (this->dynGeom)
  {
    if (auto p = this->parent.lock())
      this->dynGeom->SetParentVisualId(static_cast<uint64_t>(p->Id()));
  }
  if (this->wireBoxDirty)
  {
    this->RebuildDynamic();
    this->wireBoxDirty = false;
  }
}

void RemoteWireBox::Destroy()
{
  if (this->dynGeom)
  {
    this->dynGeom->Destroy();
    this->dynGeom.reset();
  }
  BaseWireBox<RemoteGeometry>::Destroy();
}

void RemoteWireBox::SetMaterial(MaterialPtr _material, bool _unique)
{
  RemoteGeometry::SetMaterial(_material, _unique);
  if (this->dynGeom)
    this->dynGeom->SetMaterial(this->material, false);
  this->wireBoxDirty = true;
}

void RemoteWireBox::SetParent(RemoteVisualPtr _parent)
{
  RemoteGeometry::SetParent(_parent);
  if (this->dynGeom)
  {
    this->dynGeom->SetParentVisualId(
        _parent ? static_cast<uint64_t>(_parent->Id()) : 0ull);
  }
}

void RemoteWireBox::RebuildDynamic()
{
  if (!this->dynGeom)
    return;
  if (auto p = this->parent.lock())
    this->dynGeom->SetParentVisualId(static_cast<uint64_t>(p->Id()));
  this->dynGeom->Clear();
  this->dynGeom->SetOperationType(MarkerType::MT_LINE_LIST);

  const math::Vector3d mn = this->box.Min();
  const math::Vector3d mx = this->box.Max();
  if (!mn.IsFinite() || !mx.IsFinite() ||
      mn.X() > mx.X() || mn.Y() > mx.Y() || mn.Z() > mx.Z())
  {
    return;
  }
  const math::Color c = this->material
      ? this->material->Diffuse() : math::Color::White;
  auto seg = [&](const math::Vector3d &_a, const math::Vector3d &_b)
  {
    this->dynGeom->AddPoint(_a, c);
    this->dynGeom->AddPoint(_b, c);
  };
  // 12 edges of axis-aligned box
  seg({mn.X(), mn.Y(), mn.Z()}, {mx.X(), mn.Y(), mn.Z()});
  seg({mn.X(), mn.Y(), mn.Z()}, {mn.X(), mx.Y(), mn.Z()});
  seg({mn.X(), mn.Y(), mn.Z()}, {mn.X(), mn.Y(), mx.Z()});
  seg({mx.X(), mx.Y(), mx.Z()}, {mn.X(), mx.Y(), mx.Z()});
  seg({mx.X(), mx.Y(), mx.Z()}, {mx.X(), mn.Y(), mx.Z()});
  seg({mx.X(), mx.Y(), mx.Z()}, {mx.X(), mx.Y(), mn.Z()});
  seg({mn.X(), mx.Y(), mn.Z()}, {mx.X(), mx.Y(), mn.Z()});
  seg({mn.X(), mx.Y(), mn.Z()}, {mn.X(), mx.Y(), mx.Z()});
  seg({mx.X(), mn.Y(), mn.Z()}, {mx.X(), mx.Y(), mn.Z()});
  seg({mx.X(), mn.Y(), mn.Z()}, {mx.X(), mn.Y(), mx.Z()});
  seg({mn.X(), mn.Y(), mx.Z()}, {mx.X(), mn.Y(), mx.Z()});
  seg({mn.X(), mn.Y(), mx.Z()}, {mn.X(), mx.Y(), mx.Z()});
  this->dynGeom->Update();
}

//////////////////////////////////////////////////
// RemoteText
//////////////////////////////////////////////////
RemoteText::RemoteText()
{
  this->geomKind = remote::GeometryKind::Text;
}

RemoteText::~RemoteText() = default;

void RemoteText::PreRender()
{
  BaseText<RemoteGeometry>::PreRender();
  if (this->textDirty)
  {
    if (auto p = this->parent.lock())
      if (this->scene && !p->IsMirrored())
        this->scene->MarkNodeCreated(static_cast<uint64_t>(p->Id()));
    this->textDirty = false;
  }
}

void RemoteText::PopulateNodeUpsert(remote::NodeUpsert &_out) const
{
  RemoteGeometry::PopulateNodeUpsert(_out);
  _out.geom_kind = remote::GeometryKind::Text;
  _out.text_value = this->text;
  _out.geom_params[0] = this->charHeight;
  _out.depth_check_enabled = !this->onTop;
  _out.cast_shadows = false;
  _out.properties.push_back(remote::PropertyKV::Vec4(
      "text_color",
      this->color.R(), this->color.G(), this->color.B(), this->color.A()));
}

//////////////////////////////////////////////////
// RemoteHeightmap
//////////////////////////////////////////////////
RemoteHeightmap::RemoteHeightmap(const HeightmapDescriptor &_desc)
  : BaseHeightmap<RemoteGeometry>(_desc)
{
  this->geomKind = remote::GeometryKind::Heightmap;
}

RemoteHeightmap::~RemoteHeightmap() = default;

void RemoteHeightmap::Init()
{
  BaseHeightmap<RemoteGeometry>::Init();
  const auto sz = this->descriptor.Size();
  this->localBounds = math::AxisAlignedBox(
      math::Vector3d(-sz.X() * 0.5, -sz.Y() * 0.5, 0.0),
      math::Vector3d(sz.X() * 0.5, sz.Y() * 0.5, sz.Z()));
}

void RemoteHeightmap::PopulateNodeUpsert(remote::NodeUpsert &_out) const
{
  RemoteGeometry::PopulateNodeUpsert(_out);
  _out.geom_kind = remote::GeometryKind::Heightmap;
  const auto sz = this->descriptor.Size();
  _out.geom_params[0] = static_cast<float>(sz.X());
  _out.geom_params[1] = static_cast<float>(sz.Y());
  _out.geom_params[2] = static_cast<float>(sz.Z());
}
