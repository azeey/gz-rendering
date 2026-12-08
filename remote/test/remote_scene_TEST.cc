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
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <gz/common/Mesh.hh>
#include <gz/common/SubMesh.hh>
#include <gz/math/Inertial.hh>
#include <gz/math/MassMatrix3.hh>

#include "gz/rendering/ArrowVisual.hh"
#include "gz/rendering/AxisVisual.hh"
#include "gz/rendering/COMVisual.hh"
#include "gz/rendering/FrustumVisual.hh"
#include "gz/rendering/GraphicsAPI.hh"
#include "gz/rendering/Grid.hh"
#include "gz/rendering/GizmoVisual.hh"
#include "gz/rendering/Image.hh"
#include "gz/rendering/InertiaVisual.hh"
#include "gz/rendering/JointVisual.hh"
#include "gz/rendering/LightVisual.hh"
#include "gz/rendering/Material.hh"
#include "gz/rendering/Mesh.hh"
#include "gz/rendering/MeshDescriptor.hh"
#include "gz/rendering/PixelFormat.hh"
#include "gz/rendering/Text.hh"
#include "gz/rendering/WireBox.hh"
#include "gz/rendering/remote/RemoteLight.hh"
#include "gz/rendering/remote/RemoteMaterial.hh"
#include "gz/rendering/remote/RemoteRenderEngine.hh"
#include "gz/rendering/remote/RemoteScene.hh"
#include "gz/rendering/remote/RemoteSensor.hh"
#include "gz/rendering/remote/RemoteViewportInterface.hh"
#include "gz/rendering/remote/RemoteVisual.hh"
#include "gz/rendering/remote/SensorBufferRing.hh"

using namespace gz;
using namespace rendering;

/////////////////////////////////////////////////
TEST(RemoteSceneTest, ShadowGraphReadsAndDirtyBatching)
{
  auto *eng = RemoteRenderEngine::Instance();
  ASSERT_NE(nullptr, eng);
  ASSERT_TRUE(eng->Load({{"offline", "true"}, {"role", "authoritative"}}));
  ASSERT_TRUE(eng->Init());
  EXPECT_EQ(GraphicsAPI::REMOTE, eng->GraphicsAPI());

  auto baseScene = eng->CreateScene("remote_unit_scene");
  ASSERT_NE(nullptr, baseScene);
  auto scene = std::dynamic_pointer_cast<RemoteScene>(baseScene);
  ASSERT_NE(nullptr, scene);

  // Verify cross-interface dynamic_pointer_cast
  auto sceneIface =
      std::dynamic_pointer_cast<remote::RemoteSceneInterface>(baseScene);
  ASSERT_NE(nullptr, sceneIface);
  EXPECT_EQ("authoritative", sceneIface->Role());
  EXPECT_EQ("world", sceneIface->NamespacePrefix());
  EXPECT_FALSE(sceneIface->IsOverlayClient());

  // Build shadow scene graph: parent -> child visual with box + material
  auto mat = scene->CreateMaterial("red_mat");
  mat->SetDiffuse(1.0, 0.0, 0.0, 1.0);
  mat->SetRoughness(0.3f);
  mat->SetMetalness(0.8f);

  auto parentVis = scene->CreateVisual("parent_link");
  parentVis->SetLocalPosition(1.0, 2.0, 3.0);
  parentVis->SetUserData("gazebo-entity", uint64_t{42});
  scene->RootVisual()->AddChild(parentVis);

  auto childVis = scene->CreateVisual("child_box");
  childVis->AddGeometry(scene->CreateBox());
  childVis->SetMaterial(mat, false);
  childVis->SetLocalPosition(0.5, 0.0, 0.0);
  childVis->SetLocalScale(2.0, 2.0, 2.0);
  parentVis->AddChild(childVis);

  // Zero-IPC shadow graph reads
  EXPECT_EQ(parentVis, scene->VisualByName("parent_link"));
  EXPECT_EQ(childVis, scene->NodeByName("child_box"));
  EXPECT_EQ(math::Vector3d(1.5, 2.0, 3.0), childVis->WorldPosition());
  EXPECT_EQ(42u, std::get<uint64_t>(parentVis->UserData("gazebo-entity")));
  const auto bbox = childVis->BoundingBox();
  EXPECT_NEAR(0.5, bbox.Min().X(), 1e-5);
  EXPECT_NEAR(2.5, bbox.Max().X(), 1e-5);

  // Composite Base* overlay templates (Grid, WireBox, GizmoVisual)
  auto gridVis = scene->CreateVisual("grid_vis");
  auto grid = scene->CreateGrid();
  grid->SetCellCount(4);
  grid->SetCellLength(1.0);
  gridVis->AddGeometry(grid);
  scene->RootVisual()->AddChild(gridVis);

  auto wbVis = scene->CreateVisual("wb_vis");
  auto wb = scene->CreateWireBox();
  wb->SetBox(math::AxisAlignedBox({-1, -1, -1}, {1, 1, 1}));
  wbVis->AddGeometry(wb);
  scene->RootVisual()->AddChild(wbVis);

  auto gizmo = scene->CreateGizmoVisual();
  ASSERT_NE(nullptr, gizmo);
  scene->RootVisual()->AddChild(gizmo);

  // Flush #1 in PreRender(): should produce ONE ordered SceneDeltaBatch
  scene->PreRender();
  EXPECT_EQ(1u, scene->FlushCount());
  const auto batch1 = scene->LastFlushedBatch();
  EXPECT_EQ(1u, batch1.seq);
  EXPECT_EQ("world", batch1.namespace_prefix);
  EXPECT_FALSE(batch1.materials.empty());
  EXPECT_FALSE(batch1.nodes.empty());
  EXPECT_GE(batch1.dynamic_geoms.size(), 2u);  // Grid + WireBox

  // Verify parent precedes child in ordered batch1.nodes
  int parentIdx = -1;
  int childIdx = -1;
  for (size_t i = 0; i < batch1.nodes.size(); ++i)
  {
    if (batch1.nodes[i].name == "parent_link") parentIdx = static_cast<int>(i);
    if (batch1.nodes[i].name == "child_box") childIdx = static_cast<int>(i);
  }
  ASSERT_GE(parentIdx, 0);
  ASSERT_GE(childIdx, 0);
  EXPECT_LT(parentIdx, childIdx);
  EXPECT_EQ(42u, batch1.nodes[parentIdx].entity_id);

  // Second PreRender() with no mutations must NOT emit another batch
  scene->PreRender();
  EXPECT_EQ(1u, scene->FlushCount());

  // Pose + flag mutation -> Flush #2 emits compact transform + visual_flags
  parentVis->SetLocalPosition(4.0, 5.0, 6.0);
  childVis->SetWireframe(true);
  childVis->SetVisibilityFlags(0x03u);
  scene->PreRender();
  EXPECT_EQ(2u, scene->FlushCount());
  const auto batch2 = scene->LastFlushedBatch();
  EXPECT_EQ(2u, batch2.seq);
  EXPECT_EQ(1u, batch2.transforms.size());
  EXPECT_DOUBLE_EQ(4.0, batch2.transforms[0].local_pose.px);
  EXPECT_GE(batch2.visual_flags.size(), 2u);

  // Phase 3 photorealism PropertyKV + area light + RayTable hook checks
  scene->SetSceneExtensionProperty(
      remote::PropertyKV::String(remote::props::kHdriUri, "file:///studio.hdr"));
  scene->SetSceneExtensionProperty(
      remote::PropertyKV::Float(remote::props::kHdriIntensity, 1.5f));

  auto rmat = std::dynamic_pointer_cast<RemoteMaterial>(mat);
  ASSERT_NE(nullptr, rmat);
  rmat->SetExtensionProperty(
      remote::PropertyKV::Float(remote::props::kClearcoat, 0.8f));
  rmat->SetExtensionProperty(
      remote::PropertyKV::Float(remote::props::kTransmission, 0.6f));
  rmat->SetExtensionProperty(
      remote::PropertyKV::Float(remote::props::kIor, 1.52f));
  rmat->SetExtensionProperty(
      remote::PropertyKV::Float(remote::props::kSheen, 0.25f));

  auto areaLight = std::dynamic_pointer_cast<RemotePointLight>(
      scene->CreatePointLight("studio_rect_light"));
  ASSERT_NE(nullptr, areaLight);
  areaLight->SetLightKind(remote::LightKind::RectArea);
  areaLight->SetExtensionProperty(
      remote::PropertyKV::Float(remote::props::kAreaWidth, 2.0f));
  areaLight->SetExtensionProperty(
      remote::PropertyKV::Float(remote::props::kAreaHeight, 1.0f));
  scene->RootVisual()->AddChild(areaLight);

  auto physCam = std::dynamic_pointer_cast<RemoteCamera>(
      scene->CreateCamera("phys_cam"));
  ASSERT_NE(nullptr, physCam);
  physCam->SetExtensionProperty(
      remote::PropertyKV::Float(remote::props::kExposureEv, -0.5f));
  physCam->SetExtensionProperty(
      remote::PropertyKV::String(remote::props::kTonemapper, "agx"));
  scene->RootVisual()->AddChild(physCam);

  auto rtLidar = std::dynamic_pointer_cast<RemoteGpuRays>(
      scene->CreateGpuRays("rt_lidar"));
  ASSERT_NE(nullptr, rtLidar);
  remote::RayTableSpec rtSpec;
  rtSpec.ray_count = 3;
  rtSpec.max_returns = 2;
  rtSpec.ray_dirs = {1.0f, 0.0f, 0.0f, 0.9f, 0.1f, 0.0f, 0.9f, -0.1f, 0.0f};
  rtSpec.ray_origins = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
  rtSpec.ray_time_offsets_ns = {0, 50000, 100000};
  rtLidar->SetRayTable(rtSpec);
  rtLidar->SetRequestSemanticIds(true);
  scene->RootVisual()->AddChild(rtLidar);

  scene->PreRender();
  EXPECT_EQ(3u, scene->FlushCount());
  const auto batch3 = scene->LastFlushedBatch();
  ASSERT_TRUE(batch3.has_scene_config);
  EXPECT_EQ(2u, batch3.scene_config.properties.size());
  ASSERT_EQ(1u, batch3.materials.size());
  EXPECT_EQ(4u, batch3.materials[0].properties.size());
  ASSERT_EQ(1u, batch3.lights.size());
  EXPECT_EQ(remote::LightKind::RectArea, batch3.lights[0].kind);
  EXPECT_EQ(2u, batch3.lights[0].properties.size());
  ASSERT_EQ(2u, batch3.sensors.size());

  bool checkedPhysCam = false;
  bool checkedRtLidar = false;
  for (const auto &su : batch3.sensors)
  {
    if (su.name == "phys_cam")
    {
      checkedPhysCam = true;
      EXPECT_EQ(2u, su.properties.size());
    }
    else if (su.name == "rt_lidar")
    {
      checkedRtLidar = true;
      EXPECT_TRUE(su.has_ray_table);
      EXPECT_EQ(3u, su.width);
      EXPECT_EQ(1u, su.height);
      EXPECT_EQ(3u, su.ray_table.ray_count);
      EXPECT_EQ(2u, su.ray_table.max_returns);
      EXPECT_NE(0u, su.output_mask & remote::kSensorOutSemanticId);
      EXPECT_NE(0u, su.output_mask & remote::kSensorOutReturnIndex);
    }
  }
  EXPECT_TRUE(checkedPhysCam);
  EXPECT_TRUE(checkedRtLidar);

  const auto trigItem = rtLidar->ToTriggerItem();
  EXPECT_EQ(3u, trigItem.width);
  EXPECT_EQ(1u, trigItem.height);
  EXPECT_NE(0u, trigItem.output_mask & remote::kSensorOutSemanticId);
  EXPECT_NE(0u, trigItem.output_mask & remote::kSensorOutReturnIndex);

  remote::SensorResultItem rtRes;
  rtRes.width = 3;
  rtRes.height = 1;
  rtRes.depth_data = {1.5f, 2.5f, 3.5f};
  rtRes.intensity_data = {0.4f, 0.5f, 0.6f};
  rtRes.semantic_id_data = {10u, 20u, 30u};
  rtRes.return_index_data = {0u, 1u, 0u};
  rtLidar->ApplyBatchResult(rtRes);
  ASSERT_EQ(3u, rtLidar->SemanticIds().size());
  EXPECT_EQ(20u, rtLidar->SemanticIds()[1]);
  ASSERT_EQ(3u, rtLidar->ReturnIndices().size());
  EXPECT_EQ(1u, rtLidar->ReturnIndices()[1]);

  // Duplicate & empty submesh names (e.g. multi-primitive glTF meshes such as
  // CommercialRefrigerator.glb's 3-primitive "ChampagneBottles") must all be
  // added without BaseStorage duplicate-name errors.
  common::Mesh dupMesh;
  dupMesh.SetName("test_multi_primitive_mesh");
  auto addTriSubMesh = [&dupMesh](const std::string &_name)
  {
    common::SubMesh sm;
    sm.SetName(_name);
    sm.AddVertex(0.0, 0.0, 0.0);
    sm.AddVertex(1.0, 0.0, 0.0);
    sm.AddVertex(0.0, 1.0, 0.0);
    sm.AddIndex(0);
    sm.AddIndex(1);
    sm.AddIndex(2);
    dupMesh.AddSubMesh(sm);
  };
  addTriSubMesh("ChampagneBottles");
  addTriSubMesh("ChampagneBottles");
  addTriSubMesh("ChampagneBottles");
  addTriSubMesh("");
  addTriSubMesh("");

  MeshDescriptor dupDesc;
  dupDesc.mesh = &dupMesh;
  auto remoteDupMesh = scene->CreateMesh(dupDesc);
  ASSERT_NE(nullptr, remoteDupMesh);
  ASSERT_EQ(5u, remoteDupMesh->SubMeshCount());
  EXPECT_TRUE(remoteDupMesh->HasSubMeshName("ChampagneBottles"));
  std::set<std::string> uniqueSubMeshNames;
  for (unsigned int i = 0; i < remoteDupMesh->SubMeshCount(); ++i)
  {
    auto sm = remoteDupMesh->SubMeshByIndex(i);
    ASSERT_NE(nullptr, sm);
    EXPECT_FALSE(sm->Name().empty());
    EXPECT_TRUE(uniqueSubMeshNames.insert(sm->Name()).second);
  }
  EXPECT_EQ(5u, uniqueSubMeshNames.size());

  // LocalBoundingBox() must transform child geometry by relative pose
  const auto parentLocalBox = parentVis->LocalBoundingBox();
  // childVis is at local (0.5, 0, 0) with scale (2, 2, 2) -> box [-1..1] + 0.5
  EXPECT_NEAR(-0.5, parentLocalBox.Min().X(), 1e-5);
  EXPECT_NEAR(1.5, parentLocalBox.Max().X(), 1e-5);

  // No-op SetLocalPose / SetLocalScale must not trigger redundant delta flushes
  scene->PreRender();
  const uint64_t flushBeforeNoOp = scene->FlushCount();
  parentVis->SetLocalPosition(4.0, 5.0, 6.0);
  childVis->SetLocalScale(2.0, 2.0, 2.0);
  scene->PreRender();
  EXPECT_EQ(flushBeforeNoOp, scene->FlushCount());

  // BaseArrowVisual: RawLocalPose preserves SetOrigin() offsets for cone &
  // cylinder, SetVisible() cascades to Head/Shaft while keeping Rotation hidden,
  // and repeated idle SetVisible(false) produces zero delta flushes.
  auto arrow = scene->CreateArrowVisual();
  ASSERT_NE(nullptr, arrow);
  arrow->ShowArrowHead(true);
  arrow->ShowArrowShaft(true);
  arrow->ShowArrowRotation(false);
  scene->PreRender();

  const auto arrowBatch = scene->LastFlushedBatch();
  bool foundHead = false;
  bool foundShaft = false;
  for (const auto &nu : arrowBatch.nodes)
  {
    if (nu.node_id == static_cast<uint64_t>(arrow->Head()->Id()))
    {
      foundHead = true;
      EXPECT_EQ(static_cast<uint64_t>(arrow->Id()), nu.parent_id);
      // SetOrigin(0,0,-0.5) with scale (0.1,0.1,0.25) -> raw z = +0.125
      EXPECT_NEAR(0.125, nu.local_pose.pz, 1e-5);
    }
    else if (nu.node_id == static_cast<uint64_t>(arrow->Shaft()->Id()))
    {
      foundShaft = true;
      EXPECT_EQ(static_cast<uint64_t>(arrow->Id()), nu.parent_id);
      // SetOrigin(0,0,0.5) with scale (0.05,0.05,0.5) -> raw z = -0.25
      EXPECT_NEAR(-0.25, nu.local_pose.pz, 1e-5);
    }
  }
  EXPECT_TRUE(foundHead);
  EXPECT_TRUE(foundShaft);

  // First SetVisible(false) hides arrow + Head + Shaft
  arrow->SetVisible(false);
  scene->PreRender();
  const auto hideBatch = scene->LastFlushedBatch();
  bool hidHead = false;
  bool hidShaft = false;
  for (const auto &vf : hideBatch.visual_flags)
  {
    if (vf.visual_id == static_cast<uint64_t>(arrow->Head()->Id()))
      hidHead = (!vf.visible && (vf.mask_bits & remote::kVisualFlagVisible));
    if (vf.visual_id == static_cast<uint64_t>(arrow->Shaft()->Id()))
      hidShaft = (!vf.visible && (vf.mask_bits & remote::kVisualFlagVisible));
  }
  EXPECT_TRUE(hidHead);
  EXPECT_TRUE(hidShaft);

  // Repeated idle SetVisible(false) must NOT emit any delta batch
  const uint64_t flushAfterHide = scene->FlushCount();
  arrow->SetVisible(false);
  arrow->SetVisible(false);
  scene->PreRender();
  EXPECT_EQ(flushAfterHide, scene->FlushCount());

  // SetVisible(true) shows Head & Shaft while Rotation ends hidden AFTER arrow
  arrow->SetVisible(true);
  scene->PreRender();
  const auto showBatch = scene->LastFlushedBatch();
  int arrowIdx = -1;
  int rotIdx = -1;
  bool rotVisibleFinal = true;
  bool showedHead = false;
  bool showedShaft = false;
  for (size_t i = 0; i < showBatch.visual_flags.size(); ++i)
  {
    const auto &vf = showBatch.visual_flags[i];
    if (vf.visual_id == static_cast<uint64_t>(arrow->Id()))
      arrowIdx = static_cast<int>(i);
    else if (vf.visual_id == static_cast<uint64_t>(arrow->Head()->Id()))
      showedHead = vf.visible;
    else if (vf.visual_id == static_cast<uint64_t>(arrow->Shaft()->Id()))
      showedShaft = vf.visible;
    else if (vf.visual_id == static_cast<uint64_t>(arrow->Rotation()->Id()))
    {
      rotIdx = static_cast<int>(i);
      rotVisibleFinal = vf.visible;
    }
  }
  EXPECT_TRUE(showedHead);
  EXPECT_TRUE(showedShaft);
  EXPECT_GE(arrowIdx, 0);
  EXPECT_GT(rotIdx, arrowIdx);
  EXPECT_FALSE(rotVisibleFinal);

  eng->Destroy();
}

/////////////////////////////////////////////////
TEST(RemoteSceneTest, Item2SimdAndZeroCopySensorOptimizations)
{
  auto *eng = RemoteRenderEngine::Instance();
  ASSERT_NE(nullptr, eng);
  ASSERT_TRUE(eng->Load({{"offline", "true"}, {"role", "authoritative"}}));
  ASSERT_TRUE(eng->Init());

  auto baseScene = eng->CreateScene("remote_item2_scene");
  ASSERT_NE(nullptr, baseScene);
  auto scene = std::dynamic_pointer_cast<RemoteScene>(baseScene);
  ASSERT_NE(nullptr, scene);

  // 1. URI-only RemoteMesh (mesh == nullptr): must NOT invoke Assimp/MeshManager
  //    or fail, and must emit clean MeshUri without inline vertex buffers.
  MeshDescriptor uriDesc("/virtual/warehouse/big_asset.glb");
  uriDesc.subMeshName = "rack_sub";
  uriDesc.centerSubMesh = true;
  auto uriMesh = scene->CreateMesh(uriDesc);
  ASSERT_NE(nullptr, uriMesh);
  auto uriVis = scene->CreateVisual("uri_only_vis");
  uriVis->AddGeometry(uriMesh);
  scene->RootVisual()->AddChild(uriVis);
  scene->PreRender();
  const auto uriBatch = scene->LastFlushedBatch();
  bool foundUriNode = false;
  for (const auto &nu : uriBatch.nodes)
  {
    if (nu.name == "uri_only_vis")
    {
      foundUriNode = true;
      EXPECT_EQ(remote::GeometryKind::MeshUri, nu.geom_kind);
      EXPECT_EQ("/virtual/warehouse/big_asset.glb", nu.mesh_asset.uri);
      EXPECT_EQ(remote::AssetKind::MeshGltf, nu.mesh_asset.kind);
      EXPECT_EQ("rack_sub", nu.mesh_asset.submesh_name);
      EXPECT_TRUE(nu.mesh_asset.center_submesh);
      EXPECT_FALSE(nu.has_inline_mesh);
    }
  }
  EXPECT_TRUE(foundUriNode);

  // Lock-free anyDirty fast-exit: clean PreRender() emits zero batches.
  const uint64_t flushAfterUri = scene->FlushCount();
  scene->PreRender();
  EXPECT_EQ(flushAfterUri, scene->FlushCount());

  // 2. NEON CopyExternalPixelsToImage exactness at non-16-aligned width (37x19)
  //    with 256-byte GPU-padded row stride across RGBA8 & RGB8 conversions.
  const uint32_t kW = 37u;
  const uint32_t kH = 19u;
  const uint32_t rgbaStride = 256u;  // > 37*4 = 148 (matches wgpu alignment)
  const uint32_t rgbStride = 128u;   // > 37*3 = 111
  const uint64_t rgbaBytes = static_cast<uint64_t>(rgbaStride) * kH;
  const uint64_t rgbBytes = static_cast<uint64_t>(rgbStride) * kH;
  const uint64_t depthBytes = static_cast<uint64_t>(kW) * kH * sizeof(float);
  const uint64_t depthOff = remote::AlignSensorPlaneOffset(rgbaBytes);

  remote::SensorBufferPoolWriter pool;
  ASSERT_TRUE(pool.Create(
      901u, depthOff + depthBytes,
      remote::MakeShmSensorName("ut_item2_simd", 901u, 1u), 1u,
      remote::PreferredSensorBufferKind()));

  auto cam = std::dynamic_pointer_cast<RemoteCamera>(scene->CreateCamera("simd_cam"));
  ASSERT_NE(nullptr, cam);
  cam->SetImageWidth(kW);
  cam->SetImageHeight(kH);
  cam->SetImageFormat(PF_R8G8B8);

  {
    uint32_t slot = 0;
    uint8_t *dst = pool.BeginWrite(slot);
    ASSERT_NE(nullptr, dst);
    std::memset(dst, 0xAA, rgbaBytes);
    for (uint32_t y = 0; y < kH; ++y)
    {
      uint8_t *row = dst + static_cast<size_t>(y) * rgbaStride;
      for (uint32_t x = 0; x < kW; ++x)
      {
        row[x * 4 + 0] = static_cast<uint8_t>((x * 7u + y * 13u) & 0xFFu);
        row[x * 4 + 1] = static_cast<uint8_t>((x * 11u + y * 5u + 17u) & 0xFFu);
        row[x * 4 + 2] = static_cast<uint8_t>((x * 3u + y * 29u + 91u) & 0xFFu);
        row[x * 4 + 3] = static_cast<uint8_t>((x + y) & 0xFFu);
      }
    }
    const uint64_t seq = pool.EndWrite(slot);

    remote::SensorResultItem res;
    res.sensor_id = cam->Id();
    res.width = kW;
    res.height = kH;
    res.rgb_buf = pool.MakeDescriptor(
        slot, seq, 0u, rgbaBytes, kW, kH, rgbaStride,
        static_cast<uint32_t>(PF_R8G8B8A8));
    cam->ApplyBatchResultMutable(res);

    // RGBA8 -> RGB8, BGR8, L8, RGBA8
    Image imgRgb(kW, kH, PF_R8G8B8);
    Image imgBgr(kW, kH, PF_B8G8R8);
    Image imgL8(kW, kH, PF_L8);
    Image imgRgba(kW, kH, PF_R8G8B8A8);
    cam->Copy(imgRgb);
    cam->Copy(imgBgr);
    cam->Copy(imgL8);
    cam->Copy(imgRgba);

    const uint8_t *pRgb = imgRgb.Data<uint8_t>();
    const uint8_t *pBgr = imgBgr.Data<uint8_t>();
    const uint8_t *pL8 = imgL8.Data<uint8_t>();
    const uint8_t *pRgba = imgRgba.Data<uint8_t>();
    for (uint32_t y = 0; y < kH; ++y)
    {
      for (uint32_t x = 0; x < kW; ++x)
      {
        const uint8_t r = static_cast<uint8_t>((x * 7u + y * 13u) & 0xFFu);
        const uint8_t g = static_cast<uint8_t>((x * 11u + y * 5u + 17u) & 0xFFu);
        const uint8_t b = static_cast<uint8_t>((x * 3u + y * 29u + 91u) & 0xFFu);
        const uint8_t a = static_cast<uint8_t>((x + y) & 0xFFu);
        const size_t idx = static_cast<size_t>(y) * kW + x;
        ASSERT_EQ(r, pRgb[idx * 3 + 0]);
        ASSERT_EQ(g, pRgb[idx * 3 + 1]);
        ASSERT_EQ(b, pRgb[idx * 3 + 2]);
        ASSERT_EQ(b, pBgr[idx * 3 + 0]);
        ASSERT_EQ(g, pBgr[idx * 3 + 1]);
        ASSERT_EQ(r, pBgr[idx * 3 + 2]);
        ASSERT_EQ(static_cast<uint8_t>((77u * r + 150u * g + 29u * b) >> 8),
                  pL8[idx]);
        ASSERT_EQ(r, pRgba[idx * 4 + 0]);
        ASSERT_EQ(g, pRgba[idx * 4 + 1]);
        ASSERT_EQ(b, pRgba[idx * 4 + 2]);
        ASSERT_EQ(a, pRgba[idx * 4 + 3]);
      }
    }
  }

  // RGB8 -> RGBA8, BGR8, L8
  {
    uint32_t slot = 0;
    uint8_t *dst = pool.BeginWrite(slot);
    ASSERT_NE(nullptr, dst);
    for (uint32_t y = 0; y < kH; ++y)
    {
      uint8_t *row = dst + static_cast<size_t>(y) * rgbStride;
      for (uint32_t x = 0; x < kW; ++x)
      {
        row[x * 3 + 0] = static_cast<uint8_t>((x * 5u + y * 3u) & 0xFFu);
        row[x * 3 + 1] = static_cast<uint8_t>((x * 9u + y * 7u) & 0xFFu);
        row[x * 3 + 2] = static_cast<uint8_t>((x * 13u + y * 11u) & 0xFFu);
      }
    }
    const uint64_t seq = pool.EndWrite(slot);

    remote::SensorResultItem res;
    res.sensor_id = cam->Id();
    res.width = kW;
    res.height = kH;
    res.rgb_buf = pool.MakeDescriptor(
        slot, seq, 0u, rgbBytes, kW, kH, rgbStride,
        static_cast<uint32_t>(PF_R8G8B8));
    cam->ApplyBatchResultMutable(res);

    Image imgRgba(kW, kH, PF_R8G8B8A8);
    Image imgBgr(kW, kH, PF_B8G8R8);
    Image imgL8(kW, kH, PF_L8);
    cam->Copy(imgRgba);
    cam->Copy(imgBgr);
    cam->Copy(imgL8);

    const uint8_t *pRgba = imgRgba.Data<uint8_t>();
    const uint8_t *pBgr = imgBgr.Data<uint8_t>();
    const uint8_t *pL8 = imgL8.Data<uint8_t>();
    for (uint32_t y = 0; y < kH; ++y)
    {
      for (uint32_t x = 0; x < kW; ++x)
      {
        const uint8_t r = static_cast<uint8_t>((x * 5u + y * 3u) & 0xFFu);
        const uint8_t g = static_cast<uint8_t>((x * 9u + y * 7u) & 0xFFu);
        const uint8_t b = static_cast<uint8_t>((x * 13u + y * 11u) & 0xFFu);
        const size_t idx = static_cast<size_t>(y) * kW + x;
        ASSERT_EQ(r, pRgba[idx * 4 + 0]);
        ASSERT_EQ(g, pRgba[idx * 4 + 1]);
        ASSERT_EQ(b, pRgba[idx * 4 + 2]);
        ASSERT_EQ(255u, pRgba[idx * 4 + 3]);
        ASSERT_EQ(b, pBgr[idx * 3 + 0]);
        ASSERT_EQ(g, pBgr[idx * 3 + 1]);
        ASSERT_EQ(r, pBgr[idx * 3 + 2]);
        ASSERT_EQ(static_cast<uint8_t>((77u * r + 150u * g + 29u * b) >> 8),
                  pL8[idx]);
      }
    }
  }

  // 3. NEON RemoteDepthCamera::SynthesizeRgbPointCloud bit-exactness across
  //    RGBA8 (256B strided), RGB8 (128B strided), and depth-only white,
  //    including finite, 0.0, +Inf, -Inf, and NaN depths!
  auto rgbd = std::dynamic_pointer_cast<RemoteDepthCamera>(
      scene->CreateDepthCamera("simd_rgbd"));
  ASSERT_NE(nullptr, rgbd);
  rgbd->SetImageWidth(kW);
  rgbd->SetImageHeight(kH);
  rgbd->SetHFOV(1.0471975511965976);

  std::vector<float> capturedPc;
  auto pcConn = rgbd->ConnectNewRgbPointCloud(
      [&capturedPc](const float *_pc, unsigned int _w, unsigned int _h,
                    unsigned int _ch, const std::string &)
      {
        capturedPc.assign(_pc, _pc + static_cast<size_t>(_w) * _h * _ch);
      });

  const double fl = static_cast<double>(kW) / (2.0 * std::tan(1.0471975511965976 * 0.5));
  const double cx = 0.5 * static_cast<double>(kW - 1u);
  const double cy = 0.5 * static_cast<double>(kH - 1u);

  auto verifyPointCloud = [&](bool _hasRgb, uint32_t _ch, uint32_t _stride)
  {
    uint32_t slot = 0;
    uint8_t *dst = pool.BeginWrite(slot);
    ASSERT_NE(nullptr, dst);
    if (_hasRgb)
    {
      for (uint32_t y = 0; y < kH; ++y)
      {
        uint8_t *row = dst + static_cast<size_t>(y) * _stride;
        for (uint32_t x = 0; x < kW; ++x)
        {
          row[x * _ch + 0] = static_cast<uint8_t>((x * 9u + y * 5u) & 0xFFu);
          row[x * _ch + 1] = static_cast<uint8_t>((x * 3u + y * 17u) & 0xFFu);
          row[x * _ch + 2] = static_cast<uint8_t>((x * 19u + y * 11u) & 0xFFu);
          if (_ch == 4u)
            row[x * _ch + 3] = 123u;  // alpha must be normalized to 0xFF
        }
      }
    }
    float *dPtr = reinterpret_cast<float *>(dst + depthOff);
    for (uint32_t y = 0; y < kH; ++y)
    {
      for (uint32_t x = 0; x < kW; ++x)
      {
        const size_t idx = static_cast<size_t>(y) * kW + x;
        if (idx % 17u == 0u)
          dPtr[idx] = std::numeric_limits<float>::infinity();
        else if (idx % 17u == 1u)
          dPtr[idx] = -std::numeric_limits<float>::infinity();
        else if (idx % 17u == 2u)
          dPtr[idx] = std::numeric_limits<float>::quiet_NaN();
        else if (idx % 17u == 3u)
          dPtr[idx] = 0.0f;
        else
          dPtr[idx] = 0.5f + 0.02f * static_cast<float>(idx);
      }
    }
    const uint64_t seq = pool.EndWrite(slot);

    remote::SensorResultItem res;
    res.sensor_id = rgbd->Id();
    res.width = kW;
    res.height = kH;
    res.depth_buf = pool.MakeDescriptor(
        slot, seq, depthOff, depthBytes, kW, kH, kW * sizeof(float),
        static_cast<uint32_t>(PF_FLOAT32_R));
    if (_hasRgb)
    {
      res.rgb_buf = pool.MakeDescriptor(
          slot, seq, 0u, static_cast<uint64_t>(_stride) * kH, kW, kH, _stride,
          static_cast<uint32_t>(_ch == 4u ? PF_R8G8B8A8 : PF_R8G8B8));
    }
    rgbd->ApplyBatchResultMutable(res);
    rgbd->PostRender();
    ASSERT_EQ(static_cast<size_t>(kW) * kH * 4u, capturedPc.size());

    for (uint32_t y = 0; y < kH; ++y)
    {
      const float ty = static_cast<float>((static_cast<double>(kH - y - 1u) - cy) / fl);
      for (uint32_t x = 0; x < kW; ++x)
      {
        const float tx = static_cast<float>((cx - static_cast<double>(x)) / fl);
        const size_t idx = static_cast<size_t>(y) * kW + x;
        const float d = dPtr[idx];
        const float px = capturedPc[idx * 4 + 0];
        const float py = capturedPc[idx * 4 + 1];
        const float pz = capturedPc[idx * 4 + 2];
        if (std::isnan(d))
        {
          ASSERT_TRUE(std::isnan(px));
          ASSERT_TRUE(std::isnan(py));
          ASSERT_TRUE(std::isnan(pz));
        }
        else if (!std::isfinite(d))
        {
          ASSERT_EQ(d, px);
          ASSERT_EQ(d, py);
          ASSERT_EQ(d, pz);
        }
        else
        {
          ASSERT_FLOAT_EQ(d, px);
          ASSERT_NEAR(d * tx, py, 1e-5f);
          ASSERT_NEAR(d * ty, pz, 1e-5f);
        }
        uint32_t gotRgba = 0;
        std::memcpy(&gotRgba, &capturedPc[idx * 4 + 3], sizeof(gotRgba));
        const uint8_t r = _hasRgb ? static_cast<uint8_t>((x * 9u + y * 5u) & 0xFFu) : 255u;
        const uint8_t g = _hasRgb ? static_cast<uint8_t>((x * 3u + y * 17u) & 0xFFu) : 255u;
        const uint8_t b = _hasRgb ? static_cast<uint8_t>((x * 19u + y * 11u) & 0xFFu) : 255u;
        const uint32_t expRgba =
            (static_cast<uint32_t>(r) << 24) |
            (static_cast<uint32_t>(g) << 16) |
            (static_cast<uint32_t>(b) << 8) | 0xFFu;
        ASSERT_EQ(expRgba, gotRgba);
      }
    }
  };

  verifyPointCloud(true, 4u, rgbaStride);
  verifyPointCloud(true, 3u, rgbStride);
  verifyPointCloud(false, 0u, 0u);
  pcConn.reset();

  // 4. RemoteGpuRays zero-copy interleaved PF_FLOAT32_RGB + NEON split planes
  auto lidar = std::dynamic_pointer_cast<RemoteGpuRays>(
      scene->CreateGpuRays("simd_lidar"));
  ASSERT_NE(nullptr, lidar);
  lidar->SetRayCount(37);
  lidar->SetVerticalRayCount(3);
  const size_t rayN = 37u * 3u;
  const uint64_t interleavedBytes = rayN * 3u * sizeof(float);

  {
    uint32_t slot = 0;
    uint8_t *dst = pool.BeginWrite(slot);
    ASSERT_NE(nullptr, dst);
    float *f = reinterpret_cast<float *>(dst);
    for (size_t i = 0; i < rayN; ++i)
    {
      f[i * 3 + 0] = 1.25f + 0.1f * static_cast<float>(i);
      f[i * 3 + 1] = 0.5f + 0.01f * static_cast<float>(i);
      f[i * 3 + 2] = 0.0f;
    }
    const uint64_t seq = pool.EndWrite(slot);

    remote::SensorResultItem res;
    res.sensor_id = lidar->Id();
    res.width = 37u;
    res.height = 3u;
    res.depth_buf = pool.MakeDescriptor(
        slot, seq, 0u, interleavedBytes, 37u, 3u, 37u * 3u * sizeof(float),
        static_cast<uint32_t>(PF_FLOAT32_RGB));
    lidar->ApplyBatchResultMutable(res);

    // Zero-copy check: Data() points straight into the pinned external slot!
    ASSERT_NE(nullptr, lidar->Data());
    EXPECT_FLOAT_EQ(1.25f, lidar->Data()[0]);
    EXPECT_FLOAT_EQ(0.5f, lidar->Data()[1]);

    std::vector<float> copied(rayN * 3u, 0.0f);
    lidar->Copy(copied.data());
    EXPECT_FLOAT_EQ(1.25f + 0.1f * 36.0f, copied[36 * 3 + 0]);
    EXPECT_FLOAT_EQ(0.5f + 0.01f * 36.0f, copied[36 * 3 + 1]);

    bool gotCallback = false;
    auto cLidar = lidar->ConnectNewGpuRaysFrame(
        [&](const float *_scan, unsigned int _w, unsigned int _h,
            unsigned int _ch, const std::string &_fmt)
        {
          gotCallback = (_w == 37u && _h == 3u && _ch == 3u &&
                         _fmt == "PF_FLOAT32_RGB" &&
                         std::abs(_scan[0] - 1.25f) < 1e-5f);
        });
    lidar->PostRender();
    EXPECT_TRUE(gotCallback);
    cLidar.reset();
  }

  // Split PF_FLOAT32_R range + intensity (NEON vst3q_f32 + scalar tail)
  {
    const uint64_t planeBytes = rayN * sizeof(float);
    const uint64_t intOff = remote::AlignSensorPlaneOffset(planeBytes);
    uint32_t slot = 0;
    uint8_t *dst = pool.BeginWrite(slot);
    ASSERT_NE(nullptr, dst);
    float *rng = reinterpret_cast<float *>(dst);
    float *inten = reinterpret_cast<float *>(dst + intOff);
    for (size_t i = 0; i < rayN; ++i)
    {
      rng[i] = 4.0f + 0.25f * static_cast<float>(i);
      inten[i] = 0.8f;
    }
    const uint64_t seq = pool.EndWrite(slot);

    remote::SensorResultItem res;
    res.sensor_id = lidar->Id();
    res.width = 37u;
    res.height = 3u;
    res.depth_buf = pool.MakeDescriptor(
        slot, seq, 0u, planeBytes, 37u, 3u, 37u * sizeof(float),
        static_cast<uint32_t>(PF_FLOAT32_R));
    res.intensity_buf = pool.MakeDescriptor(
        slot, seq, intOff, planeBytes, 37u, 3u, 37u * sizeof(float),
        static_cast<uint32_t>(PF_FLOAT32_R));
    lidar->ApplyBatchResultMutable(res);

    ASSERT_NE(nullptr, lidar->Data());
    for (size_t i = 0; i < rayN; ++i)
    {
      ASSERT_FLOAT_EQ(4.0f + 0.25f * static_cast<float>(i), lidar->Data()[i * 3 + 0]);
      ASSERT_FLOAT_EQ(0.8f, lidar->Data()[i * 3 + 1]);
      ASSERT_FLOAT_EQ(0.0f, lidar->Data()[i * 3 + 2]);
    }
  }

  lidar.reset();
  rgbd.reset();
  cam.reset();
  uriVis.reset();
  uriMesh.reset();
  scene.reset();
  pool.Close(true);
  eng->Destroy();
}

/////////////////////////////////////////////////
TEST(RemoteSceneTest, DebugVisualsAndOverlaySerialization)
{
  auto *eng = RemoteRenderEngine::Instance();
  ASSERT_NE(nullptr, eng);
  ASSERT_TRUE(eng->Load({{"offline", "true"}, {"role", "authoritative"}}));
  ASSERT_TRUE(eng->Init());

  auto baseScene = eng->CreateScene("remote_debug_visuals_scene");
  ASSERT_NE(nullptr, baseScene);
  auto scene = std::dynamic_pointer_cast<RemoteScene>(baseScene);
  ASSERT_NE(nullptr, scene);

  // Build link -> box visual (2x1x0.5)
  auto linkVis = scene->CreateVisual("test_link");
  scene->RootVisual()->AddChild(linkVis);

  auto geomVis = scene->CreateVisual("test_link_box");
  auto boxGeom = scene->CreateBox();
  auto boxMat = scene->CreateMaterial("box_mat");
  boxMat->SetDiffuse(0.8, 0.2, 0.2, 1.0);
  boxGeom->SetMaterial(boxMat, false);
  geomVis->AddGeometry(boxGeom);
  geomVis->SetLocalScale(2.0, 1.0, 0.5);
  linkVis->AddChild(geomVis);

  // 1. RemoteCOMVisual: lazy sphere creation, Default/CoM, parent bbox lines,
  //    GZ_VISIBILITY_GUI, SetMaterial, and clean Destroy().
  auto comVis = scene->CreateCOMVisual("test_com");
  ASSERT_NE(nullptr, comVis);
  EXPECT_EQ(nullptr, comVis->SphereVisual());
  comVis->SetMass(-1.0);
  comVis->PreRender();
  EXPECT_EQ(nullptr, comVis->SphereVisual());
  math::Inertiald zeroInertial;
  zeroInertial.SetMassMatrix(math::MassMatrix3d(0.0, {1, 1, 1}, {0, 0, 0}));
  comVis->SetInertial(zeroInertial);
  comVis->PreRender();
  EXPECT_EQ(nullptr, comVis->SphereVisual());

  linkVis->AddChild(comVis);
  math::Inertiald validInertial;
  validInertial.SetMassMatrix(math::MassMatrix3d(2.0, {2.0, 1.5, 1.0}, {0, 0, 0}));
  validInertial.SetPose(math::Pose3d(0.1, 0.0, 0.0, 0.0, 0.0, 0.0));
  comVis->SetInertial(validInertial);
  EXPECT_EQ(nullptr, comVis->SphereVisual());  // not created until PreRender

  // 2. RemoteInertiaVisual: lazy box + 6-point rotated crossLines,
  //    Default/TransPurple + Default/TransGreen, SetMaterial, Destroy().
  auto inertiaVis = scene->CreateInertiaVisual("test_inertia");
  ASSERT_NE(nullptr, inertiaVis);
  EXPECT_EQ(nullptr, inertiaVis->BoxVisual());
  inertiaVis->SetInertial(zeroInertial);
  EXPECT_EQ(nullptr, inertiaVis->BoxVisual());

  linkVis->AddChild(inertiaVis);
  inertiaVis->SetInertial(validInertial);
  ASSERT_NE(nullptr, inertiaVis->BoxVisual());
  EXPECT_FALSE(inertiaVis->BoxVisual()->InheritScale());
  ASSERT_NE(nullptr, inertiaVis->BoxVisual()->Material());
  EXPECT_EQ("Default/TransPurple", inertiaVis->BoxVisual()->Material()->Name());
  ASSERT_NE(nullptr, inertiaVis->Material());
  // SetMaterial on InertiaVisual must NOT overwrite BoxVisual's TransPurple
  auto customLineMat = scene->CreateMaterial("custom_line_mat");
  customLineMat->SetDiffuse(0.0, 1.0, 1.0, 1.0);
  inertiaVis->SetMaterial(customLineMat, false);
  EXPECT_EQ("Default/TransPurple", inertiaVis->BoxVisual()->Material()->Name());
  EXPECT_EQ("custom_line_mat", inertiaVis->Material()->Name());

  // 3. RemoteLightVisual parented to RemotePointLight under linkVis:
  //    flattens across RemoteLight onto linkVis with light's pose, tracks moves.
  auto ptLight = scene->CreatePointLight("link_pt_light");
  ptLight->SetLocalPosition(1.0, 2.0, 3.0);
  linkVis->AddChild(ptLight);

  auto lightVis = scene->CreateLightVisual("link_pt_light_vis");
  lightVis->SetType(LightVisualType::LVT_POINT);
  ptLight->AddChild(lightVis);
  ASSERT_NE(nullptr, lightVis->Material());
  EXPECT_EQ("Default/TransGreen", lightVis->Material()->Name());

  // 4. RemoteJointVisual: lazy arrowVisual created in PreRender inherits
  //    GZ_VISIBILITY_GUI; mirrored link SetMirroredLocalPose records InitialLocalPose.
  auto jointVis = scene->CreateJointVisual("test_joint");
  jointVis->SetType(JointVisualType::JVT_REVOLUTE);
  linkVis->AddChild(jointVis);
  jointVis->SetAxis(math::Vector3d(0.0, 0.0, 1.0), false);

  auto mirroredLink = std::dynamic_pointer_cast<RemoteVisual>(
      scene->CreateVisual("mirrored_link"));
  mirroredLink->SetMirrored(true);
  const math::Pose3d initMirrorPose(1.0, 2.0, 3.0, 0.0, 0.0, GZ_PI * 0.5);
  mirroredLink->SetMirroredLocalPose(initMirrorPose);
  mirroredLink->SetMirroredLocalPose(math::Pose3d(5.0, 6.0, 7.0, 0.0, 0.0, 0.0));
  EXPECT_EQ(initMirrorPose, mirroredLink->InitialLocalPose());

  // 5. SetInheritScale(false) on FrameVisual under scaled geomVis (2,1,0.5) ->
  //    flattens wire parent onto unit-scale linkVis with unscaled localScale!
  auto frameVis = scene->CreateAxisVisual("test_frame");
  frameVis->SetInheritScale(false);
  frameVis->SetLocalScale(0.3, 0.3, 0.3);
  frameVis->SetUserData("gui-only", true);
  auto textGeom = scene->CreateText();
  ASSERT_NE(nullptr, textGeom);
  textGeom->SetTextString("test_link_box");
  textGeom->SetShowOnTop(true);
  textGeom->SetColor(math::Color(1.0f, 1.0f, 0.0f, 1.0f));
  auto textVis = scene->CreateVisual("test_frame_text");
  textVis->AddGeometry(textGeom);
  frameVis->AddChild(textVis);
  geomVis->AddChild(frameVis);

  // 6. Collision-style visual with geom->SetMaterial() + gui-only user data
  auto colVis = scene->CreateVisual("test_collision");
  auto colGeom = scene->CreateBox();
  auto colMat = scene->CreateMaterial("col_orange_mat");
  colMat->SetDiffuse(1.0, 0.5, 0.05, 0.7);
  colMat->SetTransparency(0.3);
  colMat->SetCastShadows(false);
  colMat->SetDepthCheckEnabled(true);
  colGeom->SetMaterial(colMat, false);
  colVis->AddGeometry(colGeom);
  colVis->SetLocalScale(5.0, 5.0, 5.0);
  colVis->SetUserData("gui-only", true);
  linkVis->AddChild(colVis);

  // gui-only collision visual (5x5x5) MUST be excluded from linkVis bounds!
  const auto linkBounds = linkVis->LocalBoundingBox();
  EXPECT_NEAR(-1.0, linkBounds.Min().X(), 1e-5);
  EXPECT_NEAR(1.0, linkBounds.Max().X(), 1e-5);

  // 7. RemoteFrustumVisual setters mark dirty & use Frustum/BlueRay material
  auto frustumVis = scene->CreateFrustumVisual("test_frustum");
  frustumVis->SetNearClipPlane(0.2);
  frustumVis->SetFarClipPlane(4.0);
  frustumVis->SetHFOV(1.2);
  frustumVis->SetAspectRatio(1.5);
  scene->RootVisual()->AddChild(frustumVis);

  // 8. RemoteSensor vs ViewportCamera visibility_mask
  auto sensorCam = std::dynamic_pointer_cast<RemoteCamera>(
      scene->CreateCamera("sensor_rgb_cam"));
  scene->RootVisual()->AddChild(sensorCam);
  auto viewportCam = std::dynamic_pointer_cast<RemoteCamera>(
      scene->CreateCamera("gui_viewport_cam"));
  viewportCam->SetViewportEnabled(true);
  scene->RootVisual()->AddChild(viewportCam);

  // Flush everything in PreRender()
  scene->PreRender();
  const auto b1 = scene->LastFlushedBatch();

  ASSERT_NE(nullptr, comVis->SphereVisual());
  EXPECT_FALSE(comVis->SphereVisual()->InheritScale());
  ASSERT_NE(nullptr, comVis->SphereVisual()->Material());
  EXPECT_EQ("Default/CoM", comVis->SphereVisual()->Material()->Name());
  EXPECT_EQ(GZ_VISIBILITY_GUI, comVis->SphereVisual()->VisibilityFlags());

  ASSERT_NE(nullptr, jointVis->ArrowVisual());
  EXPECT_EQ(GZ_VISIBILITY_GUI, jointVis->ArrowVisual()->VisibilityFlags());
  EXPECT_EQ(GZ_VISIBILITY_GUI, jointVis->ArrowVisual()->Head()->VisibilityFlags());

  // Inspect NodeUpserts
  bool checkedComSphere = false;
  bool checkedLightVis = false;
  bool checkedFrameVis = false;
  bool checkedFrameXArrow = false;
  bool checkedTextVis = false;
  bool checkedColVis = false;
  const uint64_t comSphereId = static_cast<uint64_t>(comVis->SphereVisual()->Id());
  const uint64_t lightVisId = static_cast<uint64_t>(lightVis->Id());
  const uint64_t linkVisId = static_cast<uint64_t>(linkVis->Id());
  const uint64_t frameVisId = static_cast<uint64_t>(frameVis->Id());
  const uint64_t frameXArrowId =
      static_cast<uint64_t>(frameVis->ChildByIndex(0)->Id());
  const uint64_t textVisId = static_cast<uint64_t>(textVis->Id());
  const uint64_t colVisId = static_cast<uint64_t>(colVis->Id());

  for (const auto &nu : b1.nodes)
  {
    if (nu.node_id == comSphereId)
    {
      checkedComSphere = true;
      EXPECT_EQ(GZ_VISIBILITY_GUI, nu.visibility_flags);
      EXPECT_FALSE(nu.cast_shadows);
    }
    else if (nu.node_id == lightVisId)
    {
      checkedLightVis = true;
      // Flattened across RemotePointLight onto linkVis!
      EXPECT_EQ(linkVisId, nu.parent_id);
      EXPECT_NEAR(1.0, nu.local_pose.px, 1e-5);
      EXPECT_NEAR(2.0, nu.local_pose.py, 1e-5);
      EXPECT_NEAR(3.0, nu.local_pose.pz, 1e-5);
      EXPECT_EQ(GZ_VISIBILITY_GUI, nu.visibility_flags);
      EXPECT_FALSE(nu.cast_shadows);
    }
    else if (nu.node_id == frameVisId)
    {
      checkedFrameVis = true;
      // Flattened across scaled geomVis (2,1,0.5) onto unit-scale linkVis,
      // with unit raw scale (not double-scaled by BaseAxisVisual::LocalScale!).
      EXPECT_EQ(linkVisId, nu.parent_id);
      EXPECT_NEAR(1.0, nu.local_scale.x, 1e-5);
      EXPECT_NEAR(1.0, nu.local_scale.y, 1e-5);
      EXPECT_NEAR(1.0, nu.local_scale.z, 1e-5);
      EXPECT_EQ(GZ_VISIBILITY_GUI, nu.visibility_flags);
      EXPECT_FALSE(nu.cast_shadows);
    }
    else if (nu.node_id == frameXArrowId)
    {
      checkedFrameXArrow = true;
      EXPECT_EQ(frameVisId, nu.parent_id);
      EXPECT_NEAR(0.3, nu.local_scale.x, 1e-5);
      EXPECT_NEAR(0.3, nu.local_scale.y, 1e-5);
      EXPECT_NEAR(0.3, nu.local_scale.z, 1e-5);
      EXPECT_EQ(GZ_VISIBILITY_GUI, nu.visibility_flags);
    }
    else if (nu.node_id == textVisId)
    {
      checkedTextVis = true;
      EXPECT_EQ(remote::GeometryKind::Text, nu.geom_kind);
      EXPECT_EQ("test_link_box", nu.text_value);
      EXPECT_FALSE(nu.depth_check_enabled);  // SetShowOnTop(true)
      EXPECT_FALSE(nu.cast_shadows);
      EXPECT_EQ(GZ_VISIBILITY_GUI, nu.visibility_flags);
      bool hasTextColor = false;
      for (const auto &kv : nu.properties)
      {
        if (kv.key == "text_color")
          hasTextColor = true;
      }
      EXPECT_TRUE(hasTextColor);
    }
    else if (nu.node_id == colVisId)
    {
      checkedColVis = true;
      // Inherited from colGeom->Material() + gui-only user data!
      EXPECT_EQ(static_cast<uint64_t>(colMat->Id()), nu.material_id);
      EXPECT_NEAR(0.3f, nu.transparency, 1e-4f);
      EXPECT_FALSE(nu.cast_shadows);
      EXPECT_EQ(GZ_VISIBILITY_GUI, nu.visibility_flags);
    }
  }
  EXPECT_TRUE(checkedComSphere);
  EXPECT_TRUE(checkedLightVis);
  EXPECT_TRUE(checkedFrameVis);
  EXPECT_TRUE(checkedFrameXArrow);
  EXPECT_TRUE(checkedTextVis);
  EXPECT_TRUE(checkedColVis);

  // Inspect DynamicGeometryUpserts for COM, Inertia, Light, Frustum
  bool checkedComLines = false;
  bool checkedInertiaLines = false;
  bool checkedLightLines = false;
  bool checkedFrustumLines = false;
  for (const auto &dg : b1.dynamic_geoms)
  {
    if (dg.parent_visual_id == static_cast<uint64_t>(comVis->Id()))
    {
      checkedComLines = true;
      EXPECT_NE(0u, dg.material_id);
      EXPECT_EQ(18u, dg.positions.size());  // 6 points * 3 floats
      // X crosshair spans linkVis [-1..1] box!
      bool foundNegOneX = false;
      bool foundPosOneX = false;
      for (size_t i = 0; i + 2 < dg.positions.size(); i += 3)
      {
        if (std::abs(dg.positions[i] - (-1.0f)) < 1e-3f) foundNegOneX = true;
        if (std::abs(dg.positions[i] - 1.0f) < 1e-3f) foundPosOneX = true;
      }
      EXPECT_TRUE(foundNegOneX);
      EXPECT_TRUE(foundPosOneX);
    }
    else if (dg.parent_visual_id == static_cast<uint64_t>(inertiaVis->Id()))
    {
      checkedInertiaLines = true;
      EXPECT_EQ(static_cast<uint64_t>(customLineMat->Id()), dg.material_id);
      EXPECT_EQ(18u, dg.positions.size());
    }
    else if (dg.parent_visual_id == lightVisId)
    {
      checkedLightLines = true;
      EXPECT_NE(0u, dg.material_id);
      EXPECT_GT(dg.positions.size(), 0u);
    }
    else if (dg.parent_visual_id == static_cast<uint64_t>(frustumVis->Id()))
    {
      checkedFrustumLines = true;
      EXPECT_NE(0u, dg.material_id);
      EXPECT_EQ(72u, dg.positions.size());  // 12 edges * 2 pts * 3 floats
    }
  }
  EXPECT_TRUE(checkedComLines);
  EXPECT_TRUE(checkedInertiaLines);
  EXPECT_TRUE(checkedLightLines);
  EXPECT_TRUE(checkedFrustumLines);

  // Verify sensor visibility_mask strips GZ_VISIBILITY_GUI while viewport keeps it
  bool checkedSensorMask = false;
  bool checkedViewportMask = false;
  for (const auto &su : b1.sensors)
  {
    if (su.name == "sensor_rgb_cam")
    {
      checkedSensorMask = true;
      EXPECT_EQ(0u, su.visibility_mask & GZ_VISIBILITY_GUI);
    }
    else if (su.name == "gui_viewport_cam")
    {
      checkedViewportMask = true;
      EXPECT_NE(0u, su.visibility_mask & GZ_VISIBILITY_GUI);
    }
  }
  EXPECT_TRUE(checkedSensorMask);
  EXPECT_TRUE(checkedViewportMask);

  // Moving ptLight MUST update flattened lightVis transform!
  ptLight->SetLocalPosition(4.0, 5.0, 6.0);
  // Updating frustum clip plane MUST re-emit frustum dynamic geometry!
  frustumVis->SetFarClipPlane(8.0);
  // SetWireframe on linkVis MUST cascade to geomVis while skipping gui-only colVis/comVis!
  linkVis->SetWireframe(true);
  scene->PreRender();
  const auto b2 = scene->LastFlushedBatch();
  bool lightVisMoved = false;
  for (const auto &tu : b2.transforms)
  {
    if (tu.node_id == lightVisId)
    {
      lightVisMoved = true;
      EXPECT_NEAR(4.0, tu.local_pose.px, 1e-5);
      EXPECT_NEAR(5.0, tu.local_pose.py, 1e-5);
      EXPECT_NEAR(6.0, tu.local_pose.pz, 1e-5);
    }
  }
  EXPECT_TRUE(lightVisMoved);
  EXPECT_TRUE(geomVis->Wireframe());
  EXPECT_FALSE(colVis->Wireframe());
  EXPECT_FALSE(comVis->Wireframe());
  bool frustumUpdated = false;
  for (const auto &dg : b2.dynamic_geoms)
  {
    if (dg.parent_visual_id == static_cast<uint64_t>(frustumVis->Id()))
    {
      for (size_t i = 0; i < dg.positions.size(); i += 3)
      {
        if (std::abs(dg.positions[i] - 8.0f) < 1e-3f)
          frustumUpdated = true;
      }
    }
  }
  EXPECT_TRUE(frustumUpdated);

  // Destroying COM, Inertia, Light visuals MUST emit destroy_nodes for child
  // sphere/box visuals AND destroy_dynamic_geoms for crossLines/lines!
  const uint64_t inertiaBoxId = static_cast<uint64_t>(inertiaVis->BoxVisual()->Id());
  comVis->Destroy();
  inertiaVis->Destroy();
  lightVis->Destroy();
  scene->PreRender();
  const auto b3 = scene->LastFlushedBatch();
  bool destroyedComSphere = false;
  bool destroyedInertiaBox = false;
  for (uint64_t id : b3.destroy_nodes)
  {
    if (id == comSphereId) destroyedComSphere = true;
    if (id == inertiaBoxId) destroyedInertiaBox = true;
  }
  EXPECT_TRUE(destroyedComSphere);
  EXPECT_TRUE(destroyedInertiaBox);
  EXPECT_GE(b3.destroy_dynamic_geoms.size(), 3u);

  eng->Destroy();
}
