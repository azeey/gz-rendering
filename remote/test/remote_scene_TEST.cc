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

#include <gz/common/Image.hh>
#include <gz/common/Mesh.hh>
#include <gz/common/SubMesh.hh>
#include <gz/math/Inertial.hh>
#include <gz/math/MassMatrix3.hh>

#include "gz/rendering/ArrowVisual.hh"
#include "gz/rendering/AxisVisual.hh"
#include "gz/rendering/BoundingBox.hh"
#include "gz/rendering/BoundingBoxCamera.hh"
#include "gz/rendering/CameraLens.hh"
#include "gz/rendering/COMVisual.hh"
#include "gz/rendering/DistortionPass.hh"
#include "gz/rendering/FrustumVisual.hh"
#include "gz/rendering/GaussianNoisePass.hh"
#include "gz/rendering/GraphicsAPI.hh"
#include "gz/rendering/Grid.hh"
#include "gz/rendering/GizmoVisual.hh"
#include "gz/rendering/Image.hh"
#include "gz/rendering/InertiaVisual.hh"
#include "gz/rendering/JointVisual.hh"
#include "gz/rendering/LensFlarePass.hh"
#include "gz/rendering/LightVisual.hh"
#include "gz/rendering/Material.hh"
#include "gz/rendering/Mesh.hh"
#include "gz/rendering/MeshDescriptor.hh"
#include "gz/rendering/PixelBuffer.hh"
#include "gz/rendering/PixelFormat.hh"
#include "gz/rendering/RayQuery.hh"
#include "gz/rendering/RenderPassSystem.hh"
#include "gz/rendering/Text.hh"
#include "gz/rendering/Utils.hh"
#include "gz/rendering/WideAngleCamera.hh"
#include "gz/rendering/WireBox.hh"
#include "gz/rendering/remote/RemoteLight.hh"
#include "gz/rendering/remote/RemoteMaterial.hh"
#include "gz/rendering/remote/RemoteRayQuery.hh"
#include "gz/rendering/remote/RemoteRenderEngine.hh"
#include "gz/rendering/remote/RemoteRenderPass.hh"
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
      bool hasExposure = false;
      bool hasTonemap = false;
      for (const auto &kv : su.properties)
      {
        if (kv.key == remote::props::kExposureEv) hasExposure = true;
        if (kv.key == remote::props::kTonemapper) hasTonemap = true;
      }
      EXPECT_TRUE(hasExposure);
      EXPECT_TRUE(hasTonemap);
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

/////////////////////////////////////////////////
TEST(RemoteSceneTest, Phase2RenderPassIsolationAndEffects)
{
  auto *eng = RemoteRenderEngine::Instance();
  ASSERT_NE(nullptr, eng);
  ASSERT_TRUE(eng->Load({{"offline", "true"}, {"role", "authoritative"}}));
  ASSERT_TRUE(eng->Init());

  // 1. Per-instance RenderPassSystem isolation
  RenderPassSystemPtr rps = eng->RenderPassSystem();
  ASSERT_NE(nullptr, rps);
  auto distPass = std::dynamic_pointer_cast<DistortionPass>(
      rps->Create<DistortionPass>());
  auto noisePass = std::dynamic_pointer_cast<GaussianNoisePass>(
      rps->Create<GaussianNoisePass>());
  auto flarePass = std::dynamic_pointer_cast<LensFlarePass>(
      rps->Create<LensFlarePass>());
  ASSERT_NE(nullptr, distPass);
  ASSERT_NE(nullptr, noisePass);
  ASSERT_NE(nullptr, flarePass);
  EXPECT_NE(nullptr, std::dynamic_pointer_cast<RemoteDistortionPass>(distPass));
  EXPECT_NE(nullptr, std::dynamic_pointer_cast<RemoteGaussianNoisePass>(noisePass));
  EXPECT_NE(nullptr, std::dynamic_pointer_cast<RemoteLensFlarePass>(flarePass));

  // A separate RenderPassSystem without local registrations must not return
  // Remote*Pass instances (preserving Ogre2/Ogre engine isolation).
  RenderPassSystem isolatedRps;
  auto isolatedDist = isolatedRps.Create<DistortionPass>();
  EXPECT_EQ(nullptr, std::dynamic_pointer_cast<RemoteDistortionPass>(isolatedDist));

  auto baseScene = eng->CreateScene("phase2_rp_scene");
  auto scene = std::dynamic_pointer_cast<RemoteScene>(baseScene);
  ASSERT_NE(nullptr, scene);

  // 2. RemoteDistortionPass warps pixels and is idempotent across multiple Copy()
  auto cam = std::dynamic_pointer_cast<RemoteCamera>(scene->CreateCamera("dist_cam"));
  ASSERT_NE(nullptr, cam);
  cam->SetImageWidth(32u);
  cam->SetImageHeight(32u);
  cam->SetImageFormat(PF_R8G8B8);
  cam->SetHFOV(math::Angle(1.2));
  distPass->SetK1(-0.35);
  distPass->SetK2(0.05);
  distPass->SetCenter(math::Vector2d(0.5, 0.5));
  distPass->SetEnabled(true);
  cam->AddRenderPass(distPass);

  remote::SensorResultItem rgbRes;
  rgbRes.width = 32u;
  rgbRes.height = 32u;
  rgbRes.pixel_format = static_cast<uint32_t>(PF_R8G8B8);
  rgbRes.output_mask = remote::kSensorOutRgb;
  rgbRes.rgb_data.resize(32u * 32u * 3u);
  for (uint32_t y = 0; y < 32u; ++y)
  {
    for (uint32_t x = 0; x < 32u; ++x)
    {
      const size_t idx = (y * 32u + x) * 3u;
      const uint8_t v = (((x / 4u) + (y / 4u)) & 1u) ? 240u : 20u;
      rgbRes.rgb_data[idx + 0] = v;
      rgbRes.rgb_data[idx + 1] = static_cast<uint8_t>(x * 8u);
      rgbRes.rgb_data[idx + 2] = static_cast<uint8_t>(y * 8u);
    }
  }
  cam->ApplyBatchResult(rgbRes);
  cam->PostRender();

  Image warped1 = cam->CreateImage();
  Image warped2 = cam->CreateImage();
  cam->Copy(warped1);
  cam->Copy(warped2);
  EXPECT_EQ(0, std::memcmp(warped1.Data(), warped2.Data(), warped1.MemorySize()));
  EXPECT_NE(0, std::memcmp(warped1.Data(), rgbRes.rgb_data.data(), warped1.MemorySize()));

  // 3. RemoteGaussianNoisePass perturbs color, depth (preserving +/-inf), & thermal
  cam->RemoveAllRenderPasses();
  noisePass->SetMean(0.0);
  noisePass->SetStdDev(0.15);
  noisePass->SetEnabled(true);
  cam->AddRenderPass(noisePass);

  remote::SensorResultItem flatRgb = rgbRes;
  std::fill(flatRgb.rgb_data.begin(), flatRgb.rgb_data.end(), uint8_t{128u});
  cam->ApplyBatchResult(flatRgb);
  cam->PostRender();
  Image noisedRgb = cam->CreateImage();
  cam->Copy(noisedRgb);
  int rgbDiffCount = 0;
  const auto *nr = noisedRgb.Data<unsigned char>();
  for (size_t i = 0; i < noisedRgb.MemorySize(); ++i)
  {
    if (nr[i] != 128u)
      ++rgbDiffCount;
  }
  EXPECT_GT(rgbDiffCount, 100);

  auto depthCam = std::dynamic_pointer_cast<RemoteDepthCamera>(
      scene->CreateDepthCamera("noise_depth_cam"));
  ASSERT_NE(nullptr, depthCam);
  depthCam->SetImageWidth(16u);
  depthCam->SetImageHeight(16u);
  auto depthNoise = std::dynamic_pointer_cast<GaussianNoisePass>(
      rps->Create<GaussianNoisePass>());
  depthNoise->SetMean(0.0);
  depthNoise->SetStdDev(0.05);
  depthNoise->SetEnabled(true);
  depthCam->AddRenderPass(depthNoise);

  remote::SensorResultItem depthRes;
  depthRes.width = 16u;
  depthRes.height = 16u;
  depthRes.output_mask = remote::kSensorOutDepth;
  depthRes.depth_data.assign(16u * 16u, 5.0f);
  depthRes.depth_data[0] = math::INF_F;
  depthRes.depth_data[1] = -math::INF_F;

  std::vector<float> gotDepth;
  auto depthConn = depthCam->ConnectNewDepthFrame(
      [&](const float *_d, unsigned int _w, unsigned int _h, unsigned int,
          const std::string &)
      {
        gotDepth.assign(_d, _d + static_cast<size_t>(_w) * _h);
      });
  depthCam->ApplyBatchResult(depthRes);
  depthCam->PostRender();
  ASSERT_EQ(256u, gotDepth.size());
  EXPECT_TRUE(std::isinf(gotDepth[0]) && gotDepth[0] > 0.0f);
  EXPECT_TRUE(std::isinf(gotDepth[1]) && gotDepth[1] < 0.0f);
  int depthDiffs = 0;
  for (size_t i = 2; i < gotDepth.size(); ++i)
  {
    if (std::abs(gotDepth[i] - 5.0f) > 1e-6f)
      ++depthDiffs;
  }
  EXPECT_GT(depthDiffs, 50);

  auto thermalCam = std::dynamic_pointer_cast<RemoteThermalCamera>(
      scene->CreateThermalCamera("noise_thermal_cam"));
  ASSERT_NE(nullptr, thermalCam);
  thermalCam->SetImageWidth(16u);
  thermalCam->SetImageHeight(16u);
  thermalCam->SetImageFormat(PF_L16);
  auto thermalNoise = std::dynamic_pointer_cast<GaussianNoisePass>(
      rps->Create<GaussianNoisePass>());
  thermalNoise->SetMean(0.0);
  thermalNoise->SetStdDev(0.1);
  thermalNoise->SetEnabled(true);
  thermalCam->AddRenderPass(thermalNoise);

  remote::SensorResultItem thRes;
  thRes.width = 16u;
  thRes.height = 16u;
  thRes.output_mask = remote::kSensorOutThermal;
  thRes.thermal_data.assign(256u, uint16_t{30000u});

  std::vector<uint16_t> gotThermal;
  auto thConn = thermalCam->ConnectNewThermalFrame(
      [&](const uint16_t *_d, unsigned int _w, unsigned int _h, unsigned int,
          const std::string &)
      {
        gotThermal.assign(_d, _d + static_cast<size_t>(_w) * _h);
      });
  thermalCam->ApplyBatchResult(thRes);
  thermalCam->PostRender();
  ASSERT_EQ(256u, gotThermal.size());
  int thDiffs = 0;
  for (uint16_t v : gotThermal)
  {
    if (v != 30000u)
      ++thDiffs;
  }
  EXPECT_GT(thDiffs, 50);

  // 4. RemoteLensFlarePass brightens dark image when directional light is in front
  auto sun = scene->CreateDirectionalLight("flare_sun");
  sun->SetDirection(-1.0, 0.0, 0.0);  // light shines from +X toward -X
  scene->RootVisual()->AddChild(sun);

  auto flareCam = std::dynamic_pointer_cast<RemoteCamera>(
      scene->CreateCamera("flare_cam"));
  flareCam->SetImageWidth(32u);
  flareCam->SetImageHeight(32u);
  flareCam->SetImageFormat(PF_R8G8B8);
  flareCam->SetLocalPosition(0.0, 0.0, 0.0);
  flareCam->SetLocalRotation(0.0, 0.0, 0.0);  // looking toward +X (into sun)
  scene->RootVisual()->AddChild(flareCam);

  flarePass->Init(scene);
  flarePass->SetLight(sun);
  flarePass->SetScale(2.0);
  flarePass->SetColor(math::Vector3d(1.0, 0.9, 0.7));
  flarePass->SetOcclusionSteps(0u);  // offline mode: no ray-pick backend
  flarePass->SetEnabled(true);
  flareCam->AddRenderPass(flarePass);

  flareCam->PreRender();
  remote::SensorResultItem blackRes;
  blackRes.width = 32u;
  blackRes.height = 32u;
  blackRes.pixel_format = static_cast<uint32_t>(PF_R8G8B8);
  blackRes.output_mask = remote::kSensorOutRgb;
  blackRes.rgb_data.assign(32u * 32u * 3u, 0u);
  flareCam->ApplyBatchResult(blackRes);
  flareCam->PostRender();

  Image flareImg = flareCam->CreateImage();
  flareCam->Copy(flareImg);
  uint64_t brightSum = 0u;
  const auto *fp = flareImg.Data<unsigned char>();
  for (size_t i = 0; i < flareImg.MemorySize(); ++i)
    brightSum += fp[i];
  EXPECT_GT(brightSum, 1000u);

  // When light is behind the camera (+X direction => source at -X), no flare
  sun->SetDirection(1.0, 0.0, 0.0);
  flareCam->PreRender();
  flareCam->ApplyBatchResult(blackRes);
  flareCam->PostRender();
  flareCam->Copy(flareImg);
  uint64_t behindSum = 0u;
  for (size_t i = 0; i < flareImg.MemorySize(); ++i)
    behindSum += fp[i];
  EXPECT_EQ(0u, behindSum);

  eng->Destroy();
}

/////////////////////////////////////////////////
TEST(RemoteSceneTest, Phase2CameraFormatsCustomProjectionAndSaveFrame)
{
  auto *eng = RemoteRenderEngine::Instance();
  ASSERT_NE(nullptr, eng);
  ASSERT_TRUE(eng->Load({{"offline", "true"}, {"role", "authoritative"}}));
  ASSERT_TRUE(eng->Init());

  auto baseScene = eng->CreateScene("phase2_cam_fmt_scene");
  auto scene = std::dynamic_pointer_cast<RemoteScene>(baseScene);
  ASSERT_NE(nullptr, scene);
  scene->SetBackgroundColor(math::Color(0.25f, 0.5f, 0.75f, 1.0f));

  auto cam = std::dynamic_pointer_cast<RemoteCamera>(scene->CreateCamera("fmt_cam"));
  ASSERT_NE(nullptr, cam);
  cam->SetImageWidth(4u);
  cam->SetImageHeight(4u);
  cam->SetAntiAliasing(4u);
  cam->SetAspectRatio(1.5);
  scene->RootVisual()->AddChild(cam);

  // Custom projection matrix round-trip + wire serialization
  const math::Matrix4d defaultProj = cam->ProjectionMatrix();
  math::Matrix4d customProj(
      1.8, 0.0, 0.15, 0.0,
      0.0, 2.4, -0.05, 0.0,
      0.0, 0.0, -1.002, -0.2002,
      0.0, 0.0, -1.0, 0.0);
  cam->SetProjectionMatrix(customProj);
  EXPECT_EQ(customProj, cam->ProjectionMatrix());

  const auto suCustom = cam->ToSensorUpsert();
  bool foundAa = false, foundAspect = false, foundBg = false, foundProj = false;
  for (const auto &kv : suCustom.properties)
  {
    if (kv.key == remote::props::kAntiAliasing)
    {
      foundAa = true;
      EXPECT_EQ(4, kv.int_val);
    }
    else if (kv.key == remote::props::kAspectRatio)
    {
      foundAspect = true;
      EXPECT_NEAR(1.5, kv.double_val, 1e-6);
    }
    else if (kv.key == remote::props::kBackgroundColor)
    {
      foundBg = true;
      EXPECT_NEAR(0.25f, kv.vec_val[0], 1e-5f);
      EXPECT_NEAR(0.5f, kv.vec_val[1], 1e-5f);
      EXPECT_NEAR(0.75f, kv.vec_val[2], 1e-5f);
    }
    else if (kv.key == remote::props::kProjectionMatrix)
    {
      foundProj = true;
      ASSERT_EQ(64u, kv.bytes_val.size());
      float m[16];
      std::memcpy(m, kv.bytes_val.data(), 64u);
      EXPECT_NEAR(1.8f, m[0], 1e-5f);
      EXPECT_NEAR(0.15f, m[2], 1e-5f);
      EXPECT_NEAR(2.4f, m[5], 1e-5f);
      EXPECT_NEAR(-0.05f, m[6], 1e-5f);
      EXPECT_NEAR(-1.0f, m[14], 1e-5f);
    }
  }
  EXPECT_TRUE(foundAa);
  EXPECT_TRUE(foundAspect);
  EXPECT_TRUE(foundBg);
  EXPECT_TRUE(foundProj);

  // SetProjectionType resets custom projection matrix
  cam->SetProjectionType(CameraProjectionType::CPT_PERSPECTIVE);
  EXPECT_NE(customProj, cam->ProjectionMatrix());
  EXPECT_EQ(defaultProj, cam->ProjectionMatrix());

  // Pixel formats: PF_L16, PF_FLOAT32_R, PF_BAYER_{RGGB8,BGGR8,GBRG8,GRBG8}
  remote::SensorResultItem rgbRes;
  rgbRes.width = 4u;
  rgbRes.height = 4u;
  rgbRes.pixel_format = static_cast<uint32_t>(PF_R8G8B8);
  rgbRes.output_mask = remote::kSensorOutRgb;
  rgbRes.rgb_data.resize(4u * 4u * 3u);
  for (size_t i = 0; i < 16u; ++i)
  {
    rgbRes.rgb_data[i * 3 + 0] = static_cast<uint8_t>(10u + i * 5u);  // R
    rgbRes.rgb_data[i * 3 + 1] = static_cast<uint8_t>(80u + i * 4u);  // G
    rgbRes.rgb_data[i * 3 + 2] = static_cast<uint8_t>(160u + i * 3u); // B
  }
  cam->ApplyBatchResult(rgbRes);
  cam->PostRender();

  // Reference RGB image for convertRGBToBayer verification
  Image refRgb(4u, 4u, PF_R8G8B8);
  cam->Copy(refRgb);

  // PF_L16
  Image imgL16(4u, 4u, PF_L16);
  cam->Copy(imgL16);
  const auto *l16 = imgL16.Data<uint16_t>();
  const uint32_t expectedLum0 = (77u * 10u + 150u * 80u + 29u * 160u) >> 8;
  EXPECT_EQ(static_cast<uint16_t>(expectedLum0 * 257u), l16[0]);

  // PF_FLOAT32_R
  Image imgF32(4u, 4u, PF_FLOAT32_R);
  cam->Copy(imgF32);
  const auto *f32 = imgF32.Data<float>();
  const float expectedF0 = (0.299f * 10.f + 0.587f * 80.f + 0.114f * 160.f) / 255.0f;
  EXPECT_NEAR(expectedF0, f32[0], 1e-4f);

  // All 4 Bayer formats via Copy() and CopyTo()
  for (PixelFormat bfmt : {PF_BAYER_RGGB8, PF_BAYER_BGGR8,
                           PF_BAYER_GBRG8, PF_BAYER_GRBG8})
  {
    Image expectedBayer = convertRGBToBayer(refRgb, bfmt);
    Image gotBayer(4u, 4u, bfmt);
    cam->Copy(gotBayer);
    EXPECT_EQ(0, std::memcmp(
        expectedBayer.Data(), gotBayer.Data(), gotBayer.MemorySize()));

    std::vector<unsigned char> buf(16u, 0u);
    PixelBuffer pb(4u, 4u, bfmt, buf.data(), buf.size());
    EXPECT_TRUE(cam->CopyTo(pb));
    EXPECT_EQ(0, std::memcmp(expectedBayer.Data(), buf.data(), 16u));
  }

  // SaveFrame writes a valid PNG file
  const std::string pngPath = "/tmp/gz_remote_save_frame_unit_test.png";
  EXPECT_TRUE(cam->SaveFrame(pngPath));
  common::Image loaded;
  EXPECT_EQ(0, loaded.Load(pngPath));
  EXPECT_EQ(4u, loaded.Width());
  EXPECT_EQ(4u, loaded.Height());
  std::remove(pngPath.c_str());

  eng->Destroy();
}

/////////////////////////////////////////////////
TEST(RemoteSceneTest, Phase2DepthThermalSegmentationAndGpuRaysParity)
{
  auto *eng = RemoteRenderEngine::Instance();
  ASSERT_NE(nullptr, eng);
  ASSERT_TRUE(eng->Load({{"offline", "true"}, {"role", "authoritative"}}));
  ASSERT_TRUE(eng->Init());

  auto baseScene = eng->CreateScene("phase2_sensors_scene");
  auto scene = std::dynamic_pointer_cast<RemoteScene>(baseScene);
  ASSERT_NE(nullptr, scene);

  // 1. Visual metadata: temperature URI + minTemp/maxTemp, int temperature,
  //    laser_retro clamped [0, 2000], and nested top_level_node_id
  auto modelVis = std::dynamic_pointer_cast<RemoteVisual>(
      scene->CreateVisual("robot_model"));
  auto linkVis = std::dynamic_pointer_cast<RemoteVisual>(
      scene->CreateVisual("robot_link"));
  auto leafVis = std::dynamic_pointer_cast<RemoteVisual>(
      scene->CreateVisual("robot_leaf_geom"));
  scene->RootVisual()->AddChild(modelVis);
  modelVis->AddChild(linkVis);
  linkVis->AddChild(leafVis);

  leafVis->SetUserData("temperature", std::string("file:///thermal_map.png"));
  leafVis->SetUserData("minTemp", 280.0f);
  leafVis->SetUserData("maxTemp", 340.0);
  leafVis->SetUserData("laser_retro", 2500.0);  // should clamp to 2000.0
  leafVis->SetUserData("label", 17);

  const auto leafUpsert = leafVis->ToNodeUpsert();
  EXPECT_EQ(17u, leafUpsert.label);
  EXPECT_FALSE(leafUpsert.has_temperature);  // URI map, not uniform scalar
  bool hasMapUri = false, hasMinT = false, hasMaxT = false;
  bool hasRetro = false, hasTopId = false;
  for (const auto &kv : leafUpsert.properties)
  {
    if (kv.key == remote::props::kTemperatureMapUri)
    {
      hasMapUri = true;
      EXPECT_EQ("file:///thermal_map.png", kv.str_val);
    }
    else if (kv.key == remote::props::kTemperatureMin)
    {
      hasMinT = true;
      EXPECT_FLOAT_EQ(280.0f, kv.vec_val[0]);
    }
    else if (kv.key == remote::props::kTemperatureMax)
    {
      hasMaxT = true;
      EXPECT_FLOAT_EQ(340.0f, kv.vec_val[0]);
    }
    else if (kv.key == remote::props::kLaserRetro)
    {
      hasRetro = true;
      EXPECT_FLOAT_EQ(2000.0f, kv.vec_val[0]);
    }
    else if (kv.key == remote::props::kTopLevelNodeId)
    {
      hasTopId = true;
      EXPECT_EQ(static_cast<int64_t>(modelVis->Id()), kv.int_val);
    }
  }
  EXPECT_TRUE(hasMapUri);
  EXPECT_TRUE(hasMinT);
  EXPECT_TRUE(hasMaxT);
  EXPECT_TRUE(hasRetro);
  EXPECT_TRUE(hasTopId);

  // Integer scalar temperature
  linkVis->SetUserData("temperature", 315);
  const auto linkUpsert = linkVis->ToNodeUpsert();
  EXPECT_TRUE(linkUpsert.has_temperature);
  EXPECT_FLOAT_EQ(315.0f, linkUpsert.temperature);

  // 2. RemoteThermalCamera: dirty setters, wire props, and PF_L8 external widen
  auto thCam = std::dynamic_pointer_cast<RemoteThermalCamera>(
      scene->CreateThermalCamera("th_cam"));
  thCam->SetImageWidth(4u);
  thCam->SetImageHeight(2u);
  thCam->SetImageFormat(PF_L8);
  thCam->SetAmbientTemperature(295.0f);
  thCam->SetAmbientTemperatureRange(4.0f);
  thCam->SetMinTemperature(250.0f);
  thCam->SetMaxTemperature(400.0f);
  thCam->SetLinearResolution(0.05f);
  thCam->SetHeatSourceTemperatureRange(6.5f);
  scene->RootVisual()->AddChild(thCam);

  const auto thSu = thCam->ToSensorUpsert();
  EXPECT_FLOAT_EQ(295.0f, thSu.ambient_temp);
  EXPECT_FLOAT_EQ(250.0f, thSu.thermal_min_temp);
  EXPECT_FLOAT_EQ(400.0f, thSu.thermal_max_temp);
  EXPECT_FLOAT_EQ(0.05f, thSu.thermal_resolution);
  bool foundAmbRange = false, foundHeatRange = false;
  for (const auto &kv : thSu.properties)
  {
    if (kv.key == remote::props::kThermalAmbientRange)
    {
      foundAmbRange = true;
      EXPECT_FLOAT_EQ(4.0f, kv.vec_val[0]);
    }
    else if (kv.key == remote::props::kThermalHeatSourceRange)
    {
      foundHeatRange = true;
      EXPECT_FLOAT_EQ(6.5f, kv.vec_val[0]);
    }
  }
  EXPECT_TRUE(foundAmbRange);
  EXPECT_TRUE(foundHeatRange);

  // Inline PF_L8 clamps values to [0..255]
  remote::SensorResultItem thRes;
  thRes.width = 4u;
  thRes.height = 2u;
  thRes.thermal_data = {10u, 200u, 300u, 0u, 50u, 100u, 255u, 400u};
  std::vector<uint16_t> gotTh;
  auto thConn = thCam->ConnectNewThermalFrame(
      [&](const uint16_t *_d, unsigned int _w, unsigned int _h, unsigned int,
          const std::string &_fmt)
      {
        EXPECT_EQ("L8", _fmt);
        gotTh.assign(_d, _d + static_cast<size_t>(_w) * _h);
      });
  thCam->ApplyBatchResult(thRes);
  thCam->PostRender();
  ASSERT_EQ(8u, gotTh.size());
  EXPECT_EQ(10u, gotTh[0]);
  EXPECT_EQ(200u, gotTh[1]);
  EXPECT_EQ(255u, gotTh[2]);
  EXPECT_EQ(255u, gotTh[7]);

  // Regression (#463): External PF_L8 Thermal plane carrying 2-byte uint16_t
  // pixels (Filament/Bevy convention: stride = w*2, byte_length = w*h*2) must
  // use zero-copy uint16_t path without zebra-zero widening, while a genuine
  // 1-byte/px PF_L8 external plane (stride = w, byte_length = w*h) widens.
  {
    remote::SensorBufferPoolWriter poolWriter16;
    ASSERT_TRUE(poolWriter16.Create(
        9101u, 4u * 2u * sizeof(uint16_t),
        remote::MakeShmSensorName("ut_th_l8_u16", 9101u, 1u), 1u,
        remote::PreferredSensorBufferKind()));
    uint32_t slotIdx16 = 0u;
    uint8_t *slot16 = poolWriter16.BeginWrite(slotIdx16);
    ASSERT_NE(nullptr, slot16);
    const uint16_t expectedU16[8] = {94u, 98u, 102u, 110u, 120u, 130u, 140u, 145u};
    std::memcpy(slot16, expectedU16, sizeof(expectedU16));
    const uint64_t seq16 = poolWriter16.EndWrite(slotIdx16);

    remote::SensorResultItem extU16Res;
    extU16Res.width = 4u;
    extU16Res.height = 2u;
    extU16Res.output_mask = remote::kSensorOutThermal;
    extU16Res.thermal_buf = poolWriter16.MakeDescriptor(
        slotIdx16, seq16, 0u, sizeof(expectedU16), 4u, 2u,
        4u * sizeof(uint16_t), static_cast<uint32_t>(PF_L8));
    gotTh.clear();
    thCam->ApplyBatchResult(extU16Res);
    thCam->PostRender();
    ASSERT_EQ(8u, gotTh.size());
    for (size_t i = 0; i < 8u; ++i)
      EXPECT_EQ(expectedU16[i], gotTh[i]);

    remote::SensorBufferPoolWriter poolWriter8;
    ASSERT_TRUE(poolWriter8.Create(
        9102u, 8u,
        remote::MakeShmSensorName("ut_th_l8_u8", 9102u, 1u), 1u,
        remote::PreferredSensorBufferKind()));
    uint32_t slotIdx8 = 0u;
    uint8_t *slot8 = poolWriter8.BeginWrite(slotIdx8);
    ASSERT_NE(nullptr, slot8);
    const uint8_t expectedU8[8] = {94u, 98u, 102u, 110u, 120u, 130u, 140u, 145u};
    std::memcpy(slot8, expectedU8, sizeof(expectedU8));
    const uint64_t seq8 = poolWriter8.EndWrite(slotIdx8);

    remote::SensorResultItem extU8Res;
    extU8Res.width = 4u;
    extU8Res.height = 2u;
    extU8Res.output_mask = remote::kSensorOutThermal;
    extU8Res.thermal_buf = poolWriter8.MakeDescriptor(
        slotIdx8, seq8, 0u, sizeof(expectedU8), 4u, 2u,
        4u, static_cast<uint32_t>(PF_L8));
    gotTh.clear();
    thCam->ApplyBatchResult(extU8Res);
    thCam->PostRender();
    ASSERT_EQ(8u, gotTh.size());
    for (size_t i = 0; i < 8u; ++i)
      EXPECT_EQ(static_cast<uint16_t>(expectedU8[i]), gotTh[i]);

    thCam->ReleaseExternalBuffers();
    poolWriter16.Close(true);
    poolWriter8.Close(true);
  }

  // 3. RemoteSegmentationCamera: dirty setters, BackgroundLabel->Color,
  //    SegmentationData(), and deterministic LabelMapFromColoredBuffer()
  auto segCam = std::dynamic_pointer_cast<RemoteSegmentationCamera>(
      scene->CreateSegmentationCamera("seg_cam"));
  segCam->SetImageWidth(3u);
  segCam->SetImageHeight(1u);
  segCam->SetSegmentationType(SegmentationType::ST_PANOPTIC);
  segCam->EnableColoredMap(true);
  segCam->SetBackgroundLabel(5);
  EXPECT_NEAR(5.0f / 255.0f, segCam->BackgroundColor().R(), 1e-4f);
  scene->RootVisual()->AddChild(segCam);

  const auto segSu = segCam->ToSensorUpsert();
  EXPECT_EQ(static_cast<uint8_t>(SegmentationType::ST_PANOPTIC),
            segSu.segmentation_type);
  bool foundBgLbl = false, foundBgCol = false, foundColored = false;
  for (const auto &kv : segSu.properties)
  {
    if (kv.key == remote::props::kSegBackgroundLabel)
    {
      foundBgLbl = true;
      EXPECT_EQ(5, kv.int_val);
    }
    else if (kv.key == remote::props::kSegBackgroundColor)
    {
      foundBgCol = true;
      EXPECT_NEAR(5.0f / 255.0f, kv.vec_val[0], 1e-4f);
    }
    else if (kv.key == remote::props::kSegColoredMap)
    {
      foundColored = true;
      EXPECT_TRUE(kv.bool_val);
    }
  }
  EXPECT_TRUE(foundBgLbl);
  EXPECT_TRUE(foundBgCol);
  EXPECT_TRUE(foundColored);

  // Panoptic result: px0=background(inst=0), px1=(label=7, inst=3),
  // px2=(label=12, inst=260 = 1*256 + 4)
  remote::SensorResultItem panRes;
  panRes.width = 3u;
  panRes.height = 1u;
  panRes.rgb_data = {5, 5, 5, 255, 0, 0, 0, 255, 0};
  panRes.semantic_id_data = {
      (5u << 16) | 0u,
      (7u << 16) | 3u,
      (12u << 16) | 260u,
  };
  segCam->ApplyBatchResultMutable(panRes);
  ASSERT_NE(nullptr, segCam->SegmentationData());
  EXPECT_EQ(255u, segCam->SegmentationData()[3]);

  std::vector<uint8_t> labelMap(9u, 0u);
  segCam->LabelMapFromColoredBuffer(labelMap.data());
  // px0 background -> [5, 5, 5]
  EXPECT_EQ(5u, labelMap[0]);
  EXPECT_EQ(5u, labelMap[1]);
  EXPECT_EQ(5u, labelMap[2]);
  // px1 -> [inst_lo=3, inst_hi=0, label=7]
  EXPECT_EQ(3u, labelMap[3]);
  EXPECT_EQ(0u, labelMap[4]);
  EXPECT_EQ(7u, labelMap[5]);
  // px2 -> [inst_lo=4, inst_hi=1, label=12]
  EXPECT_EQ(4u, labelMap[6]);
  EXPECT_EQ(1u, labelMap[7]);
  EXPECT_EQ(12u, labelMap[8]);

  // Semantic mode LabelMapFromColoredBuffer -> [label, label, label]
  segCam->SetSegmentationType(SegmentationType::ST_SEMANTIC);
  remote::SensorResultItem semRes;
  semRes.width = 3u;
  semRes.height = 1u;
  semRes.rgb_data = {5, 5, 5, 200, 10, 10, 10, 200, 10};
  semRes.semantic_id_data = {5u, 9u, 21u};
  segCam->ApplyBatchResult(semRes);
  segCam->LabelMapFromColoredBuffer(labelMap.data());
  EXPECT_EQ(9u, labelMap[3]);
  EXPECT_EQ(9u, labelMap[4]);
  EXPECT_EQ(9u, labelMap[5]);
  EXPECT_EQ(21u, labelMap[6]);
  EXPECT_EQ(21u, labelMap[7]);
  EXPECT_EQ(21u, labelMap[8]);

  // 4. RemoteDepthCamera custom projection shifts synthesized point cloud
  auto dCam = std::dynamic_pointer_cast<RemoteDepthCamera>(
      scene->CreateDepthCamera("custom_proj_depth"));
  dCam->SetImageWidth(4u);
  dCam->SetImageHeight(4u);
  std::vector<float> pcDefault, pcShifted;
  auto pcConn = dCam->ConnectNewRgbPointCloud(
      [&](const float *_d, unsigned int _w, unsigned int _h, unsigned int _c,
          const std::string &)
      {
        pcShifted.assign(_d, _d + static_cast<size_t>(_w) * _h * _c);
      });
  remote::SensorResultItem dRes;
  dRes.width = 4u;
  dRes.height = 4u;
  dRes.depth_data.assign(16u, 2.0f);
  dRes.rgb_data.assign(16u * 3u, 100u);
  dCam->ApplyBatchResult(dRes);
  dCam->PostRender();
  pcDefault = pcShifted;

  // Shift principal point P(0,2) = 0.5 -> Y coordinates shift significantly
  math::Matrix4d shiftedProj = dCam->ProjectionMatrix();
  shiftedProj(0, 2) = 0.5;
  dCam->SetProjectionMatrix(shiftedProj);
  dCam->ApplyBatchResult(dRes);
  dCam->PostRender();
  ASSERT_EQ(pcDefault.size(), pcShifted.size());
  EXPECT_GT(std::abs(pcShifted[1] - pcDefault[1]), 0.2f);

  // 5. RemoteGpuRays: dynamic clamp bounds + resolution setters mark dirty
  auto rays = std::dynamic_pointer_cast<RemoteGpuRays>(
      scene->CreateGpuRays("clamp_lidar"));
  rays->SetRayCount(4);
  rays->SetVerticalRayCount(1);
  rays->SetClamp(true);
  rays->SetNearClipPlane(0.5);
  rays->SetFarClipPlane(10.0);
  EXPECT_FLOAT_EQ(0.5f, rays->dataMinVal);
  EXPECT_FLOAT_EQ(10.0f, rays->dataMaxVal);

  scene->PreRender();
  const uint64_t flushBeforeRes = scene->FlushCount();
  rays->SetHorizontalResolution(2.0);
  rays->SetVerticalResolution(1.0);
  scene->PreRender();
  EXPECT_GT(scene->FlushCount(), flushBeforeRes);

  remote::SensorResultItem rayRes;
  rayRes.width = 4u;
  rayRes.height = 1u;
  rayRes.depth_data = {0.1f, 3.0f, 15.0f, math::INF_F};
  rays->ApplyBatchResult(rayRes);
  const float *rayData = rays->Data();
  ASSERT_NE(nullptr, rayData);
  EXPECT_FLOAT_EQ(0.5f, rayData[0]);
  EXPECT_FLOAT_EQ(3.0f, rayData[3]);
  EXPECT_FLOAT_EQ(10.0f, rayData[6]);
  EXPECT_FLOAT_EQ(10.0f, rayData[9]);

  eng->Destroy();
}

/////////////////////////////////////////////////
TEST(RemoteSceneTest, Phase2BoundingBoxAndWideAngleParity)
{
  auto *eng = RemoteRenderEngine::Instance();
  ASSERT_NE(nullptr, eng);
  ASSERT_TRUE(eng->Load({{"offline", "true"}, {"role", "authoritative"}}));
  ASSERT_TRUE(eng->Init());

  auto baseScene = eng->CreateScene("phase2_bbox_wide_scene");
  auto scene = std::dynamic_pointer_cast<RemoteScene>(baseScene);
  ASSERT_NE(nullptr, scene);

  // 1. RemoteBoundingBoxCamera: BoundingBoxKind mapping, batch result,
  //    event delivery, and 2D/3D DrawBoundingBox()
  auto bboxCam = std::dynamic_pointer_cast<RemoteBoundingBoxCamera>(
      scene->CreateBoundingBoxCamera("bbox_cam"));
  ASSERT_NE(nullptr, bboxCam);
  bboxCam->SetImageWidth(64u);
  bboxCam->SetImageHeight(64u);
  bboxCam->SetHFOV(math::Angle(1.0472));
  scene->RootVisual()->AddChild(bboxCam);

  auto findBboxTypeProp = [](const remote::SensorUpsert &_su) -> int64_t
  {
    for (const auto &kv : _su.properties)
    {
      if (kv.key == remote::props::kBboxType)
        return kv.int_val;
    }
    return -1;
  };
  bboxCam->SetBoundingBoxType(BoundingBoxType::BBT_VISIBLEBOX2D);
  EXPECT_EQ(static_cast<int64_t>(remote::BoundingBoxKind::Visible2D),
            findBboxTypeProp(bboxCam->ToSensorUpsert()));
  bboxCam->SetBoundingBoxType(BoundingBoxType::BBT_FULLBOX2D);
  EXPECT_EQ(static_cast<int64_t>(remote::BoundingBoxKind::Full2D),
            findBboxTypeProp(bboxCam->ToSensorUpsert()));
  bboxCam->SetBoundingBoxType(BoundingBoxType::BBT_BOX3D);
  const auto bboxSu = bboxCam->ToSensorUpsert();
  EXPECT_EQ(remote::SensorKind::BoundingBoxCamera, bboxSu.kind);
  EXPECT_EQ(remote::kSensorOutBoundingBoxes, bboxSu.output_mask);
  EXPECT_EQ(static_cast<int64_t>(remote::BoundingBoxKind::Box3D),
            findBboxTypeProp(bboxSu));

  std::vector<BoundingBox> receivedBoxes;
  auto bboxConn = bboxCam->ConnectNewBoundingBoxes(
      [&](const std::vector<BoundingBox> &_boxes)
      {
        receivedBoxes = _boxes;
      });

  remote::SensorResultItem boxRes;
  boxRes.width = 64u;
  boxRes.height = 64u;
  boxRes.output_mask = remote::kSensorOutBoundingBoxes;
  remote::BoundingBoxResult b3;
  b3.label = 42u;
  b3.center[0] = 0.0f;
  b3.center[1] = 0.0f;
  b3.center[2] = -4.0f;  // 4m in front of camera in GL view space
  b3.size[0] = 1.0f;
  b3.size[1] = 1.0f;
  b3.size[2] = 1.0f;
  b3.orientation[0] = 0.0f;
  b3.orientation[1] = 0.0f;
  b3.orientation[2] = 0.0f;
  b3.orientation[3] = 1.0f;
  boxRes.bounding_boxes.push_back(b3);

  bboxCam->ApplyBatchResult(boxRes);
  bboxCam->PostRender();
  ASSERT_EQ(1u, receivedBoxes.size());
  ASSERT_EQ(1u, bboxCam->BoundingBoxData().size());
  EXPECT_EQ(42u, receivedBoxes[0].Label());
  EXPECT_DOUBLE_EQ(-4.0, receivedBoxes[0].Center().Z());
  EXPECT_EQ(math::Quaterniond::Identity, receivedBoxes[0].Orientation());

  // 3D DrawBoundingBox draws green cube edges into RGB buffer
  std::vector<unsigned char> canvas(64u * 64u * 3u, 0u);
  bboxCam->DrawBoundingBox(canvas.data(), math::Color::Green, receivedBoxes[0]);
  int greenPixels3D = 0;
  for (size_t i = 0; i < 64u * 64u; ++i)
  {
    if (canvas[i * 3 + 1] > 200u)
      ++greenPixels3D;
  }
  EXPECT_GT(greenPixels3D, 20);

  // 2D DrawBoundingBox draws red rectangle border
  bboxCam->SetBoundingBoxType(BoundingBoxType::BBT_VISIBLEBOX2D);
  BoundingBox box2d;
  box2d.SetLabel(1u);
  box2d.SetCenter(math::Vector3d(32.0, 32.0, 0.0));
  box2d.SetSize(math::Vector3d(20.0, 10.0, 0.0));
  std::fill(canvas.begin(), canvas.end(), 0u);
  bboxCam->DrawBoundingBox(canvas.data(), math::Color::Red, box2d);
  // Top-left corner (22, 27) should be red; center (32, 32) remains black
  EXPECT_EQ(255u, canvas[(27u * 64u + 22u) * 3u + 0u]);
  EXPECT_EQ(0u, canvas[(32u * 64u + 32u) * 3u + 0u]);

  // 2. RemoteWideAngleCamera: lens properties, Project3d(), PF_L8/PF_L16,
  //    and RemoteRayQuery::SetFromCamera(wideCam, faceIdx, coord)
  auto wideCam = std::dynamic_pointer_cast<RemoteWideAngleCamera>(
      scene->CreateWideAngleCamera("wide_cam"));
  ASSERT_NE(nullptr, wideCam);
  wideCam->SetImageWidth(320u);
  wideCam->SetImageHeight(240u);
  wideCam->SetHFOV(math::Angle(2.6));
  wideCam->SetEnvTextureSize(256u);

  CameraLens lens;
  lens.SetCustomMappingFunction(1.05, 4.0, AFT_TAN, 1.0, 0.0);
  lens.SetType(MFT_CUSTOM);
  lens.SetCutOffAngle(GZ_PI);
  lens.SetScaleToHFOV(true);
  wideCam->SetLens(lens);
  scene->RootVisual()->AddChild(wideCam);

  const auto wSu = wideCam->ToSensorUpsert();
  EXPECT_EQ(remote::SensorKind::WideAngleCamera, wSu.kind);
  std::set<std::string> lensKeys;
  for (const auto &kv : wSu.properties)
  {
    if (kv.key.rfind("lens_", 0) == 0)
      lensKeys.insert(kv.key);
  }
  EXPECT_EQ(9u, lensKeys.size());
  EXPECT_TRUE(lensKeys.count(remote::props::kLensType));
  EXPECT_TRUE(lensKeys.count(remote::props::kLensEnvTextureSize));

  // Project3d verification matching integration/wide_angle_camera.cc
  const math::Vector3d centerPt = wideCam->Project3d(math::Vector3d(2.0, 0.0, 0.0));
  EXPECT_NEAR(160.0, centerPt.X(), 1e-3);
  EXPECT_NEAR(120.0, centerPt.Y(), 1e-3);
  EXPECT_NEAR(0.0, centerPt.Z(), 1e-5);

  const math::Vector3d topLeftPt = wideCam->Project3d(math::Vector3d(1.0, 0.5, 0.5));
  EXPECT_LT(topLeftPt.X(), 160.0);
  EXPECT_LT(topLeftPt.Y(), 120.0);
  EXPECT_GT(topLeftPt.Z(), 0.0);
  EXPECT_LT(topLeftPt.Z(), 1.0);

  const math::Vector3d botRightPt = wideCam->Project3d(math::Vector3d(1.0, -0.5, -0.5));
  EXPECT_GT(botRightPt.X(), 160.0);
  EXPECT_GT(botRightPt.Y(), 120.0);
  EXPECT_GT(botRightPt.Z(), 0.0);
  EXPECT_LT(botRightPt.Z(), 1.0);

  // PF_L16 output from RGB8 batch result delivers 2 bytes/px without truncation
  wideCam->SetImageWidth(4u);
  wideCam->SetImageHeight(4u);
  wideCam->SetImageFormat(PF_L16);
  std::vector<uint16_t> wideL16;
  auto wideConn = wideCam->ConnectNewWideAngleFrame(
      [&](const unsigned char *_d, unsigned int _w, unsigned int _h,
          unsigned int _ch, const std::string &_fmt)
      {
        EXPECT_EQ(1u, _ch);
        EXPECT_EQ("L16", _fmt);
        const auto *p16 = reinterpret_cast<const uint16_t *>(_d);
        wideL16.assign(p16, p16 + static_cast<size_t>(_w) * _h);
      });
  remote::SensorResultItem wideRgb;
  wideRgb.width = 4u;
  wideRgb.height = 4u;
  wideRgb.pixel_format = static_cast<uint32_t>(PF_R8G8B8);
  wideRgb.rgb_data.assign(4u * 4u * 3u, 128u);
  wideCam->ApplyBatchResult(wideRgb);
  wideCam->PostRender();
  ASSERT_EQ(16u, wideL16.size());
  EXPECT_GT(wideL16[0], 30000u);

  // RemoteRayQuery::SetFromCamera(wideCam, faceIdx, (0, 0)) for all 6 faces
  auto rq = scene->CreateRayQuery();
  ASSERT_NE(nullptr, rq);
  const math::Vector3d expectedDirs[6] = {
      { 0.0, -1.0,  0.0},  // face 0: +X_gl (right)
      { 0.0,  1.0,  0.0},  // face 1: -X_gl (left)
      { 0.0,  0.0,  1.0},  // face 2: +Y_gl (up)
      { 0.0,  0.0, -1.0},  // face 3: -Y_gl (down)
      { 1.0,  0.0,  0.0},  // face 4: -Z_gl (forward)
      {-1.0,  0.0,  0.0},  // face 5: +Z_gl (back)
  };
  for (uint32_t face = 0u; face < 6u; ++face)
  {
    rq->SetFromCamera(wideCam, face, math::Vector2d(0.0, 0.0));
    EXPECT_NEAR(expectedDirs[face].X(), rq->Direction().X(), 1e-5);
    EXPECT_NEAR(expectedDirs[face].Y(), rq->Direction().Y(), 1e-5);
    EXPECT_NEAR(expectedDirs[face].Z(), rq->Direction().Z(), 1e-5);
  }

  eng->Destroy();
}
