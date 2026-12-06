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

#include <memory>
#include <set>
#include <string>

#include <gz/common/Mesh.hh>
#include <gz/common/SubMesh.hh>

#include "gz/rendering/ArrowVisual.hh"
#include "gz/rendering/GraphicsAPI.hh"
#include "gz/rendering/Grid.hh"
#include "gz/rendering/GizmoVisual.hh"
#include "gz/rendering/Material.hh"
#include "gz/rendering/Mesh.hh"
#include "gz/rendering/MeshDescriptor.hh"
#include "gz/rendering/WireBox.hh"
#include "gz/rendering/remote/RemoteLight.hh"
#include "gz/rendering/remote/RemoteMaterial.hh"
#include "gz/rendering/remote/RemoteRenderEngine.hh"
#include "gz/rendering/remote/RemoteScene.hh"
#include "gz/rendering/remote/RemoteSensor.hh"
#include "gz/rendering/remote/RemoteViewportInterface.hh"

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
