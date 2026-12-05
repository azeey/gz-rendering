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
#include <string>

#include "gz/rendering/GraphicsAPI.hh"
#include "gz/rendering/Grid.hh"
#include "gz/rendering/GizmoVisual.hh"
#include "gz/rendering/Material.hh"
#include "gz/rendering/WireBox.hh"
#include "gz/rendering/remote/RemoteRenderEngine.hh"
#include "gz/rendering/remote/RemoteScene.hh"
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

  eng->Destroy();
}
