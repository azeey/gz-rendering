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

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include "gz/rendering/Camera.hh"
#include "gz/rendering/DepthCamera.hh"
#include "gz/rendering/GpuRays.hh"
#include "gz/rendering/GraphicsAPI.hh"
#include "gz/rendering/RayQuery.hh"
#include "gz/rendering/RenderEngine.hh"
#include "gz/rendering/RenderingIface.hh"
#include "gz/rendering/Scene.hh"
#include "gz/rendering/SegmentationCamera.hh"
#include "gz/rendering/ThermalCamera.hh"
#include "gz/rendering/WireBox.hh"
#include "gz/rendering/remote/RemoteProtocol.hh"
#include "gz/rendering/remote/RemoteTransport.hh"
#include "gz/rendering/remote/RemoteViewportInterface.hh"
#include "gz/rendering/remote/SensorBufferRing.hh"
#include "gz/rendering/remote/ShmViewportRing.hh"

using namespace gz;
using namespace rendering;

/////////////////////////////////////////////////
TEST(RemoteEnginePluginTest, LoadPluginAndLoopbackRpcEndToEnd)
{
  const std::string session = "ut_plugin_e2e";
  const std::string endpoint = "tcp/127.0.0.1:27451";

  // Start an in-process mock Wire Protocol v2 server over Zenoh
  remote::RemoteTransport server;
  ASSERT_TRUE(server.Open(endpoint, /*_listenMode=*/true));

  std::atomic<int> deltaCount{0};
  std::atomic<int> overlaySceneConfigCount{0};
  std::atomic<int> lastRayPickExplicit{-1};
  std::atomic<uint64_t> lastRayPickCamId{0};
  remote::ShmViewportWriter vpWriter;
  const std::string shmName = remote::MakeShmViewportName(session, 1, 1);

  ASSERT_TRUE(server.DeclareQueryable(
      remote::topics::HandshakeQuery(session),
      [](const uint8_t *_data, size_t _len, std::vector<uint8_t> &_rep)
      {
        remote::HandshakeRequest req;
        if (!remote::Decode(_data, _len, req))
          return false;
        remote::HandshakeReply rep;
        rep.accepted = 1;
        rep.authoritative_present = 1;
        rep.client_id = 7;
        rep.world_epoch = 2;
        rep.capabilities_mask = remote::kCapRayTracing;
        rep.supported_transports = remote::kTransportShm;
        rep.backend_name = "mock-v2-server";
        _rep = remote::Encode(rep);
        return true;
      }));

  ASSERT_TRUE(server.DeclareSubscriber(
      remote::topics::SceneDeltaPub(session),
      [&deltaCount, &overlaySceneConfigCount](
          const uint8_t *_data, size_t _len, bool)
      {
        remote::SceneDeltaBatch b;
        if (remote::Decode(_data, _len, b))
        {
          deltaCount.fetch_add(1, std::memory_order_release);
          if (b.has_scene_config)
            overlaySceneConfigCount.fetch_add(1, std::memory_order_release);
        }
      }));

  ASSERT_TRUE(server.DeclareQueryable(
      remote::topics::SceneMetaQuery(session),
      [](const uint8_t *_data, size_t _len, std::vector<uint8_t> &_rep)
      {
        remote::SceneMetaRequest req;
        if (!remote::Decode(_data, _len, req))
          return false;
        remote::SceneMetaReply rep;
        rep.world_epoch = 2;
        rep.latest_seq = 1;
        rep.authoritative_present = 1;
        remote::SceneMetaEntry e;
        e.entity_id = 1001;
        e.visual_id = 5001;
        e.name = "world_box";
        e.world_pose.px = 2.0;
        e.aabb_min = {1.5, -0.5, -0.5};
        e.aabb_max = {2.5, 0.5, 0.5};
        rep.entries.push_back(e);
        remote::SceneMetaEntry e2 = e;
        e2.entity_id = 1002;
        e2.visual_id = 5002;
        e2.world_pose.px = 4.0;
        rep.entries.push_back(e2);
        remote::SceneMetaEntry eLight;
        eLight.entity_id = 2001;
        eLight.visual_id = 6001;
        eLight.name = "sun";
        eLight.is_visual = false;
        eLight.is_light = true;
        rep.entries.push_back(eLight);
        _rep = remote::Encode(rep);
        return true;
      }));

  ASSERT_TRUE(server.DeclareQueryable(
      remote::topics::RayPickQuery(session),
      [&lastRayPickExplicit, &lastRayPickCamId](
          const uint8_t *_data, size_t _len, std::vector<uint8_t> &_rep)
      {
        remote::RayPickRequest req;
        if (!remote::Decode(_data, _len, req))
          return false;
        lastRayPickExplicit.store(
            req.use_explicit_ray ? 1 : 0, std::memory_order_release);
        lastRayPickCamId.store(req.camera_id, std::memory_order_release);
        remote::RayPickReply rep;
        rep.hit = 1;
        rep.entity_id = 1001;
        rep.visual_id = 5001;
        rep.hit_pos[0] = 1.5;
        rep.hit_normal[0] = -1.0;
        rep.distance = 1.5;
        rep.visual_name = "world_box";
        _rep = remote::Encode(rep);
        return true;
      }));

  ASSERT_TRUE(server.DeclareQueryable(
      remote::topics::SensorBatchQuery(session),
      [](const uint8_t *_data, size_t _len, std::vector<uint8_t> &_rep)
      {
        remote::SensorBatchTrigger trig;
        if (!remote::Decode(_data, _len, trig))
          return false;
        remote::SensorBatchResult res;
        res.world_epoch = trig.world_epoch;
        res.batch_seq = trig.batch_seq;
        res.sim_time = trig.sim_time;
        for (const auto &it : trig.items)
        {
          remote::SensorResultItem r;
          r.sensor_id = it.sensor_id;
          r.width = it.width > 0 ? it.width : 4;
          r.height = it.height > 0 ? it.height : 2;
          r.output_mask = it.output_mask;
          if (it.output_mask & remote::kSensorOutRgb)
          {
            r.pixel_format = static_cast<uint32_t>(PF_R8G8B8);
            r.rgb_data.assign(static_cast<size_t>(r.width) * r.height * 3u, 77u);
          }
          if (it.output_mask & remote::kSensorOutDepth)
          {
            r.depth_data.assign(static_cast<size_t>(r.width) * r.height, 2.5f);
          }
          if (it.output_mask & remote::kSensorOutIntensity)
          {
            r.intensity_data.assign(static_cast<size_t>(r.width) * r.height, 0.9f);
          }
          res.results.push_back(std::move(r));
        }
        _rep = remote::Encode(res);
        return true;
      }));

  ASSERT_TRUE(server.DeclareQueryable(
      remote::topics::ViewportConfigQuery(session),
      [&vpWriter, &shmName](
          const uint8_t *_data, size_t _len, std::vector<uint8_t> &_rep)
      {
        remote::ViewportConfig cfg;
        if (!remote::Decode(_data, _len, cfg))
          return false;
        vpWriter.Create(
            shmName, cfg.width, cfg.height,
            remote::ShmPixelFormat::RGBA8_SRGB, 1u);
        std::vector<uint8_t> rgb(cfg.width * cfg.height * 3u, 99u);
        vpWriter.WriteFrameRgb8ToRgba8(
            rgb.data(), cfg.width, cfg.height, 1u, 1.0f, 60.0f);

        remote::ViewportConfigReply rep;
        rep.ok = 1;
        rep.camera_id = cfg.camera_id;
        rep.generation = 1u;
        rep.width = cfg.width;
        rep.height = cfg.height;
        rep.pixel_format =
            static_cast<uint32_t>(remote::ShmPixelFormat::RGBA8_SRGB);
        rep.active_transport = remote::kTransportShm;
        rep.shm_name = shmName;
        _rep = remote::Encode(rep);
        return true;
      }));

  // Mock RendererSettingsQueryable maintaining live server-side settings state
  remote::RendererSettings mockSettings;
  mockSettings.quality_tier = static_cast<uint8_t>(remote::QualityTier::High);
  mockSettings.supported_features =
      remote::kFeatureIbl | remote::kFeatureSsao | remote::kFeatureBloom |
      remote::kFeatureAgx | remote::kFeatureShadows | remote::kFeatureMsaa |
      remote::kFeatureGi | remote::kFeatureExposure |
      remote::kFeatureIblIntensity | remote::kFeatureQualityTiers;
  mockSettings.enabled_features =
      remote::kFeatureIbl | remote::kFeatureSsao | remote::kFeatureBloom |
      remote::kFeatureAgx | remote::kFeatureShadows;
  mockSettings.exposure_ev = 0.0f;
  mockSettings.ibl_intensity = 1.0f;
  mockSettings.backend_name = "mock-v2-server";
  const remote::RendererSettings defaultMockSettings = mockSettings;

  ASSERT_TRUE(server.DeclareQueryable(
      remote::topics::RendererSettingsQuery(session),
      [&mockSettings, defaultMockSettings](
          const uint8_t *_data, size_t _len, std::vector<uint8_t> &_rep)
      {
        remote::RendererSettingsRequest req;
        if (!remote::Decode(_data, _len, req))
          return false;
        if (req.op == static_cast<uint8_t>(remote::RendererSettingsOp::SetTier))
        {
          mockSettings.quality_tier = req.quality_tier;
          if (req.quality_tier ==
              static_cast<uint8_t>(remote::QualityTier::Low))
          {
            mockSettings.enabled_features = remote::kFeatureAgx;
          }
          else if (req.quality_tier ==
                   static_cast<uint8_t>(remote::QualityTier::Ultra))
          {
            mockSettings.enabled_features =
                remote::kFeatureIbl | remote::kFeatureSsao |
                remote::kFeatureBloom | remote::kFeatureAgx |
                remote::kFeatureShadows | remote::kFeatureGi;
          }
        }
        else if (req.op ==
                 static_cast<uint8_t>(remote::RendererSettingsOp::SetFeatures))
        {
          mockSettings.enabled_features =
              (mockSettings.enabled_features & ~req.feature_mask) |
              (req.feature_values & req.feature_mask);
          if (req.has_exposure_ev)
            mockSettings.exposure_ev = req.exposure_ev;
          if (req.has_ibl_intensity)
            mockSettings.ibl_intensity = req.ibl_intensity;
        }
        else if (req.op == static_cast<uint8_t>(
                               remote::RendererSettingsOp::ResetDefaults))
        {
          mockSettings = defaultMockSettings;
        }
        remote::RendererSettingsReply rep;
        rep.ok = 1;
        rep.current = mockSettings;
        _rep = remote::Encode(rep);
        return true;
      }));

  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  // Load "remote" engine dynamically via gz::rendering::engine()
  // Omit "role" so default "auto" resolves to overlay_client when
  // authoritative_present == 1.
  std::map<std::string, std::string> params = {
      {"endpoint", endpoint},
      {"session", session},
      {"connect_timeout_ms", "2000"}};
  RenderEngine *eng = rendering::engine("remote", params);
  ASSERT_NE(nullptr, eng);
  EXPECT_EQ("remote", eng->Name());
  EXPECT_EQ(GraphicsAPI::REMOTE, eng->GraphicsAPI());

  auto scene = eng->CreateScene("e2e_scene");
  ASSERT_NE(nullptr, scene);
  EXPECT_EQ(1u, eng->SceneCount());
  EXPECT_EQ(scene, rendering::sceneFromFirstRenderEngine());

  auto sceneIface =
      std::dynamic_pointer_cast<remote::RemoteSceneInterface>(scene);
  ASSERT_NE(nullptr, sceneIface);
  EXPECT_TRUE(sceneIface->IsRemoteConnected());
  EXPECT_TRUE(sceneIface->AuthoritativePresent());
  EXPECT_TRUE(sceneIface->IsOverlayClient());
  EXPECT_EQ("gui/7", sceneIface->NamespacePrefix());

  // 1. Sync SceneMeta mirror (including duplicate-name disambiguation & light)
  std::vector<remote::RemoteEntityMeta> metas;
  ASSERT_TRUE(sceneIface->SyncSceneMeta(metas));
  ASSERT_EQ(3u, metas.size());
  EXPECT_EQ(1001u, metas[0].entity_id);
  EXPECT_EQ(1002u, metas[1].entity_id);
  EXPECT_TRUE(metas[2].is_light);
  EXPECT_EQ(2u, scene->VisualCount());
  auto mirroredVis = scene->VisualByName("world_box");
  ASSERT_NE(nullptr, mirroredVis);
  EXPECT_EQ(1001u, std::get<uint64_t>(mirroredVis->UserData("gazebo-entity")));
  auto mirroredVis2 = scene->VisualByName("world_box_5002");
  ASSERT_NE(nullptr, mirroredVis2);
  EXPECT_EQ(1002u, std::get<uint64_t>(mirroredVis2->UserData("gazebo-entity")));

  // 2. Viewport camera + SHM ring
  auto vpCam = scene->CreateCamera("gui_cam");
  vpCam->SetImageWidth(16);
  vpCam->SetImageHeight(8);
  scene->RootVisual()->AddChild(vpCam);
  auto vpIface =
      std::dynamic_pointer_cast<remote::RemoteViewportInterface>(vpCam);
  ASSERT_NE(nullptr, vpIface);
  vpIface->SetViewportEnabled(true);
  ASSERT_TRUE(vpIface->RequestResize(16, 8));
  EXPECT_EQ(1u, vpIface->ShmGeneration());

  remote::ShmFrameView fv;
  ASSERT_TRUE(vpIface->AcquireViewportFrame(fv, 0));
  EXPECT_EQ(16u, fv.width);
  EXPECT_EQ(8u, fv.height);
  EXPECT_EQ(99u, fv.data[0]);
  EXPECT_EQ(255u, fv.data[3]);
  vpIface->ReleaseViewportFrame();

  // 2b. Zero-RPC GetViewportStats() reads SHM header + mirrored scene counts
  remote::RemoteViewportStats vpStats;
  ASSERT_TRUE(sceneIface->GetViewportStats(vpStats));
  EXPECT_FLOAT_EQ(60.0f, vpStats.fps);
  EXPECT_FLOAT_EQ(1.0f, vpStats.render_ms);
  EXPECT_EQ(16u, vpStats.width);
  EXPECT_EQ(8u, vpStats.height);
  EXPECT_EQ(1u, vpStats.frame_id);
  EXPECT_EQ(1u, vpStats.generation);
  EXPECT_EQ("shm", vpStats.transport);
  EXPECT_EQ("overlay_client", vpStats.role);
  EXPECT_EQ(2u, vpStats.visual_count);
  EXPECT_EQ(1u, vpStats.light_count);
  EXPECT_GE(vpStats.sensor_count, 1u);

  // Publishing a new SHM frame updates GetViewportStats immediately with 0 RPCs
  std::vector<uint8_t> rgb2(16u * 8u * 3u, 123u);
  vpWriter.WriteFrameRgb8ToRgba8(rgb2.data(), 16u, 8u, 2u, 4.5f, 48.0f);
  ASSERT_TRUE(sceneIface->GetViewportStats(vpStats));
  EXPECT_EQ(2u, vpStats.frame_id);
  EXPECT_FLOAT_EQ(48.0f, vpStats.fps);
  EXPECT_FLOAT_EQ(4.5f, vpStats.render_ms);

  // 3. VisualAt + RayQuery via RayPick RPC (camera-pick mode vs explicit ray)
  // Also verify overlay_client background/ambient edits never emit scene_config.
  scene->SetBackgroundColor(math::Color(0.8f, 0.8f, 0.8f, 1.0f));
  scene->SetAmbientLight(math::Color(0.2f, 0.2f, 0.2f, 1.0f));
  sceneIface->FlushSceneDeltas();

  auto hitVis = scene->VisualAt(vpCam, math::Vector2i(8, 4));
  EXPECT_EQ(mirroredVis, hitVis);
  EXPECT_EQ(0, lastRayPickExplicit.load(std::memory_order_acquire));
  EXPECT_EQ(static_cast<uint64_t>(vpCam->Id()),
            lastRayPickCamId.load(std::memory_order_acquire));

  auto rayQuery = scene->CreateRayQuery();
  rayQuery->SetFromCamera(vpCam, math::Vector2d(0.0, 0.0));
  auto rqCamRes = rayQuery->ClosestPoint(true);
  EXPECT_DOUBLE_EQ(1.5, rqCamRes.distance);
  EXPECT_EQ(mirroredVis->Id(), rqCamRes.objectId);
  EXPECT_EQ(0, lastRayPickExplicit.load(std::memory_order_acquire));
  EXPECT_EQ(static_cast<uint64_t>(vpCam->Id()),
            lastRayPickCamId.load(std::memory_order_acquire));

  rayQuery->SetOrigin({0, 0, 0});
  rayQuery->SetDirection({1, 0, 0});
  auto rqRes = rayQuery->ClosestPoint(true);
  EXPECT_DOUBLE_EQ(1.5, rqRes.distance);
  EXPECT_EQ(mirroredVis->Id(), rqRes.objectId);
  EXPECT_EQ(1, lastRayPickExplicit.load(std::memory_order_acquire));
  EXPECT_EQ(0u, lastRayPickCamId.load(std::memory_order_acquire));

  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_EQ(0, overlaySceneConfigCount.load(std::memory_order_acquire));

  // 4. Batched sensors (DepthCamera + GpuRays), including lazy RGBD
  //    ConnectNewRgbPointCloud() after an initial depth-only ExecuteSensorBatch.
  auto depthCam = scene->CreateDepthCamera("rgbd_test");
  depthCam->SetImageWidth(4);
  depthCam->SetImageHeight(2);
  scene->RootVisual()->AddChild(depthCam);

  bool gotDepth = false;
  bool gotRgbPc = false;
  uint8_t pcR = 0;
  uint8_t pcG = 0;
  uint8_t pcB = 0;
  auto c1 = depthCam->ConnectNewDepthFrame(
      [&](const float *_d, unsigned int _w, unsigned int _h, unsigned int,
          const std::string &_fmt)
      {
        gotDepth = (_w == 4 && _h == 2 && _fmt == "FLOAT32" && _d[0] == 2.5f);
      });

  auto lidar = scene->CreateGpuRays("lidar_test");
  lidar->SetRayCount(8);
  lidar->SetVerticalRayCount(2);
  scene->RootVisual()->AddChild(lidar);

  bool gotLidar = false;
  auto c3 = lidar->ConnectNewGpuRaysFrame(
      [&](const float *_buf, unsigned int _w, unsigned int _h, unsigned int _ch,
          const std::string &_fmt)
      {
        gotLidar = (_w == 8 && _h == 2 && _ch == 3 &&
                    _fmt == "PF_FLOAT32_RGB" && _buf[0] == 2.5f &&
                    _buf[1] == 0.9f);
      });

  // First batch runs BEFORE RgbdCameraSensor lazily connects RGB point cloud.
  ASSERT_TRUE(sceneIface->ExecuteSensorBatch(
      std::chrono::milliseconds(100), {"rgbd_test", "lidar_test"}));

  // Now lazily connect ConnectNewRgbPointCloud (just like RgbdCameraSensor::Update).
  auto c2 = depthCam->ConnectNewRgbPointCloud(
      [&](const float *_pc, unsigned int _w, unsigned int _h, unsigned int _ch,
          const std::string &_fmt)
      {
        gotRgbPc = (_w == 4 && _h == 2 && _ch == 4 &&
                    _fmt == "PF_FLOAT32_RGBA" && _pc[0] == 2.5f);
        uint32_t rgba = 0;
        std::memcpy(&rgba, &_pc[3], sizeof(rgba));
        pcR = static_cast<uint8_t>((rgba >> 24) & 0xFFu);
        pcG = static_cast<uint8_t>((rgba >> 16) & 0xFFu);
        pcB = static_cast<uint8_t>((rgba >> 8) & 0xFFu);
      });

  depthCam->Render();
  depthCam->PostRender();
  lidar->Render();
  lidar->PostRender();

  EXPECT_TRUE(gotDepth);
  EXPECT_TRUE(gotRgbPc);
  EXPECT_EQ(77u, pcR);
  EXPECT_EQ(77u, pcG);
  EXPECT_EQ(77u, pcB);
  EXPECT_TRUE(gotLidar);

  // 5. Runtime RendererSettings RPC (Get, SetTier, SetFeatures, ResetDefaults)
  remote::RendererSettings curSettings;
  ASSERT_TRUE(sceneIface->GetRendererSettings(curSettings));
  EXPECT_EQ("mock-v2-server", curSettings.backend_name);
  EXPECT_EQ(static_cast<uint8_t>(remote::QualityTier::High),
            curSettings.quality_tier);
  EXPECT_NE(0u, curSettings.enabled_features & remote::kFeatureIbl);
  EXPECT_NE(0u, curSettings.supported_features & remote::kFeatureQualityTiers);

  remote::RendererSettingsRequest setTierReq;
  setTierReq.op = static_cast<uint8_t>(remote::RendererSettingsOp::SetTier);
  setTierReq.quality_tier = static_cast<uint8_t>(remote::QualityTier::Ultra);
  ASSERT_TRUE(sceneIface->SetRendererSettings(setTierReq, curSettings));
  EXPECT_EQ(static_cast<uint8_t>(remote::QualityTier::Ultra),
            curSettings.quality_tier);
  EXPECT_NE(0u, curSettings.enabled_features & remote::kFeatureGi);

  remote::RendererSettingsRequest setFeatReq;
  setFeatReq.op = static_cast<uint8_t>(remote::RendererSettingsOp::SetFeatures);
  setFeatReq.feature_mask = remote::kFeatureIbl | remote::kFeatureSsao;
  setFeatReq.feature_values = remote::kFeatureSsao;  // turn IBL off, keep SSAO
  setFeatReq.has_exposure_ev = 1;
  setFeatReq.exposure_ev = 0.5f;
  setFeatReq.has_ibl_intensity = 1;
  setFeatReq.ibl_intensity = 1.75f;
  ASSERT_TRUE(sceneIface->SetRendererSettings(setFeatReq, curSettings));
  EXPECT_EQ(0u, curSettings.enabled_features & remote::kFeatureIbl);
  EXPECT_NE(0u, curSettings.enabled_features & remote::kFeatureSsao);
  EXPECT_FLOAT_EQ(0.5f, curSettings.exposure_ev);
  EXPECT_FLOAT_EQ(1.75f, curSettings.ibl_intensity);

  remote::RendererSettingsRequest resetReq;
  resetReq.op =
      static_cast<uint8_t>(remote::RendererSettingsOp::ResetDefaults);
  ASSERT_TRUE(sceneIface->SetRendererSettings(resetReq, curSettings));
  EXPECT_EQ(static_cast<uint8_t>(remote::QualityTier::High),
            curSettings.quality_tier);
  EXPECT_NE(0u, curSettings.enabled_features & remote::kFeatureIbl);
  EXPECT_FLOAT_EQ(0.0f, curSettings.exposure_ev);
  EXPECT_FLOAT_EQ(1.0f, curSettings.ibl_intensity);

  // 6. ViewportFrameNotify delivery + safe teardown when scene is destroyed
  //    while notifications keep arriving on the engine's Zenoh transport.
  std::atomic<uint64_t> notifiedFrame{0};
  vpIface->SetViewportFrameCallback(
      [&notifiedFrame](uint64_t _fid, uint32_t, uint32_t, uint32_t)
      {
        notifiedFrame.store(_fid, std::memory_order_release);
      });

  auto notifyPub = server.DeclarePublisher(
      remote::topics::ViewportNotifyPub(
          session, vpIface->RemoteCameraId()),
      /*_blockOnCongestion=*/false);
  ASSERT_NE(nullptr, notifyPub);

  remote::ViewportFrameNotify n1;
  n1.camera_id = vpIface->RemoteCameraId();
  n1.frame_id = 42;
  n1.generation = 1;
  n1.width = 16;
  n1.height = 8;
  n1.pixel_format = static_cast<uint32_t>(remote::ShmPixelFormat::RGBA8_SRGB);
  n1.shm_name = shmName;
  ASSERT_TRUE(notifyPub->Publish(remote::Encode(n1), false));

  for (int i = 0; i < 40 && notifiedFrame.load(std::memory_order_acquire) != 42u;
       ++i)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(42u, notifiedFrame.load(std::memory_order_acquire));

  // Foreign client's notify sharing the same camera_id must be ignored.
  remote::ViewportFrameNotify foreign = n1;
  foreign.frame_id = 999;
  foreign.shm_name = "/gzvp_deadbeef_1_1";
  ASSERT_TRUE(notifyPub->Publish(remote::Encode(foreign), false));
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_EQ(42u, notifiedFrame.load(std::memory_order_acquire));
  EXPECT_EQ(shmName, vpIface->ShmName());

  // Destroy the scene BEFORE unloading the engine, then publish more notifies.
  // Must not crash or invoke callbacks on destroyed scene/camera.
  c1.reset();
  c2.reset();
  c3.reset();
  vpIface.reset();
  vpCam.reset();
  depthCam.reset();
  lidar.reset();
  mirroredVis.reset();
  mirroredVis2.reset();
  hitVis.reset();
  rayQuery.reset();
  sceneIface.reset();
  eng->DestroyScene(scene);
  scene.reset();
  EXPECT_EQ(0u, eng->SceneCount());

  remote::ViewportFrameNotify n2 = n1;
  n2.frame_id = 43;
  for (int i = 0; i < 5; ++i)
  {
    n2.frame_id = static_cast<uint64_t>(43 + i);
    notifyPub->Publish(remote::Encode(n2), false);
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_EQ(42u, notifiedFrame.load(std::memory_order_acquire));

  rendering::unloadEngine("remote");
  vpWriter.Close(true);
  server.Close();
}

/////////////////////////////////////////////////
TEST(RemoteEnginePluginTest, DirectShmSensorsAndOverlayHierarchySelection)
{
  const std::string session = "ut_overlay_hier";
  const std::string endpoint = "tcp/127.0.0.1:27452";

  remote::RemoteTransport server;
  ASSERT_TRUE(server.Open(endpoint, /*_listenMode=*/true));

  std::mutex batchMtx;
  std::vector<remote::SceneDeltaBatch> receivedBatches;

  ASSERT_TRUE(server.DeclareQueryable(
      remote::topics::HandshakeQuery(session),
      [](const uint8_t *_data, size_t _len, std::vector<uint8_t> &_rep)
      {
        remote::HandshakeRequest req;
        if (!remote::Decode(_data, _len, req))
          return false;
        remote::HandshakeReply rep;
        rep.accepted = 1;
        rep.authoritative_present = 1;
        rep.client_id = 11;
        rep.world_epoch = 3;
        rep.supported_transports = remote::kTransportShm;
        rep.backend_name = "mock-hier-server";
        _rep = remote::Encode(rep);
        return true;
      }));

  ASSERT_TRUE(server.DeclareSubscriber(
      remote::topics::SceneDeltaPub(session),
      [&batchMtx, &receivedBatches](const uint8_t *_data, size_t _len, bool)
      {
        remote::SceneDeltaBatch b;
        if (remote::Decode(_data, _len, b))
        {
          std::lock_guard<std::mutex> lk(batchMtx);
          receivedBatches.push_back(std::move(b));
        }
      }));

  // Return out-of-order 3-level hierarchy (model -> link -> visual -> _geom)
  // plus a second model lacking explicit local_aabb to verify fallback bounds.
  ASSERT_TRUE(server.DeclareQueryable(
      remote::topics::SceneMetaQuery(session),
      [](const uint8_t *_data, size_t _len, std::vector<uint8_t> &_rep)
      {
        remote::SceneMetaRequest req;
        if (!remote::Decode(_data, _len, req))
          return false;
        remote::SceneMetaReply rep;
        rep.world_epoch = 3;
        rep.latest_seq = 5;
        rep.authoritative_present = 1;

        // Child _geom first (out of order! entity_id = 0, parent = 503)
        remote::SceneMetaEntry geom;
        geom.entity_id = 0;
        geom.visual_id = 504;
        geom.parent_id = 503;
        geom.name = "box_visual_geom";
        geom.world_pose.px = 5.0;
        geom.world_pose.py = 2.0;
        geom.world_pose.pz = 1.0;
        geom.has_local_aabb = true;
        geom.local_aabb_min = {-0.5, -0.5, -0.5};
        geom.local_aabb_max = {0.5, 0.5, 0.5};
        rep.entries.push_back(geom);

        // Visual (entity_id = 103, parent = 502)
        remote::SceneMetaEntry vis;
        vis.entity_id = 103;
        vis.visual_id = 503;
        vis.parent_id = 502;
        vis.name = "box_visual";
        vis.world_pose.px = 5.0;
        vis.world_pose.py = 2.0;
        vis.world_pose.pz = 1.0;
        vis.aabb_min = {4.5, 1.5, 0.5};
        vis.aabb_max = {5.5, 2.5, 1.5};
        vis.has_local_aabb = true;
        vis.local_aabb_min = {-0.5, -0.5, -0.5};
        vis.local_aabb_max = {0.5, 0.5, 0.5};
        rep.entries.push_back(vis);

        // Link (entity_id = 102, parent = 501)
        remote::SceneMetaEntry link;
        link.entity_id = 102;
        link.visual_id = 502;
        link.parent_id = 501;
        link.name = "box_link";
        link.world_pose.px = 5.0;
        link.world_pose.py = 2.0;
        link.world_pose.pz = 1.0;
        link.has_local_aabb = false;
        rep.entries.push_back(link);

        // Model last (entity_id = 101, parent = 0)
        remote::SceneMetaEntry model;
        model.entity_id = 101;
        model.visual_id = 501;
        model.parent_id = 0;
        model.name = "box_model";
        model.world_pose.px = 5.0;
        model.world_pose.py = 2.0;
        model.world_pose.pz = 1.0;
        model.aabb_min = {4.5, 1.5, 0.5};
        model.aabb_max = {5.5, 2.5, 1.5};
        model.has_local_aabb = true;
        model.local_aabb_min = {-0.5, -0.5, -0.5};
        model.local_aabb_max = {0.5, 0.5, 0.5};
        rep.entries.push_back(model);

        // Model 2 without local_aabb (tests inverse-world fallback)
        remote::SceneMetaEntry fallbackModel;
        fallbackModel.entity_id = 201;
        fallbackModel.visual_id = 601;
        fallbackModel.parent_id = 0;
        fallbackModel.name = "fallback_model";
        fallbackModel.world_pose.px = 10.0;
        fallbackModel.world_pose.py = -3.0;
        fallbackModel.world_pose.pz = 2.0;
        fallbackModel.aabb_min = {9.0, -4.0, 1.0};
        fallbackModel.aabb_max = {11.0, -2.0, 3.0};
        fallbackModel.has_local_aabb = false;
        rep.entries.push_back(fallbackModel);

        _rep = remote::Encode(rep);
        return true;
      }));

  // RayPick hits _geom sub-visual (entity_id = 0, visual_id = 504)
  ASSERT_TRUE(server.DeclareQueryable(
      remote::topics::RayPickQuery(session),
      [](const uint8_t *_data, size_t _len, std::vector<uint8_t> &_rep)
      {
        remote::RayPickRequest req;
        if (!remote::Decode(_data, _len, req))
          return false;
        remote::RayPickReply rep;
        rep.hit = 1;
        rep.entity_id = 0;
        rep.visual_id = 504;
        rep.hit_pos[0] = 4.5;
        rep.hit_pos[1] = 2.0;
        rep.hit_pos[2] = 1.0;
        rep.distance = 3.0;
        rep.visual_name = "box_visual_geom";
        _rep = remote::Encode(rep);
        return true;
      }));

  // Zero-copy DirectQueryable for SensorBatch (>4 KB payload exercises Zenoh SHM)
  ASSERT_TRUE(server.DeclareDirectQueryable(
      remote::topics::SensorBatchQuery(session),
      [](const uint8_t *_data, size_t _len,
         const remote::RemoteTransport::DirectReplySink &_reply)
      {
        remote::SensorBatchTrigger trig;
        if (!remote::Decode(_data, _len, trig))
          return;
        remote::SensorBatchResult res;
        res.world_epoch = trig.world_epoch;
        res.batch_seq = trig.batch_seq;
        res.sim_time = trig.sim_time;
        for (const auto &it : trig.items)
        {
          remote::SensorResultItem r;
          r.sensor_id = it.sensor_id;
          r.width = it.width > 0 ? it.width : 64;
          r.height = it.height > 0 ? it.height : 64;
          r.output_mask = it.output_mask;
          const size_t n = static_cast<size_t>(r.width) * r.height;
          if (it.output_mask & remote::kSensorOutRgb)
          {
            r.pixel_format = static_cast<uint32_t>(PF_R8G8B8);
            r.rgb_data.resize(n * 3u);
            for (size_t i = 0; i < n; ++i)
            {
              r.rgb_data[i * 3 + 0] = 12u;
              r.rgb_data[i * 3 + 1] = 34u;
              r.rgb_data[i * 3 + 2] = 56u;
            }
          }
          if (it.output_mask & remote::kSensorOutDepth)
            r.depth_data.assign(n, 4.0f);
          res.results.push_back(std::move(r));
        }
        _reply.SendSensorBatchResult(res);
      }));

  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  std::map<std::string, std::string> params = {
      {"endpoint", endpoint},
      {"session", session},
      {"connect_timeout_ms", "2000"}};
  RenderEngine *eng = rendering::engine("remote", params);
  ASSERT_NE(nullptr, eng);
  auto scene = eng->CreateScene("hier_scene");
  ASSERT_NE(nullptr, scene);
  auto sceneIface =
      std::dynamic_pointer_cast<remote::RemoteSceneInterface>(scene);
  ASSERT_NE(nullptr, sceneIface);

  // 1. Out-of-order SceneMeta reconstructs full model -> link -> visual -> _geom
  std::vector<remote::RemoteEntityMeta> metas;
  ASSERT_TRUE(sceneIface->SyncSceneMeta(metas));
  ASSERT_EQ(5u, metas.size());

  auto modelVis = scene->VisualByName("box_model");
  auto linkVis = scene->VisualByName("box_link");
  auto leafVis = scene->VisualByName("box_visual");
  auto geomVis = scene->VisualByName("box_visual_geom");
  auto fallbackVis = scene->VisualByName("fallback_model");
  ASSERT_NE(nullptr, modelVis);
  ASSERT_NE(nullptr, linkVis);
  ASSERT_NE(nullptr, leafVis);
  ASSERT_NE(nullptr, geomVis);
  ASSERT_NE(nullptr, fallbackVis);

  EXPECT_EQ(scene->RootVisual(), modelVis->Parent());
  EXPECT_EQ(modelVis, linkVis->Parent());
  EXPECT_EQ(linkVis, leafVis->Parent());
  EXPECT_EQ(leafVis, geomVis->Parent());
  EXPECT_EQ(math::Vector3d(5.0, 2.0, 1.0), leafVis->WorldPosition());
  EXPECT_EQ(102u, std::get<uint64_t>(leafVis->Parent()->UserData("gazebo-entity")));

  // 2. VisualAt hitting _geom (entity_id=0) resolves up to box_visual (103)
  auto cam = scene->CreateCamera("pick_cam");
  cam->SetImageWidth(64);
  cam->SetImageHeight(64);
  scene->RootVisual()->AddChild(cam);
  auto picked = scene->VisualAt(cam, math::Vector2i(32, 32));
  EXPECT_EQ(leafVis, picked);
  ASSERT_NE(nullptr, picked->Parent());
  EXPECT_EQ(102u, std::get<uint64_t>(picked->Parent()->UserData("gazebo-entity")));

  // 3. LocalBoundingBox returns local coords (both explicit & inverse-world)
  const auto modelLocal = modelVis->LocalBoundingBox();
  EXPECT_NEAR(-0.5, modelLocal.Min().X(), 1e-5);
  EXPECT_NEAR(0.5, modelLocal.Max().X(), 1e-5);
  const auto fallbackLocal = fallbackVis->LocalBoundingBox();
  EXPECT_NEAR(-1.0, fallbackLocal.Min().X(), 1e-5);
  EXPECT_NEAR(1.0, fallbackLocal.Max().X(), 1e-5);

  // 4. SelectEntities WireBox attached to mirrored model flattens to
  //    parent_id = 0 at model's world pose and tracks model->SetLocalPose().
  auto wireBox = scene->CreateWireBox();
  wireBox->SetBox(modelVis->LocalBoundingBox());
  auto wireBoxVis = scene->CreateVisual("selection_wirebox");
  wireBoxVis->SetInheritScale(false);
  wireBoxVis->AddGeometry(wireBox);
  modelVis->AddChild(wireBoxVis);
  scene->PreRender();

  // Wait briefly for Zenoh pub/sub delivery of wireBoxVis NodeUpsert
  bool sawFlattenedWireBox = false;
  for (int i = 0; i < 60 && !sawFlattenedWireBox; ++i)
  {
    {
      std::lock_guard<std::mutex> lk(batchMtx);
      for (const auto &b : receivedBatches)
      {
        for (const auto &nu : b.nodes)
        {
          if (nu.node_id == static_cast<uint64_t>(wireBoxVis->Id()))
          {
            sawFlattenedWireBox = true;
            EXPECT_EQ(0u, nu.parent_id);
            EXPECT_NEAR(5.0, nu.local_pose.px, 1e-5);
            EXPECT_NEAR(2.0, nu.local_pose.py, 1e-5);
            EXPECT_NEAR(1.0, nu.local_pose.pz, 1e-5);
          }
        }
      }
    }
    if (!sawFlattenedWireBox)
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_TRUE(sawFlattenedWireBox);

  // Re-querying LocalBoundingBox with wireBoxVis attached must ignore overlay
  const auto modelLocalAfterAttach = modelVis->LocalBoundingBox();
  EXPECT_NEAR(-0.5, modelLocalAfterAttach.Min().X(), 1e-5);
  EXPECT_NEAR(0.5, modelLocalAfterAttach.Max().X(), 1e-5);

  // Updating mirrored model's pose (e.g. RenderUtil ECM sync) emits ZERO delta
  // for model itself, and emits TransformUpdate for wireBoxVis at new pose!
  size_t batchStartIdx = 0;
  {
    std::lock_guard<std::mutex> lk(batchMtx);
    batchStartIdx = receivedBatches.size();
  }
  modelVis->SetLocalPose(math::Pose3d(8.0, -1.0, 2.5, 0.0, 0.0, 0.0));
  scene->PreRender();

  bool sawWireBoxMoved = false;
  bool sawMirroredModelOnWire = false;
  for (int i = 0; i < 60 && !sawWireBoxMoved; ++i)
  {
    {
      std::lock_guard<std::mutex> lk(batchMtx);
      for (size_t bi = batchStartIdx; bi < receivedBatches.size(); ++bi)
      {
        const auto &b = receivedBatches[bi];
        for (const auto &tu : b.transforms)
        {
          if (tu.node_id == static_cast<uint64_t>(modelVis->Id()))
            sawMirroredModelOnWire = true;
          if (tu.node_id == static_cast<uint64_t>(wireBoxVis->Id()))
          {
            sawWireBoxMoved = true;
            EXPECT_EQ(0u, tu.parent_id);
            EXPECT_NEAR(8.0, tu.local_pose.px, 1e-5);
            EXPECT_NEAR(-1.0, tu.local_pose.py, 1e-5);
            EXPECT_NEAR(2.5, tu.local_pose.pz, 1e-5);
          }
        }
      }
    }
    if (!sawWireBoxMoved)
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  EXPECT_FALSE(sawMirroredModelOnWire);
  EXPECT_TRUE(sawWireBoxMoved);

  // 5. Direct SHM SensorBatch (>12 KB payload) + fast float-LUT RGB point cloud
  auto rgbd = scene->CreateDepthCamera("shm_rgbd");
  rgbd->SetImageWidth(64);
  rgbd->SetImageHeight(64);
  scene->RootVisual()->AddChild(rgbd);

  // Run once with NO newRgbPointCloud subscriber -> DepthData returns depth
  ASSERT_TRUE(sceneIface->ExecuteSensorBatch(
      std::chrono::milliseconds(33), {"shm_rgbd"}));
  ASSERT_NE(nullptr, rgbd->DepthData());
  EXPECT_FLOAT_EQ(4.0f, rgbd->DepthData()[0]);
  rgbd->PostRender();

  // Connect newRgbPointCloud and verify zero-copy SHM + LUT point cloud
  bool gotPc = false;
  float pcX = 0.0f;
  uint8_t rCh = 0, gCh = 0, bCh = 0;
  auto pcConn = rgbd->ConnectNewRgbPointCloud(
      [&](const float *_pc, unsigned int _w, unsigned int _h,
          unsigned int _ch, const std::string &_fmt)
      {
        gotPc = (_w == 64 && _h == 64 && _ch == 4 && _fmt == "PF_FLOAT32_RGBA");
        pcX = _pc[0];
        uint32_t rgba = 0;
        std::memcpy(&rgba, &_pc[3], sizeof(rgba));
        rCh = static_cast<uint8_t>((rgba >> 24) & 0xFFu);
        gCh = static_cast<uint8_t>((rgba >> 16) & 0xFFu);
        bCh = static_cast<uint8_t>((rgba >> 8) & 0xFFu);
      });

  ASSERT_TRUE(sceneIface->ExecuteSensorBatch(
      std::chrono::milliseconds(66), {"shm_rgbd"}));
  rgbd->Render();
  rgbd->PostRender();
  EXPECT_TRUE(gotPc);
  EXPECT_FLOAT_EQ(4.0f, pcX);
  EXPECT_EQ(12u, rCh);
  EXPECT_EQ(34u, gCh);
  EXPECT_EQ(56u, bCh);

  pcConn.reset();
  rgbd.reset();
  wireBox.reset();
  wireBoxVis.reset();
  cam.reset();
  picked.reset();
  modelVis.reset();
  linkVis.reset();
  leafVis.reset();
  geomVis.reset();
  fallbackVis.reset();
  sceneIface.reset();
  eng->DestroyScene(scene);
  scene.reset();

  rendering::unloadEngine("remote");
  server.Close();
}

/////////////////////////////////////////////////
TEST(RemoteEnginePluginTest, ZeroCopyExternalSensorBufferRingEndToEnd)
{
  const std::string session = "ut_ext_sensor_ring";
  const std::string endpoint = "tcp/127.0.0.1:27453";

  remote::RemoteTransport server;
  ASSERT_TRUE(server.Open(endpoint, /*_listenMode=*/true));

  // Pre-allocate one SensorBufferPoolWriter per mock sensor (uses IosurfaceRing
  // on macOS and PosixShmRing elsewhere; also verify explicit PosixShmRing).
  remote::SensorBufferPoolWriter camPool;
  remote::SensorBufferPoolWriter rgbdPool;
  remote::SensorBufferPoolWriter lidarPool;
  remote::SensorBufferPoolWriter thermalPool;
  remote::SensorBufferPoolWriter segPool;

  const uint32_t camW = 64, camH = 48;
  const uint64_t camRgbBytes = static_cast<uint64_t>(camW) * camH * 3u;
  const uint64_t rgbdRgbBytes = static_cast<uint64_t>(camW) * camH * 4u;  // RGBA8
  const uint64_t rgbdDepthOff = remote::AlignSensorPlaneOffset(rgbdRgbBytes);
  const uint64_t rgbdDepthBytes =
      static_cast<uint64_t>(camW) * camH * sizeof(float);
  const uint32_t lidarW = 32, lidarH = 4;
  const uint64_t lidarPlaneBytes =
      static_cast<uint64_t>(lidarW) * lidarH * sizeof(float);
  const uint64_t lidarIntOff = remote::AlignSensorPlaneOffset(lidarPlaneBytes);
  const uint64_t thermalBytes =
      static_cast<uint64_t>(camW) * camH * sizeof(uint16_t);
  const uint64_t segBytes = static_cast<uint64_t>(camW) * camH * 3u;

  ASSERT_TRUE(camPool.Create(
      101u, camRgbBytes,
      remote::MakeShmSensorName(session, 101u, 1u), 1u,
      remote::PreferredSensorBufferKind()));
  ASSERT_TRUE(rgbdPool.Create(
      102u, rgbdDepthOff + rgbdDepthBytes,
      remote::MakeShmSensorName(session, 102u, 1u), 1u,
      remote::BufferKind::PosixShmRing));
  ASSERT_TRUE(lidarPool.Create(
      103u, lidarIntOff + lidarPlaneBytes,
      remote::MakeShmSensorName(session, 103u, 1u), 1u,
      remote::PreferredSensorBufferKind()));
  ASSERT_TRUE(thermalPool.Create(
      104u, thermalBytes,
      remote::MakeShmSensorName(session, 104u, 1u), 1u,
      remote::PreferredSensorBufferKind()));
  ASSERT_TRUE(segPool.Create(
      105u, segBytes,
      remote::MakeShmSensorName(session, 105u, 1u), 1u,
      remote::PreferredSensorBufferKind()));

  std::atomic<uint64_t> lastWireReplyBytes{0};
  std::atomic<uint8_t> frameVal{10};

  ASSERT_TRUE(server.DeclareQueryable(
      remote::topics::HandshakeQuery(session),
      [](const uint8_t *_data, size_t _len, std::vector<uint8_t> &_rep)
      {
        remote::HandshakeRequest req;
        if (!remote::Decode(_data, _len, req))
          return false;
        remote::HandshakeReply rep;
        rep.accepted = 1;
        rep.authoritative_present = 0;
        rep.client_id = 1;
        rep.world_epoch = 1;
        rep.supported_transports = remote::kTransportShm;
        rep.backend_name = "mock-ext-ring-server";
        _rep = remote::Encode(rep);
        return true;
      }));

  ASSERT_TRUE(server.DeclareDirectQueryable(
      remote::topics::SensorBatchQuery(session),
      [&](const uint8_t *_data, size_t _len,
          const remote::RemoteTransport::DirectReplySink &_reply)
      {
        remote::SensorBatchTrigger trig;
        if (!remote::Decode(_data, _len, trig))
          return;
        const uint8_t v = frameVal.load(std::memory_order_acquire);

        remote::SensorBatchResult res;
        res.world_epoch = trig.world_epoch;
        res.batch_seq = trig.batch_seq;
        res.sim_time = trig.sim_time;

        for (const auto &it : trig.items)
        {
          remote::SensorResultItem r;
          r.sensor_id = it.sensor_id;
          r.width = it.width;
          r.height = it.height;
          r.output_mask = it.output_mask;

          if ((it.output_mask & remote::kSensorOutRgb) &&
              !(it.output_mask & remote::kSensorOutDepth) &&
              !(it.output_mask & remote::kSensorOutSemanticId))
          {
            // Camera -> PreferredSensorBufferKind (IosurfaceRing on macOS)
            uint32_t slot = 0;
            uint8_t *dst = camPool.BeginWrite(slot);
            std::memset(dst, v, camRgbBytes);
            const uint64_t seq = camPool.EndWrite(slot);
            r.pixel_format = static_cast<uint32_t>(PF_R8G8B8);
            r.rgb_buf = camPool.MakeDescriptor(
                slot, seq, 0u, camRgbBytes, camW, camH, camW * 3u,
                static_cast<uint32_t>(PF_R8G8B8));
          }
          else if ((it.output_mask & remote::kSensorOutDepth) &&
                   (it.output_mask & remote::kSensorOutRgb))
          {
            // RGB-D -> PosixShmRing with RGBA8 RGB + tight FLOAT32 depth
            uint32_t slot = 0;
            uint8_t *dst = rgbdPool.BeginWrite(slot);
            for (size_t i = 0; i < static_cast<size_t>(camW) * camH; ++i)
            {
              dst[i * 4 + 0] = v;
              dst[i * 4 + 1] = static_cast<uint8_t>(v + 1u);
              dst[i * 4 + 2] = static_cast<uint8_t>(v + 2u);
              dst[i * 4 + 3] = 255u;
            }
            float *dPtr = reinterpret_cast<float *>(dst + rgbdDepthOff);
            for (size_t i = 0; i < static_cast<size_t>(camW) * camH; ++i)
              dPtr[i] = 5.5f;
            const uint64_t seq = rgbdPool.EndWrite(slot);
            r.rgb_buf = rgbdPool.MakeDescriptor(
                slot, seq, 0u, rgbdRgbBytes, camW, camH, camW * 4u,
                static_cast<uint32_t>(PF_R8G8B8A8));
            r.depth_buf = rgbdPool.MakeDescriptor(
                slot, seq, rgbdDepthOff, rgbdDepthBytes, camW, camH,
                camW * sizeof(float), static_cast<uint32_t>(PF_FLOAT32_R));
          }
          else if (it.output_mask & remote::kSensorOutIntensity)
          {
            // GpuRays -> PreferredSensorBufferKind (range + intensity planes)
            uint32_t slot = 0;
            uint8_t *dst = lidarPool.BeginWrite(slot);
            float *rng = reinterpret_cast<float *>(dst);
            float *inten = reinterpret_cast<float *>(dst + lidarIntOff);
            for (size_t i = 0; i < static_cast<size_t>(lidarW) * lidarH; ++i)
            {
              rng[i] = 3.25f;
              inten[i] = 0.75f;
            }
            const uint64_t seq = lidarPool.EndWrite(slot);
            r.depth_buf = lidarPool.MakeDescriptor(
                slot, seq, 0u, lidarPlaneBytes, lidarW, lidarH,
                lidarW * sizeof(float), static_cast<uint32_t>(PF_FLOAT32_R));
            r.intensity_buf = lidarPool.MakeDescriptor(
                slot, seq, lidarIntOff, lidarPlaneBytes, lidarW, lidarH,
                lidarW * sizeof(float), static_cast<uint32_t>(PF_FLOAT32_R));
          }
          else if (it.output_mask & remote::kSensorOutThermal)
          {
            uint32_t slot = 0;
            uint8_t *dst = thermalPool.BeginWrite(slot);
            auto *th = reinterpret_cast<uint16_t *>(dst);
            for (size_t i = 0; i < static_cast<size_t>(camW) * camH; ++i)
              th[i] = 31000u;
            const uint64_t seq = thermalPool.EndWrite(slot);
            r.thermal_buf = thermalPool.MakeDescriptor(
                slot, seq, 0u, thermalBytes, camW, camH,
                camW * sizeof(uint16_t), static_cast<uint32_t>(PF_L16));
          }
          else if (it.output_mask & remote::kSensorOutSemanticId)
          {
            uint32_t slot = 0;
            uint8_t *dst = segPool.BeginWrite(slot);
            std::memset(dst, 42u, segBytes);
            const uint64_t seq = segPool.EndWrite(slot);
            r.rgb_buf = segPool.MakeDescriptor(
                slot, seq, 0u, segBytes, camW, camH, camW * 3u,
                static_cast<uint32_t>(PF_R8G8B8));
          }
          res.results.push_back(std::move(r));
        }
        lastWireReplyBytes.store(
            remote::EncodedSize(res), std::memory_order_release);
        _reply.SendSensorBatchResult(res);
      }));

  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  std::map<std::string, std::string> params = {
      {"endpoint", endpoint},
      {"session", session},
      {"role", "authoritative"},
      {"connect_timeout_ms", "2000"}};
  RenderEngine *eng = rendering::engine("remote", params);
  ASSERT_NE(nullptr, eng);
  auto scene = eng->CreateScene("ext_sensor_scene");
  ASSERT_NE(nullptr, scene);
  auto sceneIface =
      std::dynamic_pointer_cast<remote::RemoteSceneInterface>(scene);
  ASSERT_NE(nullptr, sceneIface);

  auto cam = scene->CreateCamera("ext_cam");
  cam->SetImageWidth(camW);
  cam->SetImageHeight(camH);
  cam->SetImageFormat(PF_R8G8B8);
  scene->RootVisual()->AddChild(cam);

  auto rgbd = scene->CreateDepthCamera("ext_rgbd");
  rgbd->SetImageWidth(camW);
  rgbd->SetImageHeight(camH);
  scene->RootVisual()->AddChild(rgbd);

  auto lidar = scene->CreateGpuRays("ext_lidar");
  lidar->SetRayCount(lidarW);
  lidar->SetVerticalRayCount(lidarH);
  scene->RootVisual()->AddChild(lidar);

  auto thermal = scene->CreateThermalCamera("ext_thermal");
  thermal->SetImageWidth(camW);
  thermal->SetImageHeight(camH);
  scene->RootVisual()->AddChild(thermal);

  auto seg = scene->CreateSegmentationCamera("ext_seg");
  seg->SetImageWidth(camW);
  seg->SetImageHeight(camH);
  seg->EnableColoredMap(true);
  scene->RootVisual()->AddChild(seg);

  bool gotDepth = false, gotPc = false, gotLidar = false;
  bool gotThermal = false, gotSeg = false;
  uint8_t pcR = 0, pcG = 0, pcB = 0;

  auto cDepth = rgbd->ConnectNewDepthFrame(
      [&](const float *_d, unsigned int _w, unsigned int _h, unsigned int,
          const std::string &)
      {
        gotDepth = (_w == camW && _h == camH && _d[0] == 5.5f);
      });
  auto cPc = rgbd->ConnectNewRgbPointCloud(
      [&](const float *_pc, unsigned int _w, unsigned int _h, unsigned int _ch,
          const std::string &)
      {
        gotPc = (_w == camW && _h == camH && _ch == 4 && _pc[0] == 5.5f);
        uint32_t rgba = 0;
        std::memcpy(&rgba, &_pc[3], sizeof(rgba));
        pcR = static_cast<uint8_t>((rgba >> 24) & 0xFFu);
        pcG = static_cast<uint8_t>((rgba >> 16) & 0xFFu);
        pcB = static_cast<uint8_t>((rgba >> 8) & 0xFFu);
      });
  auto cLidar = lidar->ConnectNewGpuRaysFrame(
      [&](const float *_b, unsigned int _w, unsigned int _h, unsigned int _ch,
          const std::string &)
      {
        gotLidar = (_w == lidarW && _h == lidarH && _ch == 3 &&
                    _b[0] == 3.25f && _b[1] == 0.75f);
      });
  auto cThermal = thermal->ConnectNewThermalFrame(
      [&](const uint16_t *_t, unsigned int _w, unsigned int _h, unsigned int,
          const std::string &)
      {
        gotThermal = (_w == camW && _h == camH && _t[0] == 31000u);
      });
  auto cSeg = seg->ConnectNewSegmentationFrame(
      [&](const uint8_t *_s, unsigned int _w, unsigned int _h, unsigned int,
          const std::string &)
      {
        gotSeg = (_w == camW && _h == camH && _s[0] == 42u);
      });

  ASSERT_TRUE(sceneIface->ExecuteSensorBatch(
      std::chrono::milliseconds(33),
      {"ext_cam", "ext_rgbd", "ext_lidar", "ext_thermal", "ext_seg"}));

  // Verify wire reply shrank from >45 KB inline down to < 1 KB of descriptors!
  EXPECT_LT(lastWireReplyBytes.load(std::memory_order_acquire), 1024u);

  // Verify RemoteSensorBufferInterface (rosidl_buffer-ready) on all 5 sensors
  auto camBuf =
      std::dynamic_pointer_cast<remote::RemoteSensorBufferInterface>(cam);
  auto rgbdBuf =
      std::dynamic_pointer_cast<remote::RemoteSensorBufferInterface>(rgbd);
  auto lidarBuf =
      std::dynamic_pointer_cast<remote::RemoteSensorBufferInterface>(lidar);
  auto thermalBuf =
      std::dynamic_pointer_cast<remote::RemoteSensorBufferInterface>(thermal);
  auto segBuf =
      std::dynamic_pointer_cast<remote::RemoteSensorBufferInterface>(seg);
  ASSERT_NE(nullptr, camBuf);
  ASSERT_NE(nullptr, rgbdBuf);
  ASSERT_NE(nullptr, lidarBuf);
  ASSERT_NE(nullptr, thermalBuf);
  ASSERT_NE(nullptr, segBuf);

  EXPECT_TRUE(camBuf->HasExternalBuffer(remote::SensorPlane::Rgb));
  EXPECT_TRUE(rgbdBuf->HasExternalBuffer(remote::SensorPlane::Rgb));
  EXPECT_TRUE(rgbdBuf->HasExternalBuffer(remote::SensorPlane::Depth));
  EXPECT_TRUE(lidarBuf->HasExternalBuffer(remote::SensorPlane::Depth));
  EXPECT_TRUE(lidarBuf->HasExternalBuffer(remote::SensorPlane::Intensity));
  EXPECT_TRUE(thermalBuf->HasExternalBuffer(remote::SensorPlane::Thermal));
  EXPECT_TRUE(segBuf->HasExternalBuffer(remote::SensorPlane::Rgb));

  // Acquire an external rosidl_buffer-style lease on Frame 1 of Camera
  auto rosLease1 = camBuf->LatestExternalBuffer(remote::SensorPlane::Rgb);
  ASSERT_TRUE(rosLease1.Valid());
  EXPECT_EQ(10u, rosLease1.Data()[0]);
#ifdef __APPLE__
  EXPECT_EQ(remote::BufferKind::IosurfaceRing, rosLease1.Kind());
  EXPECT_NE(0u, rosLease1.IosurfaceId());
  EXPECT_NE(nullptr, rosLease1.NativeHandle());
#endif

  // Copy() and PostRender() consume zero-copy buffers cleanly
  Image img = cam->CreateImage();
  cam->Copy(img);
  EXPECT_EQ(10u, img.Data<unsigned char>()[0]);

  rgbd->PostRender();
  lidar->PostRender();
  thermal->PostRender();
  seg->PostRender();
  EXPECT_TRUE(gotDepth);
  EXPECT_TRUE(gotPc);
  EXPECT_EQ(10u, pcR);
  EXPECT_EQ(11u, pcG);
  EXPECT_EQ(12u, pcB);
  EXPECT_TRUE(gotLidar);
  EXPECT_TRUE(gotThermal);
  EXPECT_TRUE(gotSeg);

  // Publish Frame 2 with value 99 while rosLease1 STILL pins Frame 1's slot:
  // Frame 2 must land in a different slot and leave rosLease1 intact at 10!
  frameVal.store(99u, std::memory_order_release);
  ASSERT_TRUE(sceneIface->ExecuteSensorBatch(
      std::chrono::milliseconds(66), {"ext_cam"}));
  cam->Copy(img);
  EXPECT_EQ(99u, img.Data<unsigned char>()[0]);
  EXPECT_EQ(10u, rosLease1.Data()[0]);
  EXPECT_EQ(0u, camPool.Header()->overwrite_count.load());
  rosLease1.Release();

  cDepth.reset();
  cPc.reset();
  cLidar.reset();
  cThermal.reset();
  cSeg.reset();
  camBuf.reset();
  rgbdBuf.reset();
  lidarBuf.reset();
  thermalBuf.reset();
  segBuf.reset();
  cam.reset();
  rgbd.reset();
  lidar.reset();
  thermal.reset();
  seg.reset();
  sceneIface.reset();
  eng->DestroyScene(scene);
  scene.reset();

  rendering::unloadEngine("remote");
  camPool.Close(true);
  rgbdPool.Close(true);
  lidarPool.Close(true);
  thermalPool.Close(true);
  segPool.Close(true);
  server.Close();
}

/////////////////////////////////////////////////
TEST(RemoteEnginePluginTest, MultiWorkerSensorShardingAndHybridTopology)
{
  const std::string session = "ut_multi_worker_sharding";
  const std::string guiEp = "tcp/127.0.0.1:27460";
  const std::string w0Ep = "tcp/127.0.0.1:27461";
  const std::string w1Ep = "tcp/127.0.0.1:27462";
  const std::string w2Ep = "tcp/127.0.0.1:27463";

  struct MockEndpoint
  {
    std::string endpoint;
    std::string backendName;
    uint8_t workerTag = 0;
    uint32_t handlerDelayMs = 0;
    remote::RemoteTransport transport;
    remote::SensorBufferPoolWriter pool;
    std::mutex mtx;
    std::set<std::string> seenNodes;
    std::set<std::string> seenSensors;
    std::vector<remote::TransformUpdate> seenTransforms;
    std::atomic<uint32_t> deltaBatchCount{0};
    std::atomic<uint32_t> sensorRpcCount{0};
    std::atomic<uint32_t> handshakeCount{0};
  };

  std::atomic<int> inFlightWorkers{0};
  std::atomic<int> maxInFlightWorkers{0};

  const uint32_t w = 32u, h = 24u;
  const uint64_t rgbBytes = static_cast<uint64_t>(w) * h * 3u;
  const uint64_t depthOff = remote::AlignSensorPlaneOffset(rgbBytes);
  const uint64_t depthBytes = static_cast<uint64_t>(w) * h * sizeof(float);
  const uint32_t lidarW = 16u, lidarH = 4u;
  const uint64_t lidarPlaneBytes =
      static_cast<uint64_t>(lidarW) * lidarH * sizeof(float);
  const uint64_t lidarIntOff = remote::AlignSensorPlaneOffset(lidarPlaneBytes);

  auto setupMock = [&](MockEndpoint &_m,
                       const std::string &_ep,
                       const std::string &_name,
                       uint8_t _tag,
                       uint32_t _delayMs,
                       bool _createPool,
                       remote::BufferKind _poolKind)
  {
    _m.endpoint = _ep;
    _m.backendName = _name;
    _m.workerTag = _tag;
    _m.handlerDelayMs = _delayMs;
    ASSERT_TRUE(_m.transport.Open(_ep, /*_listenMode=*/true));

    if (_createPool)
    {
      // Deliberately give EVERY sensor worker the exact same pool_id = 1,
      // generation = 1 to verify disjoint SensorBufferPoolCache keying!
      const uint64_t slotBytes =
          std::max(depthOff + depthBytes, lidarIntOff + lidarPlaneBytes);
      ASSERT_TRUE(_m.pool.Create(
          /*_poolId=*/1u,
          slotBytes,
          remote::MakeShmSensorName(session + "_" + _name, 1u, 1u),
          /*_generation=*/1u,
          _poolKind));
    }

    ASSERT_TRUE(_m.transport.DeclareQueryable(
        remote::topics::HandshakeQuery(session),
        [&_m](const uint8_t *_data, size_t _len, std::vector<uint8_t> &_rep)
        {
          remote::HandshakeRequest req;
          if (!remote::Decode(_data, _len, req))
            return false;
          _m.handshakeCount.fetch_add(1u, std::memory_order_relaxed);
          remote::HandshakeReply rep;
          rep.accepted = 1;
          rep.authoritative_present =
              (req.role == remote::ClientRole::Authoritative) ? 0u : 1u;
          rep.client_id = 1u + _m.workerTag;
          rep.world_epoch = 1u;
          rep.supported_transports = remote::kTransportShm;
          rep.backend_name = _m.backendName;
          _rep = remote::Encode(rep);
          return true;
        }));

    ASSERT_TRUE(_m.transport.DeclareSubscriber(
        remote::topics::SceneDeltaPub(session),
        [&_m](const uint8_t *_data, size_t _len, bool)
        {
          remote::SceneDeltaBatch batch;
          if (!remote::Decode(_data, _len, batch))
            return;
          _m.deltaBatchCount.fetch_add(1u, std::memory_order_relaxed);
          std::lock_guard<std::mutex> lk(_m.mtx);
          for (const auto &n : batch.nodes)
            _m.seenNodes.insert(n.name);
          for (const auto &s : batch.sensors)
            _m.seenSensors.insert(s.name);
          for (const auto &t : batch.transforms)
            _m.seenTransforms.push_back(t);
        }));

    ASSERT_TRUE(_m.transport.DeclareDirectQueryable(
        remote::topics::SensorBatchQuery(session),
        [&_m, &inFlightWorkers, &maxInFlightWorkers](
            const uint8_t *_data, size_t _len,
            const remote::RemoteTransport::DirectReplySink &_reply)
        {
          remote::SensorBatchTrigger trig;
          if (!remote::Decode(_data, _len, trig))
            return;
          _m.sensorRpcCount.fetch_add(1u, std::memory_order_relaxed);

          const int cur =
              inFlightWorkers.fetch_add(1, std::memory_order_acq_rel) + 1;
          int prevMax = maxInFlightWorkers.load(std::memory_order_relaxed);
          while (cur > prevMax &&
                 !maxInFlightWorkers.compare_exchange_weak(
                     prevMax, cur, std::memory_order_acq_rel))
          {
          }

          if (_m.handlerDelayMs > 0u)
          {
            std::this_thread::sleep_for(
                std::chrono::milliseconds(_m.handlerDelayMs));
          }

          remote::SensorBatchResult res;
          res.world_epoch = trig.world_epoch;
          res.batch_seq = trig.batch_seq;
          res.sim_time = trig.sim_time;

          for (const auto &it : trig.items)
          {
            remote::SensorResultItem r;
            r.sensor_id = it.sensor_id;
            r.width = it.width;
            r.height = it.height;
            r.output_mask = it.output_mask;

            if (_m.pool.IsOpen())
            {
              uint32_t slot = 0;
              uint8_t *dst = _m.pool.BeginWrite(slot);
              if (it.output_mask & remote::kSensorOutIntensity)
              {
                float *rng = reinterpret_cast<float *>(dst);
                float *inten = reinterpret_cast<float *>(dst + lidarIntOff);
                for (size_t i = 0; i < static_cast<size_t>(lidarW) * lidarH; ++i)
                {
                  rng[i] = 2.0f + static_cast<float>(_m.workerTag);
                  inten[i] = 0.5f;
                }
                const uint64_t seq = _m.pool.EndWrite(slot);
                r.depth_buf = _m.pool.MakeDescriptor(
                    slot, seq, 0u, lidarPlaneBytes, lidarW, lidarH,
                    lidarW * sizeof(float),
                    static_cast<uint32_t>(PF_FLOAT32_R));
                r.intensity_buf = _m.pool.MakeDescriptor(
                    slot, seq, lidarIntOff, lidarPlaneBytes, lidarW, lidarH,
                    lidarW * sizeof(float),
                    static_cast<uint32_t>(PF_FLOAT32_R));
              }
              else if (it.output_mask & remote::kSensorOutDepth)
              {
                std::memset(dst, static_cast<uint8_t>(50u + _m.workerTag), rgbBytes);
                float *dp = reinterpret_cast<float *>(dst + depthOff);
                for (size_t i = 0; i < static_cast<size_t>(w) * h; ++i)
                  dp[i] = 3.5f + static_cast<float>(_m.workerTag);
                const uint64_t seq = _m.pool.EndWrite(slot);
                r.rgb_buf = _m.pool.MakeDescriptor(
                    slot, seq, 0u, rgbBytes, w, h, w * 3u,
                    static_cast<uint32_t>(PF_R8G8B8));
                r.depth_buf = _m.pool.MakeDescriptor(
                    slot, seq, depthOff, depthBytes, w, h, w * sizeof(float),
                    static_cast<uint32_t>(PF_FLOAT32_R));
              }
              else
              {
                const uint8_t tagVal =
                    static_cast<uint8_t>(100u + _m.workerTag * 10u +
                                         (it.sensor_id % 7u));
                std::memset(dst, tagVal, rgbBytes);
                const uint64_t seq = _m.pool.EndWrite(slot);
                r.pixel_format = static_cast<uint32_t>(PF_R8G8B8);
                r.rgb_buf = _m.pool.MakeDescriptor(
                    slot, seq, 0u, rgbBytes, w, h, w * 3u,
                    static_cast<uint32_t>(PF_R8G8B8));
              }
            }
            res.results.push_back(std::move(r));
          }

          inFlightWorkers.fetch_sub(1, std::memory_order_acq_rel);
          _reply.SendSensorBatchResult(res);
        }));
  };

  MockEndpoint guiSrv, w0Srv, w1Srv, w2Srv;
  setupMock(guiSrv, guiEp, "gui-medium", 0u, 0u, false,
            remote::BufferKind::InlineCpu);
  setupMock(w0Srv, w0Ep, "worker0-low", 1u, 50u, true,
            remote::PreferredSensorBufferKind());
  setupMock(w1Srv, w1Ep, "worker1-low", 2u, 50u, true,
            remote::BufferKind::PosixShmRing);
  setupMock(w2Srv, w2Ep, "worker2-low", 3u, 50u, true,
            remote::PreferredSensorBufferKind());

  std::this_thread::sleep_for(std::chrono::milliseconds(150));

  // 1. Hybrid GUI (:27460) + 3 dedicated sensor workers (:27461..:27463)
  std::map<std::string, std::string> hybridParams = {
      {"endpoint", guiEp},
      {"sensor_endpoints", w0Ep + " , " + w1Ep + ", " + w2Ep + ", " + w1Ep},
      {"session", session},
      {"role", "authoritative"},
      {"connect_timeout_ms", "2000"}};
  RenderEngine *eng = rendering::engine("remote", hybridParams);
  ASSERT_NE(nullptr, eng);
  EXPECT_EQ(1u, guiSrv.handshakeCount.load());
  EXPECT_EQ(1u, w0Srv.handshakeCount.load());
  EXPECT_EQ(1u, w1Srv.handshakeCount.load());
  EXPECT_EQ(1u, w2Srv.handshakeCount.load());

  auto scene = eng->CreateScene("mw_hybrid_scene");
  ASSERT_NE(nullptr, scene);
  auto sceneIface =
      std::dynamic_pointer_cast<remote::RemoteSceneInterface>(scene);
  ASSERT_NE(nullptr, sceneIface);

  // Create world visual + 1 GUI viewport camera + 5 sensors (incl. companion
  // seg_cam_rgbCamera which MUST land on the same worker as seg_cam!)
  auto linkVis = scene->CreateVisual("robot_link");
  linkVis->AddGeometry(scene->CreateBox());
  scene->RootVisual()->AddChild(linkVis);

  auto guiCam = scene->CreateCamera("gui_viewport");
  guiCam->SetImageWidth(w);
  guiCam->SetImageHeight(h);
  auto guiVp = std::dynamic_pointer_cast<remote::RemoteViewportInterface>(guiCam);
  ASSERT_NE(nullptr, guiVp);
  guiVp->SetViewportEnabled(true);
  scene->RootVisual()->AddChild(guiCam);

  auto frontCam = scene->CreateCamera("front_cam");
  frontCam->SetImageWidth(w);
  frontCam->SetImageHeight(h);
  frontCam->SetImageFormat(PF_R8G8B8);
  linkVis->AddChild(frontCam);

  auto rgbdCam = scene->CreateDepthCamera("rgbd_cam");
  rgbdCam->SetImageWidth(w);
  rgbdCam->SetImageHeight(h);
  linkVis->AddChild(rgbdCam);

  auto lidar = scene->CreateGpuRays("gpu_lidar");
  lidar->SetRayCount(lidarW);
  lidar->SetVerticalRayCount(lidarH);
  linkVis->AddChild(lidar);

  auto segCam = scene->CreateSegmentationCamera("seg_cam");
  segCam->SetImageWidth(w);
  segCam->SetImageHeight(h);
  segCam->EnableColoredMap(true);
  linkVis->AddChild(segCam);

  auto segRgb = scene->CreateCamera("seg_cam_rgbCamera");
  segRgb->SetImageWidth(w);
  segRgb->SetImageHeight(h);
  segRgb->SetImageFormat(PF_R8G8B8);
  linkVis->AddChild(segRgb);

  // Flush initial scene deltas and verify fanout + scoped SensorUpserts
  scene->PreRender();

  // Wait briefly for Zenoh pub delivery on all 4 endpoints
  for (int i = 0; i < 40; ++i)
  {
    if (guiSrv.deltaBatchCount.load() >= 1u &&
        w0Srv.deltaBatchCount.load() >= 1u &&
        w1Srv.deltaBatchCount.load() >= 1u &&
        w2Srv.deltaBatchCount.load() >= 1u)
    {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  // Verify deterministic round-robin + companion _rgbCamera grouping via the
  // exact SensorUpserts received by each worker and GUI server:
  //   guiSrv:  robot_link + gui_viewport ONLY (zero non-viewport sensors!)
  //   worker0: robot_link + front_cam + seg_cam + seg_cam_rgbCamera
  //   worker1: robot_link + rgbd_cam
  //   worker2: robot_link + gpu_lidar
  {
    std::lock_guard<std::mutex> lk(guiSrv.mtx);
    EXPECT_EQ(1u, guiSrv.seenNodes.count("robot_link"));
    EXPECT_EQ(1u, guiSrv.seenSensors.count("gui_viewport"));
    EXPECT_EQ(0u, guiSrv.seenSensors.count("front_cam"));
    EXPECT_EQ(0u, guiSrv.seenSensors.count("rgbd_cam"));
    EXPECT_EQ(0u, guiSrv.seenSensors.count("gpu_lidar"));
    EXPECT_EQ(0u, guiSrv.seenSensors.count("seg_cam"));
    EXPECT_EQ(0u, guiSrv.seenSensors.count("seg_cam_rgbCamera"));
  }
  {
    std::lock_guard<std::mutex> lk(w0Srv.mtx);
    EXPECT_EQ(1u, w0Srv.seenNodes.count("robot_link"));
    EXPECT_EQ(0u, w0Srv.seenSensors.count("gui_viewport"));
    EXPECT_EQ(1u, w0Srv.seenSensors.count("front_cam"));
    EXPECT_EQ(1u, w0Srv.seenSensors.count("seg_cam"));
    EXPECT_EQ(1u, w0Srv.seenSensors.count("seg_cam_rgbCamera"));
    EXPECT_EQ(0u, w0Srv.seenSensors.count("rgbd_cam"));
    EXPECT_EQ(0u, w0Srv.seenSensors.count("gpu_lidar"));
  }
  {
    std::lock_guard<std::mutex> lk(w1Srv.mtx);
    EXPECT_EQ(1u, w1Srv.seenNodes.count("robot_link"));
    EXPECT_EQ(1u, w1Srv.seenSensors.count("rgbd_cam"));
    EXPECT_EQ(1u, w1Srv.seenSensors.size());
  }
  {
    std::lock_guard<std::mutex> lk(w2Srv.mtx);
    EXPECT_EQ(1u, w2Srv.seenNodes.count("robot_link"));
    EXPECT_EQ(1u, w2Srv.seenSensors.count("gpu_lidar"));
    EXPECT_EQ(1u, w2Srv.seenSensors.size());
  }

  // Move robot_link and verify world transform fans out to ALL 4 endpoints
  linkVis->SetLocalPosition(2.0, 3.0, 4.0);
  scene->PreRender();
  for (int i = 0; i < 40; ++i)
  {
    if (guiSrv.deltaBatchCount.load() >= 2u &&
        w0Srv.deltaBatchCount.load() >= 2u &&
        w1Srv.deltaBatchCount.load() >= 2u &&
        w2Srv.deltaBatchCount.load() >= 2u)
    {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  for (auto *srv : {&guiSrv, &w0Srv, &w1Srv, &w2Srv})
  {
    std::lock_guard<std::mutex> lk(srv->mtx);
    bool sawMove = false;
    for (const auto &tu : srv->seenTransforms)
    {
      if (tu.node_id == static_cast<uint64_t>(linkVis->Id()) &&
          std::abs(tu.local_pose.px - 2.0) < 1e-5)
      {
        sawMove = true;
        break;
      }
    }
    EXPECT_TRUE(sawMove) << "Missing robot_link transform on " << srv->backendName;
  }

  // Parallel ExecuteSensorBatch across all 3 workers (each sleeps 50 ms)
  const auto t0 = std::chrono::steady_clock::now();
  ASSERT_TRUE(sceneIface->ExecuteSensorBatch(
      std::chrono::milliseconds(33),
      {"front_cam", "rgbd_cam", "gpu_lidar", "seg_cam", "seg_cam_rgbCamera"}));
  const auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
      std::chrono::steady_clock::now() - t0).count();

  // Prove genuine parallelism: 3x50ms = 150ms serial vs ~55ms parallel,
  // and at least 2 workers (typically all 3) overlapped in flight.
  EXPECT_GE(maxInFlightWorkers.load(), 2);
  EXPECT_LT(elapsedMs, 130);
  EXPECT_EQ(0u, guiSrv.sensorRpcCount.load());
  EXPECT_EQ(1u, w0Srv.sensorRpcCount.load());
  EXPECT_EQ(1u, w1Srv.sensorRpcCount.load());
  EXPECT_EQ(1u, w2Srv.sensorRpcCount.load());

  // Verify each sensor received its worker's distinct zero-copy buffer data
  // despite every worker using pool_id = 1!
  Image frontImg = frontCam->CreateImage();
  frontCam->Copy(frontImg);
  const uint8_t expectedFront =
      static_cast<uint8_t>(100u + 1u * 10u + (frontCam->Id() % 7u));
  EXPECT_EQ(expectedFront, frontImg.Data<unsigned char>()[0]);

  ASSERT_NE(nullptr, rgbdCam->DepthData());
  EXPECT_FLOAT_EQ(5.5f, rgbdCam->DepthData()[0]);  // 3.5 + workerTag(2)

  ASSERT_NE(nullptr, lidar->Data());
  EXPECT_FLOAT_EQ(5.0f, lidar->Data()[0]);  // 2.0 + workerTag(3)

  auto frontBuf =
      std::dynamic_pointer_cast<remote::RemoteSensorBufferInterface>(frontCam);
  auto rgbdBuf =
      std::dynamic_pointer_cast<remote::RemoteSensorBufferInterface>(rgbdCam);
  auto lidarBuf =
      std::dynamic_pointer_cast<remote::RemoteSensorBufferInterface>(lidar);
  ASSERT_NE(nullptr, frontBuf);
  ASSERT_NE(nullptr, rgbdBuf);
  ASSERT_NE(nullptr, lidarBuf);
  EXPECT_TRUE(frontBuf->HasExternalBuffer(remote::SensorPlane::Rgb));
  EXPECT_TRUE(rgbdBuf->HasExternalBuffer(remote::SensorPlane::Depth));
  EXPECT_TRUE(lidarBuf->HasExternalBuffer(remote::SensorPlane::Depth));

  // Direct unbatched single-sensor call routes to worker1 (never GUI!)
  rgbdCam->PostRender();
  rgbdCam->Render();
  EXPECT_EQ(0u, guiSrv.sensorRpcCount.load());
  EXPECT_EQ(2u, w1Srv.sensorRpcCount.load());

  frontBuf.reset();
  rgbdBuf.reset();
  lidarBuf.reset();
  segRgb.reset();
  segCam.reset();
  lidar.reset();
  rgbdCam.reset();
  frontCam.reset();
  guiVp.reset();
  guiCam.reset();
  linkVis.reset();
  sceneIface.reset();
  eng->DestroyScene(scene);
  scene.reset();
  rendering::unloadEngine("remote");

  // 2. Headless primary-reuse mode (endpoint == worker[0]): verify primary
  //    does NOT receive duplicate SceneDeltaBatches and does NOT open a second
  //    handshake to w0.
  const uint32_t w0Before = w0Srv.deltaBatchCount.load();
  const uint32_t w1Before = w1Srv.deltaBatchCount.load();
  const uint32_t w0HsHeadlessBefore = w0Srv.handshakeCount.load();
  const uint32_t w1HsHeadlessBefore = w1Srv.handshakeCount.load();
  std::map<std::string, std::string> headlessParams = {
      {"endpoint", w0Ep},
      {"sensor_endpoints", w0Ep + "," + w1Ep},
      {"session", session},
      {"role", "authoritative"},
      {"connect_timeout_ms", "2000"}};
  eng = rendering::engine("remote", headlessParams);
  ASSERT_NE(nullptr, eng);
  EXPECT_EQ(w0HsHeadlessBefore + 1u, w0Srv.handshakeCount.load());
  EXPECT_EQ(w1HsHeadlessBefore + 1u, w1Srv.handshakeCount.load());

  scene = eng->CreateScene("mw_headless_scene");
  ASSERT_NE(nullptr, scene);
  auto boxVis = scene->CreateVisual("headless_box");
  boxVis->AddGeometry(scene->CreateBox());
  scene->RootVisual()->AddChild(boxVis);
  scene->PreRender();
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  EXPECT_EQ(w0Before + 1u, w0Srv.deltaBatchCount.load());
  EXPECT_EQ(w1Before + 1u, w1Srv.deltaBatchCount.load());

  boxVis.reset();
  eng->DestroyScene(scene);
  scene.reset();
  rendering::unloadEngine("remote");

  // 3. GUI OverlayClient / winID protection: even when
  //    GZ_RENDERING_REMOTE_SENSOR_ENDPOINTS is exported in env, a MinimalScene
  //    GUI client (role=auto + winID) MUST NOT connect to sensor workers!
  const uint32_t w0HsBefore = w0Srv.handshakeCount.load();
  const uint32_t w1HsBefore = w1Srv.handshakeCount.load();
  const std::string envVal = w0Ep + "," + w1Ep;
#ifdef _WIN32
  _putenv_s("GZ_RENDERING_REMOTE_SENSOR_ENDPOINTS", envVal.c_str());
#else
  ::setenv("GZ_RENDERING_REMOTE_SENSOR_ENDPOINTS", envVal.c_str(), 1);
#endif
  std::map<std::string, std::string> guiClientParams = {
      {"endpoint", guiEp},
      {"session", session},
      {"role", "auto"},
      {"winID", "12345"},
      {"connect_timeout_ms", "2000"}};
  eng = rendering::engine("remote", guiClientParams);
  ASSERT_NE(nullptr, eng);
  EXPECT_EQ(w0HsBefore, w0Srv.handshakeCount.load());
  EXPECT_EQ(w1HsBefore, w1Srv.handshakeCount.load());
  rendering::unloadEngine("remote");
#ifdef _WIN32
  _putenv_s("GZ_RENDERING_REMOTE_SENSOR_ENDPOINTS", "");
#else
  ::unsetenv("GZ_RENDERING_REMOTE_SENSOR_ENDPOINTS");
#endif

  w2Srv.pool.Close(true);
  w1Srv.pool.Close(true);
  w0Srv.pool.Close(true);
  w2Srv.transport.Close();
  w1Srv.transport.Close();
  w0Srv.transport.Close();
  guiSrv.transport.Close();
}
