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
#include <cstdint>
#include <cstring>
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
#include "gz/rendering/remote/RemoteProtocol.hh"
#include "gz/rendering/remote/RemoteTransport.hh"
#include "gz/rendering/remote/RemoteViewportInterface.hh"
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
