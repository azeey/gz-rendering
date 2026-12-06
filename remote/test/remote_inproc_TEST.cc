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
#include <cstring>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "gz/rendering/Camera.hh"
#include "gz/rendering/Image.hh"
#include "gz/rendering/PixelFormat.hh"
#include "gz/rendering/RenderEngine.hh"
#include "gz/rendering/RenderingIface.hh"
#include "gz/rendering/Scene.hh"
#include "gz/rendering/remote/EmbeddedBackendApi.h"
#include "gz/rendering/remote/InProcBus.hh"
#include "gz/rendering/remote/RemoteProtocol.hh"
#include "gz/rendering/remote/RemoteTransport.hh"
#include "gz/rendering/remote/RemoteViewportInterface.hh"
#include "gz/rendering/remote/SensorBufferRing.hh"

using namespace gz::rendering;
using namespace gz::rendering::remote;

TEST(RemoteInProcTest, EndpointParsingAndProtocolEnums)
{
  EXPECT_EQ(6u, static_cast<uint8_t>(BufferKind::InProcHeap));
  EXPECT_EQ(1u << 3, static_cast<uint32_t>(kTransportInProc));

  const auto zOnly = ParseInProcEndpoint("tcp/127.0.0.1:17447");
  EXPECT_FALSE(zOnly.has_inproc);
  EXPECT_TRUE(zOnly.has_zenoh);
  EXPECT_EQ("tcp/127.0.0.1:17447", zOnly.zenoh_endpoint);

  const auto ipOnly = ParseInProcEndpoint("inproc://default-sw0");
  EXPECT_TRUE(ipOnly.has_inproc);
  EXPECT_FALSE(ipOnly.has_zenoh);
  EXPECT_EQ("default-sw0", ipOnly.inproc_bus);

  const auto dual =
      ParseInProcEndpoint("inproc://sim1+tcp/127.0.0.1:17447");
  EXPECT_TRUE(dual.has_inproc);
  EXPECT_TRUE(dual.has_zenoh);
  EXPECT_EQ("sim1", dual.inproc_bus);
  EXPECT_EQ("tcp/127.0.0.1:17447", dual.zenoh_endpoint);

  const auto empty = ParseInProcEndpoint("inproc://");
  EXPECT_FALSE(empty.has_inproc);
  EXPECT_FALSE(empty.has_zenoh);

  // InProcHeap pool_name parser
  uint64_t pid = 0, sz = 0;
  ASSERT_TRUE(ParseInProcPoolName("inproc:42:65536", pid, sz));
  EXPECT_EQ(42u, pid);
  EXPECT_EQ(65536u, sz);
  EXPECT_FALSE(ParseInProcPoolName("inproc:0:65536", pid, sz));
  EXPECT_FALSE(ParseInProcPoolName("inproc:1:128", pid, sz));
  EXPECT_FALSE(ParseInProcPoolName("sab:0:65536", pid, sz));
  EXPECT_FALSE(ParseInProcPoolName("inproc:1:65536:extra", pid, sz));

  // Wire round-trip of BufferKind::InProcHeap = 6
  SensorBatchResult in;
  in.world_epoch = 2;
  in.batch_seq = 11;
  SensorResultItem item;
  item.sensor_id = 99;
  item.kind = SensorKind::Camera;
  item.width = 64;
  item.height = 48;
  item.output_mask = kSensorOutRgba;
  item.pixel_format = static_cast<uint32_t>(PF_R8G8B8A8);
  item.rgb_buf.kind = BufferKind::InProcHeap;
  item.rgb_buf.pool_id = 3;
  item.rgb_buf.slot_index = 1;
  item.rgb_buf.generation = 2;
  item.rgb_buf.frame_seq = 55;
  item.rgb_buf.byte_offset = 16384u;
  item.rgb_buf.byte_length = 64u * 48u * 4u;
  item.rgb_buf.pool_name = MakeInProcPoolName(77u, 16384u * 5u);
  in.results.push_back(item);

  const auto encoded = Encode(in);
  SensorBatchResult decoded;
  ASSERT_TRUE(Decode(encoded.data(), encoded.size(), decoded));
  ASSERT_EQ(1u, decoded.results.size());
  EXPECT_EQ(BufferKind::InProcHeap, decoded.results[0].rgb_buf.kind);
  EXPECT_EQ("inproc:77:81920", decoded.results[0].rgb_buf.pool_name);
}

TEST(RemoteInProcTest, InProcBusPubSubWildcardRpcAndMultiReply)
{
  const std::string bus = "test_inproc_bus_basic";
  const std::string sess = "s_basic";

  RemoteTransport server;
  ASSERT_TRUE(server.Open("inproc://" + bus, /*_listenMode=*/true));
  EXPECT_TRUE(server.HasInProc());
  EXPECT_FALSE(server.HasZenoh());
  EXPECT_TRUE(server.HasShm());

  RemoteTransport client;
  ASSERT_TRUE(client.Open("inproc://" + bus, /*_listenMode=*/false));
  EXPECT_TRUE(client.HasInProc());
  EXPECT_FALSE(client.HasZenoh());

  // 1. Pub/Sub with exact match & trailing `/*` wildcard
  std::atomic<int> deltaCount{0};
  std::atomic<int> notifyCount{0};
  ASSERT_TRUE(server.DeclareSubscriber(
      topics::SceneDeltaPub(sess),
      [&deltaCount](const uint8_t *_d, size_t _n, bool _isShm)
      {
        SceneDeltaBatch b;
        if (_isShm && Decode(_d, _n, b) && b.seq == 42u)
          deltaCount.fetch_add(1);
      }));

  const uint64_t subId = client.DeclareSubscriberWithId(
      topics::ViewportNotifyWildcard(sess),
      [&notifyCount](const uint8_t *_d, size_t _n, bool)
      {
        ViewportFrameNotify n;
        if (Decode(_d, _n, n) && n.frame_id == 99u)
          notifyCount.fetch_add(1);
      });
  ASSERT_NE(0u, subId);

  auto deltaPub = client.DeclarePublisher(topics::SceneDeltaPub(sess), true);
  ASSERT_NE(nullptr, deltaPub);
  SceneDeltaBatch delta;
  delta.seq = 42u;
  ASSERT_TRUE(deltaPub->Publish(Encode(delta), true));
  EXPECT_EQ(1, deltaCount.load());

  auto notifyPub =
      server.DeclarePublisher(topics::ViewportNotifyPub(sess, 7u), false);
  ASSERT_NE(nullptr, notifyPub);
  ViewportFrameNotify notify;
  notify.camera_id = 7u;
  notify.frame_id = 99u;
  ASSERT_TRUE(notifyPub->Publish(Encode(notify), false));
  EXPECT_EQ(1, notifyCount.load());

  // Unsubscribe stops further delivery cleanly.
  client.UndeclareSubscriber(subId);
  ASSERT_TRUE(notifyPub->Publish(Encode(notify), false));
  EXPECT_EQ(1, notifyCount.load());

  // 2. Single-reply DirectQueryable RPC (verifying DirectReplySink::IsInProc)
  ASSERT_TRUE(server.DeclareDirectQueryable(
      topics::HandshakeQuery(sess),
      [](const uint8_t *_d, size_t _n,
         const RemoteTransport::DirectReplySink &_reply)
      {
        HandshakeRequest req;
        if (!Decode(_d, _n, req))
          return;
        EXPECT_TRUE(_reply.IsInProc());
        HandshakeReply rep;
        rep.accepted = 1;
        rep.client_id = 123;
        rep.backend_name = "inproc-direct";
        _reply.Send(Encode(rep));
      }));

  HandshakeRequest hreq;
  HandshakeReply hrep;
  ASSERT_TRUE(client.CallHandshake(sess, hreq, hrep, 2000));
  EXPECT_EQ(123u, hrep.client_id);
  EXPECT_EQ("inproc-direct", hrep.backend_name);

  // 3. Multi-reply Snapshot Queryable RPC
  ASSERT_TRUE(server.DeclareMultiReplyQueryable(
      topics::SnapshotQuery(sess),
      [](const uint8_t *_d, size_t _n,
         const RemoteTransport::ReplySender &_send)
      {
        SnapshotRequest req;
        if (!Decode(_d, _n, req))
          return;
        for (uint32_t i = 0; i < 3u; ++i)
        {
          SnapshotChunk c;
          c.world_epoch = 5;
          c.chunk_index = i;
          c.total_chunks = 3u;
          c.batch.seq = i + 1u;
          _send(Encode(c));
        }
      }));

  SnapshotRequest sreq;
  std::vector<SnapshotChunk> chunks;
  ASSERT_TRUE(client.CallSnapshot(sess, sreq, chunks, 2000));
  ASSERT_EQ(3u, chunks.size());
  EXPECT_EQ(0u, chunks[0].chunk_index);
  EXPECT_EQ(2u, chunks[2].chunk_index);

  client.Close();
  server.Close();
}

TEST(RemoteInProcTest, DualHomedInProcPlusZenohServesLocalAndExternalClients)
{
  const std::string bus = "test_dual_homed_bus";
  const std::string zenohEp = "tcp/127.0.0.1:18491";
  const std::string sess = "s_dual";

  RemoteTransport server;
  ASSERT_TRUE(server.Open("inproc://" + bus + "+" + zenohEp,
                          /*_listenMode=*/true, 0u));
  EXPECT_TRUE(server.HasInProc());
  EXPECT_TRUE(server.HasZenoh());

  std::atomic<int> inprocRpcs{0};
  std::atomic<int> zenohRpcs{0};
  std::atomic<int> deltasReceived{0};

  ASSERT_TRUE(server.DeclareSubscriber(
      topics::SceneDeltaPub(sess),
      [&deltasReceived](const uint8_t *_d, size_t _n, bool)
      {
        SceneDeltaBatch b;
        if (Decode(_d, _n, b))
          deltasReceived.fetch_add(1);
      }));

  ASSERT_TRUE(server.DeclareDirectQueryable(
      topics::HandshakeQuery(sess),
      [&inprocRpcs, &zenohRpcs](
          const uint8_t *_d, size_t _n,
          const RemoteTransport::DirectReplySink &_reply)
      {
        HandshakeRequest req;
        if (!Decode(_d, _n, req))
          return;
        if (_reply.IsInProc())
          inprocRpcs.fetch_add(1);
        else
          zenohRpcs.fetch_add(1);
        HandshakeReply rep;
        rep.accepted = 1;
        rep.client_id = _reply.IsInProc() ? 10u : 20u;
        rep.supported_transports =
            kTransportShm | (_reply.IsInProc() ? kTransportInProc : 0u);
        rep.backend_name = _reply.IsInProc() ? "via-inproc" : "via-zenoh";
        _reply.Send(Encode(rep));
      }));

  // 1. Local in-process client connects over inproc://
  RemoteTransport localClient;
  ASSERT_TRUE(localClient.Open("inproc://" + bus, /*_listenMode=*/false));
  HandshakeRequest lreq;
  lreq.supported_transports = kTransportShm | kTransportInProc;
  HandshakeReply lrep;
  ASSERT_TRUE(localClient.CallHandshake(sess, lreq, lrep, 2000));
  EXPECT_EQ(10u, lrep.client_id);
  EXPECT_EQ("via-inproc", lrep.backend_name);

  // 2. External Zenoh client connects over tcp/...
  RemoteTransport extClient;
  ASSERT_TRUE(extClient.Open(zenohEp, /*_listenMode=*/false, 0u));
  HandshakeRequest ereq;
  ereq.supported_transports = kTransportShm;
  HandshakeReply erep;
  bool extOk = false;
  for (int attempt = 0; attempt < 20 && !extOk; ++attempt)
  {
    extOk = extClient.CallHandshake(sess, ereq, erep, 500);
    if (!extOk)
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  ASSERT_TRUE(extOk);
  EXPECT_EQ(20u, erep.client_id);
  EXPECT_EQ("via-zenoh", erep.backend_name);

  // Both local and external pub reach the same dual-homed server subscriber.
  auto localPub = localClient.DeclarePublisher(topics::SceneDeltaPub(sess));
  auto extPub = extClient.DeclarePublisher(topics::SceneDeltaPub(sess));
  ASSERT_NE(nullptr, localPub);
  ASSERT_NE(nullptr, extPub);
  SceneDeltaBatch d;
  d.seq = 1;
  ASSERT_TRUE(localPub->Publish(Encode(d)));
  d.seq = 2;
  ASSERT_TRUE(extPub->Publish(Encode(d)));

  for (int i = 0; i < 40 && deltasReceived.load() < 2; ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(25));

  EXPECT_EQ(1, inprocRpcs.load());
  EXPECT_EQ(1, zenohRpcs.load());
  EXPECT_GE(deltasReceived.load(), 2);

  extClient.Close();
  localClient.Close();
  server.Close();
}

TEST(RemoteInProcTest, InProcHeapPoolAlignmentRefCountAndDekkerStress)
{
  const gz_inproc_api_t *api = gz_rendering_inproc_get_api();
  ASSERT_NE(nullptr, api);
  EXPECT_EQ(GZ_INPROC_API_VERSION, api->api_version);

  // 1. Verify 16 KiB alignment & lifetime safety when writer closes while
  //    reader still holds a retained reference!
  constexpr uint32_t kW = 64u;
  constexpr uint32_t kH = 32u;
  constexpr uint64_t kRgbBytes = kW * kH * 4u;
  constexpr uint64_t kDepthOff = AlignSensorPlaneOffset(kRgbBytes);
  constexpr uint64_t kDepthBytes = kW * kH * 4u;

  auto writer = std::make_unique<SensorBufferPoolWriter>();
  ASSERT_TRUE(writer->Create(
      11u, kDepthOff + kDepthBytes, "", 1u, BufferKind::InProcHeap, api));
  EXPECT_EQ(BufferKind::InProcHeap, writer->Kind());
  EXPECT_EQ(0u, reinterpret_cast<uintptr_t>(writer->BasePtr()) %
                    GZ_INPROC_POOL_ALIGNMENT);
  EXPECT_EQ(0u, writer->MappedBytes() % GZ_INPROC_POOL_ALIGNMENT);
  const uint64_t ipPoolId = writer->InProcPoolId();
  EXPECT_NE(0u, ipPoolId);

  uint32_t initSlot = 0;
  uint8_t *slotPtr = writer->BeginWrite(initSlot);
  ASSERT_NE(nullptr, slotPtr);
  EXPECT_EQ(0u, reinterpret_cast<uintptr_t>(slotPtr) %
                    GZ_INPROC_POOL_ALIGNMENT);
  std::memset(slotPtr, 0x3C, kRgbBytes);
  const uint64_t initSeq = writer->EndWrite(initSlot, 1u);
  const auto initDesc = writer->MakeDescriptor(
      initSlot, initSeq, 0u, kRgbBytes, kW, kH, kW * 4u,
      static_cast<uint32_t>(PF_R8G8B8A8));

  SensorBufferPoolCache cache;
  auto reader = cache.GetOrOpen(initDesc);
  ASSERT_NE(nullptr, reader);
  EXPECT_EQ(BufferKind::InProcHeap, reader->Kind());

  SensorBufferView view;
  ASSERT_TRUE(reader->AcquireSlot(initDesc, view));
  // Destroy the writer while reader still holds its ref-counted pool + pin!
  writer.reset();
  // Memory MUST remain valid and untouched until reader closes!
  EXPECT_EQ(0x3Cu, view.data[0]);
  EXPECT_EQ(0x3Cu, view.data[kRgbBytes - 1u]);
  reader->ReleaseSlot(view.slot_index);
  reader.reset();
  cache.Clear();

  // Confirm pool was actually freed when refcount dropped to 0.
  void *probePtr = nullptr;
  size_t probeBytes = 0;
  EXPECT_EQ(0, api->retain_inproc_pool(ipPoolId, &probePtr, &probeBytes));

  // 2. Concurrent multi-plane RGB + Depth Dekker zero-tear stress test
  SensorBufferPoolWriter stressWriter;
  ASSERT_TRUE(stressWriter.Create(
      12u, kDepthOff + kDepthBytes, "", 1u, BufferKind::InProcHeap, api));

  std::mutex descMtx;
  ExternalBufferDescriptor latestRgb;
  ExternalBufferDescriptor latestDepth;
  std::atomic<bool> writerDone{false};
  std::atomic<uint32_t> tornReads{0};
  std::atomic<uint32_t> verifiedFrames{0};
  constexpr uint32_t kTotalFrames = 1500u;

  std::thread producer([&]()
  {
    for (uint32_t f = 1u; f <= kTotalFrames; ++f)
    {
      uint32_t s = 0;
      uint8_t *base = stressWriter.BeginWrite(s);
      if (!base)
        continue;
      const uint8_t tag = static_cast<uint8_t>((f * 13u + 5u) & 0xFFu);
      std::memset(base, tag, kRgbBytes);
      float *dp = reinterpret_cast<float *>(base + kDepthOff);
      const float dval = static_cast<float>(f) * 0.5f;
      for (uint32_t i = 0; i < kW * kH; ++i)
        dp[i] = dval;
      const uint64_t seq = stressWriter.EndWrite(s, f);
      const auto dRgb = stressWriter.MakeDescriptor(
          s, seq, 0u, kRgbBytes, kW, kH, kW * 4u,
          static_cast<uint32_t>(PF_R8G8B8A8));
      const auto dDepth = stressWriter.MakeDescriptor(
          s, seq, kDepthOff, kDepthBytes, kW, kH, kW * 4u,
          static_cast<uint32_t>(PF_FLOAT32_R));
      std::lock_guard<std::mutex> lk(descMtx);
      latestRgb = dRgb;
      latestDepth = dDepth;
    }
    writerDone.store(true, std::memory_order_release);
  });

  while (!writerDone.load(std::memory_order_acquire) ||
         verifiedFrames.load() == 0u)
  {
    ExternalBufferDescriptor dRgb, dDepth;
    {
      std::lock_guard<std::mutex> lk(descMtx);
      dRgb = latestRgb;
      dDepth = latestDepth;
    }
    if (!dRgb.IsExternal())
    {
      std::this_thread::yield();
      continue;
    }
    auto rdr = cache.GetOrOpen(dRgb);
    ASSERT_NE(nullptr, rdr);
    SensorBufferView rv, dv;
    if (rdr->AcquireSlot(dRgb, rv))
    {
      if (rdr->AcquireSlot(dDepth, dv))
      {
        const uint8_t wantTag =
            static_cast<uint8_t>((dRgb.frame_seq * 13u + 5u) & 0xFFu);
        const float wantDepth = static_cast<float>(dDepth.frame_seq) * 0.5f;
        bool ok = true;
        for (size_t i = 0; i < kRgbBytes; i += 64u)
        {
          if (rv.data[i] != wantTag)
          {
            ok = false;
            break;
          }
        }
        const float *dp = reinterpret_cast<const float *>(dv.data);
        for (uint32_t i = 0; i < kW * kH; i += 32u)
        {
          if (std::abs(dp[i] - wantDepth) > 1e-6f)
          {
            ok = false;
            break;
          }
        }
        if (!ok)
          tornReads.fetch_add(1u);
        else
          verifiedFrames.fetch_add(1u);
        rdr->ReleaseSlot(dv.slot_index);
      }
      rdr->ReleaseSlot(rv.slot_index);
    }
  }

  producer.join();
  EXPECT_EQ(0u, tornReads.load());
  EXPECT_GT(verifiedFrames.load(), 0u);
  EXPECT_EQ(0u, stressWriter.Header()->overwrite_count.load());
}

#ifdef GZ_MOCK_EMBEDDED_BACKEND_LIB
TEST(RemoteInProcTest, EmbeddedBackendLoaderMultiWorkerAndDualHomedLifecycle)
{
  const std::string extEp = "tcp/127.0.0.1:18493";
  const std::string sess = "embedded_mock_sess";

  std::map<std::string, std::string> params;
  params["session"] = sess;
  params["role"] = "authoritative";
  params["embedded_backend"] = "mock";
  params["embedded_backend_lib"] = GZ_MOCK_EMBEDDED_BACKEND_LIB;
  params["embedded_quality"] = "ultra";
  params["embedded_sensor_workers"] = "2";
  params["embedded_sensor_quality"] = "low";
  params["embedded_external_endpoint"] = extEp;

  RenderEngine *eng = engine("remote", params);
  ASSERT_NE(nullptr, eng);
  EXPECT_EQ(GraphicsAPI::REMOTE, eng->GraphicsAPI());

  ScenePtr scene = eng->CreateScene("embedded_scene");
  ASSERT_NE(nullptr, scene);

  // Create 2 cameras: sharded round-robin across embedded sw0 (tag=100) and
  // sw1 (tag=117), reading back zero-copy BufferKind::InProcHeap (= 6) planes!
  CameraPtr cam0 = scene->CreateCamera("cam0");
  cam0->SetImageWidth(16);
  cam0->SetImageHeight(16);
  cam0->SetImageFormat(PF_R8G8B8A8);
  scene->RootVisual()->AddChild(cam0);

  CameraPtr cam1 = scene->CreateCamera("cam1");
  cam1->SetImageWidth(16);
  cam1->SetImageHeight(16);
  cam1->SetImageFormat(PF_R8G8B8A8);
  scene->RootVisual()->AddChild(cam1);

  scene->PreRender();
  cam0->Update();
  cam1->Update();

  Image img0 = cam0->CreateImage();
  Image img1 = cam1->CreateImage();
  cam0->Copy(img0);
  cam1->Copy(img1);

  EXPECT_EQ(100u, img0.Data<uint8_t>()[0]);
  EXPECT_EQ(117u, img1.Data<uint8_t>()[0]);

  auto extBuf0 = std::dynamic_pointer_cast<RemoteSensorBufferInterface>(cam0);
  ASSERT_NE(nullptr, extBuf0);
  RemoteSensorBufferLease lease0;
  ASSERT_TRUE(extBuf0->LatestExternalBuffer(SensorPlane::Rgb, lease0));
  EXPECT_EQ(BufferKind::InProcHeap, lease0.Kind());
  EXPECT_EQ(100u, lease0.Data()[0]);
  lease0.Release();

  // Verify external Zenoh client can simultaneously reach the dual-homed
  // primary embedded renderer on extEp and see authoritative_present == 1!
  RemoteTransport extGui;
  ASSERT_TRUE(extGui.Open(extEp, /*_listenMode=*/false, 0u));
  HandshakeRequest greq;
  greq.role = ClientRole::OverlayClient;
  HandshakeReply grep;
  bool guiOk = false;
  for (int i = 0; i < 20 && !guiOk; ++i)
  {
    guiOk = extGui.CallHandshake(sess, greq, grep, 500);
    if (!guiOk)
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
  }
  ASSERT_TRUE(guiOk);
  EXPECT_EQ(1u, grep.authoritative_present);
  // embedded_gi was unset -> "gi" key MUST be omitted so quality=ultra keeps
  // its default GI (no "-gi0" or "-gi1" suffix).
  EXPECT_EQ("mock-embedded-ultra-primary", grep.backend_name);
  extGui.Close();

  // Cleanly destroy & unload engine (stops sw1, sw0, then primary, joining
  // all 3 background threads cleanly).
  eng->DestroyScene(scene);
  scene.reset();
  ASSERT_TRUE(unloadEngine("remote"));

  // Explicit embedded_gi="false" MUST emit "gi":false in config_json.
  {
    std::map<std::string, std::string> giParams;
    giParams["session"] = "embedded_gi_explicit_sess";
    giParams["role"] = "authoritative";
    giParams["embedded_backend"] = "mock";
    giParams["embedded_backend_lib"] = GZ_MOCK_EMBEDDED_BACKEND_LIB;
    giParams["embedded_quality"] = "ultra";
    giParams["embedded_gi"] = "false";
    giParams["embedded_tonemap_lut"] = "agx.ktx2";
    giParams["embedded_external_endpoint"] = "tcp/127.0.0.1:18494";

    RenderEngine *giEng = engine("remote", giParams);
    ASSERT_NE(nullptr, giEng);

    RemoteTransport extCheck;
    ASSERT_TRUE(extCheck.Open("tcp/127.0.0.1:18494", /*_listenMode=*/false, 0u));
    HandshakeRequest req;
    req.role = ClientRole::OverlayClient;
    HandshakeReply rep;
    bool ok = false;
    for (int i = 0; i < 20 && !ok; ++i)
    {
      ok = extCheck.CallHandshake("embedded_gi_explicit_sess", req, rep, 500);
      if (!ok)
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    ASSERT_TRUE(ok);
    EXPECT_EQ("mock-embedded-ultra-primary-gi0-lut:agx.ktx2", rep.backend_name);
    extCheck.Close();
    ASSERT_TRUE(unloadEngine("remote"));
  }
}

TEST(RemoteInProcTest, GuiWinIdInheritingEmbeddedEnvProbesExternalAndSkipsWorkers)
{
  // RAII helper to set & restore env vars cleanly.
  struct ScopedEnv
  {
    std::string key;
    std::string prev;
    bool hadPrev = false;
    ScopedEnv(const char *_k, const char *_v) : key(_k)
    {
      if (const char *old = std::getenv(_k))
      {
        hadPrev = true;
        prev = old;
      }
      if (_v)
        setenv(_k, _v, 1);
      else
        unsetenv(_k);
    }
    ~ScopedEnv()
    {
      if (hadPrev)
        setenv(key.c_str(), prev.c_str(), 1);
      else
        unsetenv(key.c_str());
    }
  };

  // 1. Missing embedded backend lib MUST fail cleanly without double-dlerror
  //    SIGSEGV!
  {
    std::map<std::string, std::string> badParams;
    badParams["session"] = "missing_lib_sess";
    badParams["embedded_backend"] = "nonexistent_backend_xyz";
    badParams["embedded_backend_lib"] = "/nonexistent/path/libnope.dylib";
    badParams["connect_timeout_ms"] = "50";
    RenderEngine *badEng = engine("remote", badParams);
    ASSERT_NE(nullptr, badEng);
    ASSERT_TRUE(unloadEngine("remote"));
  }

  // 2. Child GUI (winID set, role="auto") inheriting embedded backend +
  //    sensor_workers=3 + external_endpoint while an authoritative server is
  //    already listening MUST attach via external probe as OverlayClient with
  //    ZERO duplicate embedded engines or sensor workers.
  const std::string extEp = "tcp/127.0.0.1:18495";
  const std::string sess = "gui_probe_sess";
  RemoteTransport mockAuthServer;
  ASSERT_TRUE(mockAuthServer.Open(extEp, /*_listenMode=*/true, 0u));
  std::atomic<int> guiHandshakes{0};
  ASSERT_TRUE(mockAuthServer.DeclareDirectQueryable(
      topics::HandshakeQuery(sess),
      [&guiHandshakes](const uint8_t *_d, size_t _n,
                       const RemoteTransport::DirectReplySink &_reply)
      {
        HandshakeRequest req;
        if (!Decode(_d, _n, req))
          return;
        guiHandshakes.fetch_add(1);
        HandshakeReply rep;
        rep.accepted = 1;
        rep.client_id = 88;
        rep.world_epoch = 1;
        rep.authoritative_present = 1;
        rep.backend_name = "existing-auth-server";
        _reply.Send(Encode(rep));
      }));
  ASSERT_TRUE(mockAuthServer.DeclareSubscriber(
      topics::ClientDisconnectPub(sess),
      [](const uint8_t *, size_t, bool) {}));

  {
    ScopedEnv e0("GZ_RENDERING_REMOTE_ENDPOINT", ("inproc://" + sess).c_str());
    ScopedEnv e1("GZ_RENDERING_EMBEDDED_BACKEND", "mock");
    ScopedEnv e2("GZ_RENDERING_EMBEDDED_BACKEND_LIB",
                 GZ_MOCK_EMBEDDED_BACKEND_LIB);
    ScopedEnv e3("GZ_RENDERING_EMBEDDED_SENSOR_WORKERS", "3");
    ScopedEnv e4("GZ_RENDERING_EMBEDDED_EXTERNAL_ENDPOINT", extEp.c_str());
    ScopedEnv e5("GZ_RENDERING_EMBEDDED_PROBE_MS", "1000");

    std::map<std::string, std::string> guiParams;
    guiParams["winID"] = "99999";
    guiParams["role"] = "auto";
    guiParams["session"] = sess;

    RenderEngine *guiEng = engine("remote", guiParams);
    ASSERT_NE(nullptr, guiEng);
    ScenePtr guiScene = guiEng->CreateScene("gui_scene");
    ASSERT_NE(nullptr, guiScene);
    auto rScene = std::dynamic_pointer_cast<RemoteSceneInterface>(guiScene);
    ASSERT_NE(nullptr, rScene);
    EXPECT_TRUE(rScene->IsOverlayClient());
    EXPECT_GE(guiHandshakes.load(), 1);

    guiEng->DestroyScene(guiScene);
    guiScene.reset();
    ASSERT_TRUE(unloadEngine("remote"));
  }
  mockAuthServer.Close();

  // 3. Child GUI (winID set, role="auto") inheriting embedded backend +
  //    sensor_workers=3 when NO server is listening MUST fall back cleanly to
  //    1 GUI-local embedded primary (with 0 sensor workers -> camera renders
  //    from primary tag=55, NOT worker tag=100!).
  {
    ScopedEnv e0("GZ_RENDERING_REMOTE_ENDPOINT", "inproc://gui_fallback_sess");
    ScopedEnv e1("GZ_RENDERING_EMBEDDED_BACKEND", "mock");
    ScopedEnv e2("GZ_RENDERING_EMBEDDED_BACKEND_LIB",
                 GZ_MOCK_EMBEDDED_BACKEND_LIB);
    ScopedEnv e3("GZ_RENDERING_EMBEDDED_SENSOR_WORKERS", "3");
    ScopedEnv e4("GZ_RENDERING_EMBEDDED_EXTERNAL_ENDPOINT",
                 "tcp/127.0.0.1:18497");
    ScopedEnv e5("GZ_RENDERING_EMBEDDED_PROBE_MS", "200");

    std::map<std::string, std::string> guiParams;
    guiParams["winID"] = "88888";
    guiParams["role"] = "auto";
    guiParams["session"] = "gui_fallback_sess";

    RenderEngine *guiEng = engine("remote", guiParams);
    ASSERT_NE(nullptr, guiEng);
    ScenePtr guiScene = guiEng->CreateScene("gui_fallback_scene");
    ASSERT_NE(nullptr, guiScene);
    auto rScene = std::dynamic_pointer_cast<RemoteSceneInterface>(guiScene);
    ASSERT_NE(nullptr, rScene);
    EXPECT_FALSE(rScene->IsOverlayClient());

    CameraPtr cam = guiScene->CreateCamera("gui_cam");
    cam->SetImageWidth(16);
    cam->SetImageHeight(16);
    cam->SetImageFormat(PF_R8G8B8A8);
    guiScene->RootVisual()->AddChild(cam);
    guiScene->PreRender();
    cam->Update();
    Image img = cam->CreateImage();
    cam->Copy(img);
    // Primary mock backend fills 55 (sensor workers would fill 100/117/134).
    EXPECT_EQ(55u, img.Data<uint8_t>()[0]);

    guiEng->DestroyScene(guiScene);
    guiScene.reset();
    ASSERT_TRUE(unloadEngine("remote"));
  }
}
#endif
