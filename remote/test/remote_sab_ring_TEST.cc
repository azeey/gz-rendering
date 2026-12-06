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
#include <string>
#include <thread>
#include <vector>

#include "gz/rendering/PixelFormat.hh"
#include "gz/rendering/remote/RemoteProtocol.hh"
#include "gz/rendering/remote/SabControlRing.hh"
#include "gz/rendering/remote/SensorBufferRing.hh"

using namespace gz::rendering::remote;
using namespace gz::rendering::remote::sab;

namespace
{
  struct ScopedNativeSabSlab
  {
    ScopedNativeSabSlab(uint8_t *_base, size_t _bytes)
    {
      SetNativeSabSensorPoolSlab(_base, _bytes);
    }
    ~ScopedNativeSabSlab()
    {
      SetNativeSabSensorPoolSlab(nullptr, 0);
    }
  };
}  // namespace

TEST(RemoteSabRingTest, ProtocolBufferKindAndDescriptorRoundTrip)
{
  EXPECT_EQ(0u, static_cast<uint8_t>(BufferKind::InlineCpu));
  EXPECT_EQ(1u, static_cast<uint8_t>(BufferKind::PosixShmRing));
  EXPECT_EQ(2u, static_cast<uint8_t>(BufferKind::IosurfaceRing));
  EXPECT_EQ(3u, static_cast<uint8_t>(BufferKind::DmaBufRing));
  EXPECT_EQ(4u, static_cast<uint8_t>(BufferKind::CudaIpcRing));
  EXPECT_EQ(5u, static_cast<uint8_t>(BufferKind::SharedArrayBuffer));

  SensorBatchResult in;
  in.world_epoch = 3;
  in.batch_seq = 77;
  in.sim_time = 2.5;

  SensorResultItem item;
  item.sensor_id = 1001;
  item.kind = SensorKind::RgbdCamera;
  item.width = 640;
  item.height = 480;
  item.output_mask = kSensorOutRgba | kSensorOutDepth;
  item.pixel_format = static_cast<uint32_t>(gz::rendering::PF_R8G8B8A8);
  item.render_ms = 1.75f;

  item.rgb_buf.kind = BufferKind::SharedArrayBuffer;
  item.rgb_buf.pool_id = 7;
  item.rgb_buf.slot_index = 2;
  item.rgb_buf.generation = 1;
  item.rgb_buf.frame_seq = 1234;
  item.rgb_buf.byte_offset = 256u + 2u * 2560000u;
  item.rgb_buf.byte_length = 640u * 480u * 4u;
  item.rgb_buf.width = 640;
  item.rgb_buf.height = 480;
  item.rgb_buf.stride_bytes = 640u * 4u;
  item.rgb_buf.pixel_format =
      static_cast<uint32_t>(gz::rendering::PF_R8G8B8A8);
  item.rgb_buf.pool_name = MakeSabPoolName(4096u, 10240256u);

  item.depth_buf = item.rgb_buf;
  item.depth_buf.byte_offset = item.rgb_buf.byte_offset + 640u * 480u * 4u;
  item.depth_buf.byte_length = 640u * 480u * 4u;
  item.depth_buf.pixel_format =
      static_cast<uint32_t>(gz::rendering::PF_FLOAT32_R);

  in.results.push_back(item);

  const auto bytes = Encode(in);
  EXPECT_EQ(EncodedSize(in), bytes.size());

  SensorBatchResult out;
  ASSERT_TRUE(Decode(bytes.data(), bytes.size(), out));
  ASSERT_EQ(1u, out.results.size());
  EXPECT_EQ(BufferKind::SharedArrayBuffer, out.results[0].rgb_buf.kind);
  EXPECT_EQ("sab:4096:10240256", out.results[0].rgb_buf.pool_name);
  EXPECT_EQ(item.rgb_buf.byte_offset, out.results[0].rgb_buf.byte_offset);
  EXPECT_EQ(item.rgb_buf.byte_length, out.results[0].rgb_buf.byte_length);
  EXPECT_EQ(BufferKind::SharedArrayBuffer, out.results[0].depth_buf.kind);
  EXPECT_EQ(item.depth_buf.byte_offset, out.results[0].depth_buf.byte_offset);
  EXPECT_EQ(BufferKind::InlineCpu, out.results[0].intensity_buf.kind);
}

TEST(RemoteSabRingTest, TopicMappingAndHeaderLayout)
{
  EXPECT_EQ(WsMsgType::SceneDelta,
            KeyExprToWsMsgType(topics::SceneDeltaPub("default")));
  EXPECT_EQ(WsMsgType::ClientDisconnect,
            KeyExprToWsMsgType(topics::ClientDisconnectPub("default")));

  EXPECT_EQ(WsRpcKind::Handshake,
            KeyExprToWsRpcKind(topics::HandshakeQuery("s1")));
  EXPECT_EQ(WsRpcKind::Snapshot,
            KeyExprToWsRpcKind(topics::SnapshotQuery("s1")));
  EXPECT_EQ(WsRpcKind::SceneMeta,
            KeyExprToWsRpcKind(topics::SceneMetaQuery("s1")));
  EXPECT_EQ(WsRpcKind::RayPick,
            KeyExprToWsRpcKind(topics::RayPickQuery("s1")));
  EXPECT_EQ(WsRpcKind::SensorBatch,
            KeyExprToWsRpcKind(topics::SensorBatchQuery("s1")));
  EXPECT_EQ(WsRpcKind::ViewportConfig,
            KeyExprToWsRpcKind(topics::ViewportConfigQuery("s1")));
  EXPECT_EQ(WsRpcKind::AssetBlob,
            KeyExprToWsRpcKind(topics::AssetBlobQuery("s1")));
  EXPECT_EQ(WsRpcKind::RendererSettings,
            KeyExprToWsRpcKind(topics::RendererSettingsQuery("s1")));
  EXPECT_EQ(WsRpcKind::None, KeyExprToWsRpcKind("gz/render/v2/s1/unknown"));

  alignas(64) std::vector<uint8_t> buf(4096u, 0xCC);
  SabControlRingView ring;
  ASSERT_TRUE(ring.Attach(buf.data(), buf.size(), /*_initIfUnset=*/true));
  EXPECT_EQ(kControlMagic, ring.Header()->magic);
  EXPECT_EQ(kControlVersion, ring.Header()->version);
  EXPECT_EQ(512u, ring.SimToRenOffset());
  EXPECT_EQ(2048u - 512u, ring.SimToRenCapacity());
  EXPECT_EQ(2048u, ring.RenToSimOffset());
  EXPECT_EQ(2048u, ring.RenToSimCapacity());

  // Re-attaching without init preserves existing header.
  SabControlRingView ring2;
  ASSERT_TRUE(ring2.Attach(buf.data(), buf.size(), /*_initIfUnset=*/false));
  EXPECT_EQ(ring.SimToRenCapacity(), ring2.SimToRenCapacity());

  // Undersized buffer rejected.
  std::vector<uint8_t> tiny(512u, 0);
  SabControlRingView bad;
  EXPECT_FALSE(bad.Attach(tiny.data(), tiny.size(), true));
}

TEST(RemoteSabRingTest, WrapSentinelExactFitFullAndBufferTooSmall)
{
  // Build a custom compact sab_control with 128-byte rings to hit every
  // boundary condition deterministically:
  //   header:      [0, 512)
  //   sim_to_ren:  [512, 640)   cap = 128
  //   ren_to_sim:  [640, 768)   cap = 128
  // Total = 1024 bytes (min valid size).
  std::vector<uint8_t> mem(1024u, 0u);
  auto *hdr = reinterpret_cast<SabControlHeader *>(mem.data());
  hdr->magic = kControlMagic;
  hdr->version = kControlVersion;
  hdr->sim_to_ren_off = 512u;
  hdr->sim_to_ren_cap = 128u;
  hdr->ren_to_sim_off = 640u;
  hdr->ren_to_sim_cap = 128u;

  SabControlRingView ring;
  ASSERT_TRUE(ring.Attach(mem.data(), mem.size(), false));
  EXPECT_EQ(128u, ring.SimToRenCapacity());
  EXPECT_EQ(128u, ring.RenToSimCapacity());

  // Record with payloadLen = 50 -> recLen = 56 -> need = align4(60) = 60 bytes.
  std::vector<uint8_t> p1(50u, 0x11);
  std::vector<uint8_t> p2(50u, 0x22);
  std::vector<uint8_t> p3(50u, 0x33);

  // Push #1: w: 0 -> 60, r = 0.
  EXPECT_EQ(PushStatus::Ok,
            ring.TryPushSimToRen(WsMsgType::SceneDelta, WsRpcKind::None, 1u,
                                 p1.data(), static_cast<uint32_t>(p1.size())));
  EXPECT_EQ(60, hdr->sim_to_ren_write_head.load());
  EXPECT_EQ(1, ring.SimToRenNotifySeq());

  // Push #2: w: 60 -> 120, r = 0 (8 bytes remain: 120..128).
  EXPECT_EQ(PushStatus::Ok,
            ring.TryPushSimToRen(WsMsgType::SceneDelta, WsRpcKind::None, 2u,
                                 p2.data(), static_cast<uint32_t>(p2.size())));
  EXPECT_EQ(120, hdr->sim_to_ren_write_head.load());

  // Push #3 (need = 60): w + need > 128 AND r == 0 (< need + 4), MUST return
  // Full WITHOUT corrupting the tail at offset 120!
  EXPECT_EQ(PushStatus::Full,
            ring.TryPushSimToRen(WsMsgType::SceneDelta, WsRpcKind::None, 3u,
                                 p3.data(), static_cast<uint32_t>(p3.size())));
  EXPECT_EQ(120, hdr->sim_to_ren_write_head.load());
  EXPECT_NE(kWrapSentinel, ReadU32LE(mem.data() + 512u + 120u));

  // Pop #1: r: 0 -> 60. Now r = 60, need = 60, need + 4 = 64 > 60 -> still Full!
  SabFrame f;
  ASSERT_EQ(PopStatus::Ok, ring.TryPopSimToRen(f));
  EXPECT_EQ(1u, f.req_id);
  EXPECT_EQ(p1, f.payload);
  EXPECT_EQ(60, hdr->sim_to_ren_read_tail.load());

  EXPECT_EQ(PushStatus::Full,
            ring.TryPushSimToRen(WsMsgType::SceneDelta, WsRpcKind::None, 3u,
                                 p3.data(), static_cast<uint32_t>(p3.size())));

  // Pop #2: r: 60 -> 120. Now r = 120 >= need + 4 (64) -> Push #3 wraps via
  // 0xFFFFFFFF sentinel at offset 120 and writes record at offset 0 (w = 60)!
  ASSERT_EQ(PopStatus::Ok, ring.TryPopSimToRen(f));
  EXPECT_EQ(2u, f.req_id);
  EXPECT_EQ(p2, f.payload);
  EXPECT_EQ(120, hdr->sim_to_ren_read_tail.load());

  EXPECT_EQ(PushStatus::Ok,
            ring.TryPushSimToRen(WsMsgType::RpcRequest, WsRpcKind::Handshake, 3u,
                                 p3.data(), static_cast<uint32_t>(p3.size())));
  EXPECT_EQ(kWrapSentinel, ReadU32LE(mem.data() + 512u + 120u));
  EXPECT_EQ(60, hdr->sim_to_ren_write_head.load());

  // Pop #3 follows sentinel at 120 -> wraps r to 0 -> reads p3 -> r = 60.
  ASSERT_EQ(PopStatus::Ok, ring.TryPopSimToRen(f));
  EXPECT_EQ(WsMsgType::RpcRequest, f.msg_type);
  EXPECT_EQ(WsRpcKind::Handshake, f.rpc_kind);
  EXPECT_EQ(3u, f.req_id);
  EXPECT_EQ(p3, f.payload);
  EXPECT_EQ(60, hdr->sim_to_ren_read_tail.load());
  EXPECT_EQ(PopStatus::Empty, ring.TryPopSimToRen(f));

  // Exact-fit end of buffer: w = 60, r = 60 -> push 58-byte payload:
  // recLen = 64 -> need = 68 -> w + need = 128 == cap, and r = 60 > 0 ->
  // allowed, wraps w cleanly to 0!
  std::vector<uint8_t> exactFit(58u, 0x5A);
  EXPECT_EQ(PushStatus::Ok,
            ring.TryPushSimToRen(WsMsgType::ClientDisconnect, WsRpcKind::None,
                                 4u, exactFit.data(),
                                 static_cast<uint32_t>(exactFit.size())));
  EXPECT_EQ(0, hdr->sim_to_ren_write_head.load());

  ASSERT_EQ(PopStatus::Ok, ring.TryPopSimToRen(f));
  EXPECT_EQ(WsMsgType::ClientDisconnect, f.msg_type);
  EXPECT_EQ(4u, f.req_id);
  EXPECT_EQ(exactFit, f.payload);
  EXPECT_EQ(0, hdr->sim_to_ren_read_tail.load());

  // Exact-fit when r == 0 MUST return Full (cannot make next_w == r == 0).
  // payloadLen = 118 -> recLen = 124 -> need = 128 == cap (invalid because
  // need + 4 > cap). Test with two pushes: 60 bytes then 58 bytes -> 60+68=128
  // while r == 0 -> Full!
  EXPECT_EQ(PushStatus::Ok,
            ring.TryPushSimToRen(WsMsgType::SceneDelta, WsRpcKind::None, 5u,
                                 p1.data(), static_cast<uint32_t>(p1.size())));
  EXPECT_EQ(PushStatus::Full,
            ring.TryPushSimToRen(WsMsgType::SceneDelta, WsRpcKind::None, 6u,
                                 exactFit.data(),
                                 static_cast<uint32_t>(exactFit.size())));

  // Test ren_to_sim BufferTooSmall non-destructive pop with real GZR2 payload.
  HandshakeReply rep;
  rep.accepted = 1;
  rep.client_id = 42;
  rep.world_epoch = 9;
  rep.backend_name = "bevy-webgpu-wasm";
  const auto repBytes = Encode(rep);
  ASSERT_EQ(PushStatus::Ok,
            ring.TryPushRenToSim(WsMsgType::RpcReply, WsRpcKind::Handshake,
                                 99u, repBytes.data(),
                                 static_cast<uint32_t>(repBytes.size())));

  WsMsgType gotMt = WsMsgType::SceneDelta;
  WsRpcKind gotRk = WsRpcKind::None;
  uint32_t gotReq = 0;
  uint32_t gotLen = 0;
  std::vector<uint8_t> smallBuf(4u, 0);
  EXPECT_EQ(PopStatus::BufferTooSmall,
            ring.TryPopRenToSimInto(gotMt, gotRk, gotReq, smallBuf.data(),
                                    static_cast<uint32_t>(smallBuf.size()),
                                    gotLen));
  EXPECT_EQ(repBytes.size(), gotLen);
  // read_tail must NOT have advanced.
  EXPECT_EQ(0, hdr->ren_to_sim_read_tail.load());

  std::vector<uint8_t> bigBuf(gotLen, 0);
  ASSERT_EQ(PopStatus::Ok,
            ring.TryPopRenToSimInto(gotMt, gotRk, gotReq, bigBuf.data(),
                                    static_cast<uint32_t>(bigBuf.size()),
                                    gotLen));
  EXPECT_EQ(WsMsgType::RpcReply, gotMt);
  EXPECT_EQ(WsRpcKind::Handshake, gotRk);
  EXPECT_EQ(99u, gotReq);
  HandshakeReply decodedRep;
  ASSERT_TRUE(Decode(bigBuf.data(), gotLen, decodedRep));
  EXPECT_EQ(42u, decodedRep.client_id);
  EXPECT_EQ("bevy-webgpu-wasm", decodedRep.backend_name);
}

TEST(RemoteSabRingTest, ConcurrentDualSpscControlRingStress)
{
  // Tight 4 KiB buffer (~1.5 KiB per direction) forces hundreds of wraps &
  // full-ring stalls across 4,000 variable-length records in both directions.
  std::vector<uint8_t> mem(4096u, 0u);
  SabControlRingView simView;
  SabControlRingView renView;
  ASSERT_TRUE(simView.Attach(mem.data(), mem.size(), true));
  ASSERT_TRUE(renView.Attach(mem.data(), mem.size(), false));

  constexpr uint32_t kTotalMsgs = 4000u;
  std::atomic<uint32_t> renErrors{0};
  std::atomic<uint32_t> simErrors{0};

  // Simulated renderer thread: pops from sim_to_ren, echoes modified payload
  // back on ren_to_sim as RpcReply.
  std::thread renThread([&]()
  {
    SabFrame inFrame;
    for (uint32_t expected = 1u; expected <= kTotalMsgs; ++expected)
    {
      PopStatus pst = PopStatus::Empty;
      while ((pst = renView.TryPopSimToRen(inFrame)) == PopStatus::Empty)
        std::this_thread::yield();

      if (pst != PopStatus::Ok || inFrame.req_id != expected ||
          inFrame.msg_type != WsMsgType::RpcRequest ||
          inFrame.rpc_kind != WsRpcKind::SensorBatch)
      {
        renErrors.fetch_add(1u);
        return;
      }
      const uint32_t expectedLen = (expected * 37u) % 251u + 1u;
      if (inFrame.payload.size() != expectedLen)
      {
        renErrors.fetch_add(1u);
        return;
      }
      for (uint32_t j = 0; j < expectedLen; ++j)
      {
        const uint8_t want = static_cast<uint8_t>((expected + j * 13u) & 0xFFu);
        if (inFrame.payload[j] != want)
        {
          renErrors.fetch_add(1u);
          return;
        }
        inFrame.payload[j] ^= 0xA5u;
      }

      while (renView.TryPushRenToSim(
                 WsMsgType::RpcReply, WsRpcKind::SensorBatch, expected,
                 inFrame.payload.data(),
                 static_cast<uint32_t>(inFrame.payload.size())) ==
             PushStatus::Full)
      {
        std::this_thread::yield();
      }
    }
  });

  // Simulated worker thread: pipelines sends and receives concurrently.
  std::thread simRecvThread([&]()
  {
    SabFrame outFrame;
    for (uint32_t expected = 1u; expected <= kTotalMsgs; ++expected)
    {
      PopStatus pst = PopStatus::Empty;
      while ((pst = simView.TryPopRenToSim(outFrame)) == PopStatus::Empty)
        std::this_thread::yield();

      if (pst != PopStatus::Ok || outFrame.req_id != expected ||
          outFrame.msg_type != WsMsgType::RpcReply ||
          outFrame.rpc_kind != WsRpcKind::SensorBatch)
      {
        simErrors.fetch_add(1u);
        return;
      }
      const uint32_t expectedLen = (expected * 37u) % 251u + 1u;
      if (outFrame.payload.size() != expectedLen)
      {
        simErrors.fetch_add(1u);
        return;
      }
      for (uint32_t j = 0; j < expectedLen; ++j)
      {
        const uint8_t want =
            static_cast<uint8_t>(((expected + j * 13u) & 0xFFu) ^ 0xA5u);
        if (outFrame.payload[j] != want)
        {
          simErrors.fetch_add(1u);
          return;
        }
      }
    }
  });

  std::vector<uint8_t> payload;
  for (uint32_t seq = 1u; seq <= kTotalMsgs; ++seq)
  {
    const uint32_t len = (seq * 37u) % 251u + 1u;
    payload.resize(len);
    for (uint32_t j = 0; j < len; ++j)
      payload[j] = static_cast<uint8_t>((seq + j * 13u) & 0xFFu);

    while (simView.TryPushSimToRen(
               WsMsgType::RpcRequest, WsRpcKind::SensorBatch, seq,
               payload.data(), len) == PushStatus::Full)
    {
      std::this_thread::yield();
    }
  }

  renThread.join();
  simRecvThread.join();
  EXPECT_EQ(0u, renErrors.load());
  EXPECT_EQ(0u, simErrors.load());
  EXPECT_EQ(static_cast<int32_t>(kTotalMsgs), simView.SimToRenNotifySeq());
  EXPECT_EQ(static_cast<int32_t>(kTotalMsgs), simView.RenToSimNotifySeq());
}

TEST(RemoteSabRingTest, SabPoolNameParsingAndValidation)
{
  uint64_t off = 0, sz = 0;
  ASSERT_TRUE(ParseSabPoolName("sab:0:1024", off, sz));
  EXPECT_EQ(0u, off);
  EXPECT_EQ(1024u, sz);

  ASSERT_TRUE(ParseSabPoolName("sab:65536:4194560", off, sz));
  EXPECT_EQ(65536u, off);
  EXPECT_EQ(4194560u, sz);

  // Reject malformed names.
  EXPECT_FALSE(ParseSabPoolName("", off, sz));
  EXPECT_FALSE(ParseSabPoolName("shm:0:1024", off, sz));
  EXPECT_FALSE(ParseSabPoolName("sab:0", off, sz));
  EXPECT_FALSE(ParseSabPoolName("sab::1024", off, sz));
  EXPECT_FALSE(ParseSabPoolName("sab:0:", off, sz));
  EXPECT_FALSE(ParseSabPoolName("sab:128:1024", off, sz));       // unaligned (<256)
  EXPECT_FALSE(ParseSabPoolName("sab:256:128", off, sz));        // size < 256 header
  EXPECT_FALSE(ParseSabPoolName("sab:-256:1024", off, sz));      // negative
  EXPECT_FALSE(ParseSabPoolName("sab:256:1024:extra", off, sz)); // trailing garbage
}

TEST(RemoteSabRingTest, SabSensorPoolSlabMultiPlaneAndConcurrentDekkerStress)
{
  // Allocate a simulated 1 MiB `sab_sensor_pool` flat slab with two distinct
  // 4-slot sensor sub-rings packed at 256-byte-aligned offsets.
  alignas(64) std::vector<uint8_t> slab(1024u * 1024u, 0u);
  ScopedNativeSabSlab slabGuard(slab.data(), slab.size());

  // Pool 1 (RGB-D camera): 64x32 RGBA8 + 64x32 float32 Depth in one slot.
  constexpr uint32_t kW = 64u;
  constexpr uint32_t kH = 32u;
  constexpr uint64_t kRgbBytes = kW * kH * 4u;
  constexpr uint64_t kDepthOff = AlignSensorPlaneOffset(kRgbBytes);
  constexpr uint64_t kDepthBytes = kW * kH * 4u;
  constexpr uint64_t kSlotNeed1 = kDepthOff + kDepthBytes;

  SensorBufferPoolWriter rgbdWriter;
  ASSERT_TRUE(rgbdWriter.CreateInSlab(
      slab.data(), slab.size(), /*_poolOffset=*/0u, /*_poolId=*/1u,
      kSlotNeed1, /*_generation=*/1u));
  EXPECT_EQ(BufferKind::SharedArrayBuffer, rgbdWriter.Kind());
  EXPECT_EQ(256u, rgbdWriter.Header()->slot_offsets[0]);
  EXPECT_EQ(MakeSabPoolName(0u, rgbdWriter.Header()->total_bytes),
            rgbdWriter.PoolName());

  // Pool 2 (Lidar) placed right after Pool 1 at next 256-byte boundary.
  const uint64_t pool2Off =
      AlignSensorBytes(rgbdWriter.Header()->total_bytes, 256u);
  constexpr uint64_t kLidarBytes = 640u * 16u * 3u * sizeof(float);
  SensorBufferPoolWriter lidarWriter;
  ASSERT_TRUE(lidarWriter.CreateInSlab(
      slab.data(), slab.size(), pool2Off, /*_poolId=*/2u,
      kLidarBytes, /*_generation=*/1u));
  EXPECT_EQ(BufferKind::SharedArrayBuffer, lidarWriter.Kind());
  EXPECT_EQ(MakeSabPoolName(pool2Off, lidarWriter.Header()->total_bytes),
            lidarWriter.PoolName());

  // Write one Lidar frame and verify SensorBufferPoolCache opens BOTH pools
  // cleanly with distinct keys (without mangling "sab:<offset>:<size>").
  uint32_t lidarSlot = 0;
  uint8_t *lidarPtr = lidarWriter.BeginWrite(lidarSlot);
  ASSERT_NE(nullptr, lidarPtr);
  std::memset(lidarPtr, 0x7E, kLidarBytes);
  const uint64_t lidarSeq = lidarWriter.EndWrite(lidarSlot);
  const auto lidarDesc = lidarWriter.MakeDescriptor(
      lidarSlot, lidarSeq, 0u, kLidarBytes, 640u, 16u,
      640u * 3u * sizeof(float),
      static_cast<uint32_t>(gz::rendering::PF_FLOAT32_RGB));

  // Concurrent Dekker zero-tear stress test on Pool 1 (RGB + Depth planes).
  SensorBufferPoolCache cache;
  auto lidarReader = cache.GetOrOpen(lidarDesc);
  ASSERT_NE(nullptr, lidarReader);
  EXPECT_EQ(BufferKind::SharedArrayBuffer, lidarReader->Kind());
  EXPECT_EQ(lidarWriter.PoolName(), lidarReader->PoolName());
  SensorBufferView lidarView;
  ASSERT_TRUE(lidarReader->AcquireSlot(lidarDesc, lidarView));
  EXPECT_EQ(0x7Eu, lidarView.data[0]);
  EXPECT_EQ(0x7Eu, lidarView.data[kLidarBytes - 1u]);
  lidarReader->ReleaseSlot(lidarView.slot_index);

  std::mutex descMtx;
  ExternalBufferDescriptor latestRgbDesc;
  ExternalBufferDescriptor latestDepthDesc;
  std::atomic<bool> writerDone{false};
  std::atomic<uint32_t> tornReads{0};
  std::atomic<uint32_t> verifiedFrames{0};
  constexpr uint32_t kTotalFrames = 1500u;

  std::thread writerThread([&]()
  {
    for (uint32_t f = 1u; f <= kTotalFrames; ++f)
    {
      uint32_t slot = 0;
      uint8_t *slotBase = rgbdWriter.BeginWrite(slot);
      if (!slotBase)
        continue;
      const uint8_t rgbTag = static_cast<uint8_t>((f * 7u + 3u) & 0xFFu);
      std::memset(slotBase, rgbTag, kRgbBytes);
      float *depthPtr = reinterpret_cast<float *>(slotBase + kDepthOff);
      const float depthVal = static_cast<float>(f) * 0.25f;
      for (uint32_t i = 0; i < kW * kH; ++i)
        depthPtr[i] = depthVal;

      const uint64_t seq = rgbdWriter.EndWrite(slot, f);
      const auto dRgb = rgbdWriter.MakeDescriptor(
          slot, seq, 0u, kRgbBytes, kW, kH, kW * 4u,
          static_cast<uint32_t>(gz::rendering::PF_R8G8B8A8));
      const auto dDepth = rgbdWriter.MakeDescriptor(
          slot, seq, kDepthOff, kDepthBytes, kW, kH, kW * 4u,
          static_cast<uint32_t>(gz::rendering::PF_FLOAT32_R));
      {
        std::lock_guard<std::mutex> lk(descMtx);
        latestRgbDesc = dRgb;
        latestDepthDesc = dDepth;
      }
    }
    writerDone.store(true, std::memory_order_release);
  });

  while (!writerDone.load(std::memory_order_acquire) ||
         verifiedFrames.load() == 0u)
  {
    ExternalBufferDescriptor dRgb;
    ExternalBufferDescriptor dDepth;
    {
      std::lock_guard<std::mutex> lk(descMtx);
      dRgb = latestRgbDesc;
      dDepth = latestDepthDesc;
    }
    if (!dRgb.IsExternal())
    {
      std::this_thread::yield();
      continue;
    }
    auto reader = cache.GetOrOpen(dRgb);
    ASSERT_NE(nullptr, reader);
    EXPECT_EQ(2u, cache.Size());

    // Pin BOTH RGB and Depth planes in the same slot concurrently!
    SensorBufferView rgbView;
    SensorBufferView depthView;
    if (reader->AcquireSlot(dRgb, rgbView))
    {
      if (reader->AcquireSlot(dDepth, depthView))
      {
        const uint8_t wantTag =
            static_cast<uint8_t>((dRgb.frame_seq * 7u + 3u) & 0xFFu);
        const float wantDepth = static_cast<float>(dDepth.frame_seq) * 0.25f;
        bool ok = true;
        for (size_t i = 0; i < kRgbBytes; i += 64u)
        {
          if (rgbView.data[i] != wantTag)
          {
            ok = false;
            break;
          }
        }
        const float *dp = reinterpret_cast<const float *>(depthView.data);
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
        reader->ReleaseSlot(depthView.slot_index);
      }
      reader->ReleaseSlot(rgbView.slot_index);
    }
  }

  writerThread.join();
  EXPECT_EQ(0u, tornReads.load());
  EXPECT_GT(verifiedFrames.load(), 0u);
  EXPECT_EQ(0u, rgbdWriter.Header()->overwrite_count.load());
}
