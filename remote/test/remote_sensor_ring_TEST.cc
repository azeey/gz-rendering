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

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#ifndef _WIN32
  #include <sys/wait.h>
  #include <unistd.h>
#endif
#ifdef __APPLE__
  #include <mach-o/dyld.h>
#endif

#include "gz/rendering/PixelFormat.hh"
#include "gz/rendering/remote/RemoteViewportInterface.hh"
#include "gz/rendering/remote/SensorBufferRing.hh"

using namespace gz::rendering;
using namespace gz::rendering::remote;

/////////////////////////////////////////////////
TEST(SensorBufferRingTest, ShmNameLengthAndPosixMultiPlanePinning)
{
  const std::string longSession(120, 'x');
  const std::string shmName = MakeShmSensorName(longSession, 987654321ull, 7u);
  EXPECT_FALSE(shmName.empty());
  EXPECT_EQ('/', shmName[0]);
  EXPECT_LE(shmName.size(), 30u);

  const uint64_t rgbBytes = 64u * 32u * 3u;
  const uint64_t depthOff = AlignSensorPlaneOffset(rgbBytes);
  const uint64_t depthBytes = 64u * 32u * sizeof(float);
  const uint64_t slotBytes = depthOff + depthBytes;

  SensorBufferPoolWriter writer;
  const std::string ringName = MakeShmSensorName("ut_sbr_posix", 42u, 1u);
  ASSERT_TRUE(writer.Create(
      42u, slotBytes, ringName, 1u, BufferKind::PosixShmRing));
  EXPECT_EQ(BufferKind::PosixShmRing, writer.Kind());
  EXPECT_EQ(0u, writer.SlotSizeBytes() % kSensorRingSlotAlign);

  // Publish Frame 1 (RGB + Depth packed inside one slot)
  uint32_t slot1 = 0;
  uint8_t *dst1 = writer.BeginWrite(slot1);
  ASSERT_NE(nullptr, dst1);
  EXPECT_EQ(0u, reinterpret_cast<uintptr_t>(dst1) % kSensorRingSlotAlign);
  std::memset(dst1, 0x5Au, rgbBytes);
  float *depthDst1 = reinterpret_cast<float *>(dst1 + depthOff);
  for (size_t i = 0; i < 64u * 32u; ++i)
    depthDst1[i] = 3.25f;
  const uint64_t seq1 = writer.EndWrite(slot1);
  EXPECT_EQ(1u, seq1);

  const auto rgbDesc1 = writer.MakeDescriptor(
      slot1, seq1, 0u, rgbBytes, 64u, 32u, 64u * 3u,
      static_cast<uint32_t>(PF_R8G8B8));
  const auto depthDesc1 = writer.MakeDescriptor(
      slot1, seq1, depthOff, depthBytes, 64u, 32u, 64u * sizeof(float),
      static_cast<uint32_t>(PF_FLOAT32_R));

  SensorBufferPoolCache cache;
  auto reader = cache.GetOrOpen(rgbDesc1);
  ASSERT_NE(nullptr, reader);
  EXPECT_EQ(reader, cache.GetOrOpen(depthDesc1));  // cached hit!

  // Pin Frame 1 (both RGB and Depth planes -> slot_pin_count[slot1] == 2)
  SensorBufferView rgbView1;
  SensorBufferView depthView1;
  ASSERT_TRUE(reader->AcquireSlot(rgbDesc1, rgbView1));
  ASSERT_TRUE(reader->AcquireSlot(depthDesc1, depthView1));
  EXPECT_EQ(0x5Au, rgbView1.data[0]);
  EXPECT_EQ(0x5Au, rgbView1.data[rgbBytes - 1]);
  EXPECT_FLOAT_EQ(3.25f, reinterpret_cast<const float *>(depthView1.data)[0]);
  EXPECT_EQ(2u, writer.Header()->slot_pin_count[slot1].load());

  // While Frame 1 is pinned, write 6 more frames -> writer must NEVER overwrite
  // slot1 and overwrite_count must stay 0!
  for (int f = 2; f <= 7; ++f)
  {
    uint32_t s = 0;
    uint8_t *p = writer.BeginWrite(s);
    ASSERT_NE(nullptr, p);
    EXPECT_NE(slot1, s);
    std::memset(p, static_cast<uint8_t>(f), rgbBytes);
    writer.EndWrite(s);
  }
  EXPECT_EQ(0u, writer.Header()->overwrite_count.load());
  // Frame 1 bytes remain completely intact!
  EXPECT_EQ(0x5Au, rgbView1.data[0]);
  EXPECT_FLOAT_EQ(3.25f, reinterpret_cast<const float *>(depthView1.data)[0]);

  // Stale frame_seq and out-of-bounds offset must be rejected cleanly
  auto badSeq = rgbDesc1;
  badSeq.frame_seq = 9999u;
  SensorBufferView badView;
  EXPECT_FALSE(reader->AcquireSlot(badSeq, badView));

  auto badOff = rgbDesc1;
  badOff.byte_length = writer.SlotSizeBytes() + 16u;
  EXPECT_FALSE(reader->AcquireSlot(badOff, badView));

  // Release both pins -> slot_pin_count returns to 0
  reader->ReleaseSlot(rgbView1.slot_index);
  reader->ReleaseSlot(depthView1.slot_index);
  EXPECT_EQ(0u, writer.Header()->slot_pin_count[slot1].load());

  // Generation resize keeps prior RAII lease valid until released
  uint32_t slotA = 0;
  uint8_t *pA = writer.BeginWrite(slotA);
  ASSERT_NE(nullptr, pA);
  pA[0] = 0xCCu;
  const uint64_t seqA = writer.EndWrite(slotA);
  const auto descA = writer.MakeDescriptor(
      slotA, seqA, 0u, 64u, 8u, 8u, 8u, static_cast<uint32_t>(PF_L8));
  SensorBufferView viewA;
  ASSERT_TRUE(reader->AcquireSlot(descA, viewA));
  RemoteSensorBufferLease leaseA(reader, viewA);

  SensorBufferPoolWriter writerGen2;
  const std::string ringName2 = MakeShmSensorName("ut_sbr_posix", 42u, 2u);
  ASSERT_TRUE(writerGen2.Create(
      42u, slotBytes * 2u, ringName2, 2u, BufferKind::PosixShmRing));
  uint32_t slotB = 0;
  uint8_t *pB = writerGen2.BeginWrite(slotB);
  ASSERT_NE(nullptr, pB);
  pB[0] = 0xDDu;
  const uint64_t seqB = writerGen2.EndWrite(slotB);
  const auto descB = writerGen2.MakeDescriptor(
      slotB, seqB, 0u, 64u, 8u, 8u, 8u, static_cast<uint32_t>(PF_L8));

  auto reader2 = cache.GetOrOpen(descB);
  ASSERT_NE(nullptr, reader2);
  EXPECT_NE(reader, reader2);
  // Old leaseA is still safely readable even after cache moved to gen 2!
  EXPECT_EQ(0xCCu, leaseA.Data()[0]);
  leaseA.Release();

  writerGen2.Close(true);
  writer.Close(true);
}

#ifdef __APPLE__
/////////////////////////////////////////////////
TEST(SensorBufferRingTest, MacOsIosurfaceRingCrossProcessHelper)
{
  const char *idEnv = std::getenv("GZ_SBR_TEST_IOSURFACE_ID");
  if (!idEnv || idEnv[0] == '\0')
    return;

  const uint32_t surfId = static_cast<uint32_t>(std::stoul(idEnv));
  const uint32_t slot =
      static_cast<uint32_t>(std::stoul(std::getenv("GZ_SBR_TEST_SLOT")));
  const uint64_t seq =
      static_cast<uint64_t>(std::stoull(std::getenv("GZ_SBR_TEST_SEQ")));
  const uint64_t offset =
      static_cast<uint64_t>(std::stoull(std::getenv("GZ_SBR_TEST_OFFSET")));
  const uint64_t len =
      static_cast<uint64_t>(std::stoull(std::getenv("GZ_SBR_TEST_LEN")));

  ExternalBufferDescriptor desc;
  desc.kind = BufferKind::IosurfaceRing;
  desc.pool_id = 77u;
  desc.slot_index = slot;
  desc.generation = 1u;
  desc.frame_seq = seq;
  desc.byte_offset = offset;
  desc.byte_length = len;
  desc.width = 640u;
  desc.height = 480u;
  desc.stride_bytes = 640u * 3u;
  desc.pixel_format = static_cast<uint32_t>(PF_R8G8B8);
  desc.iosurface_id = surfId;

  SensorBufferPoolReader childReader;
  ASSERT_TRUE(childReader.Open(desc));
  EXPECT_EQ(BufferKind::IosurfaceRing, childReader.Kind());
  EXPECT_EQ(surfId, childReader.IosurfaceId());
  EXPECT_NE(nullptr, childReader.NativeHandle());

  SensorBufferView view;
  ASSERT_TRUE(childReader.AcquireSlot(desc, view));
  ASSERT_NE(nullptr, view.data);
  EXPECT_EQ(len, view.byte_length);
  for (uint64_t i = 0; i < len; i += 97u)
  {
    ASSERT_EQ(static_cast<uint8_t>((i * 13u + 7u) & 0xFFu), view.data[i]);
  }
  childReader.ReleaseSlot(view.slot_index);
  childReader.Close();
}

/////////////////////////////////////////////////
TEST(SensorBufferRingTest, MacOsIosurfaceRingCrossProcessLookupAndPin)
{
  const uint64_t planeBytes = 640u * 480u * 3u;
  SensorBufferPoolWriter writer;
  ASSERT_TRUE(writer.Create(
      77u, planeBytes, "", 1u, BufferKind::IosurfaceRing));
  ASSERT_EQ(BufferKind::IosurfaceRing, writer.Kind());
  ASSERT_NE(0u, writer.IosurfaceId());
  ASSERT_NE(nullptr, writer.IosurfaceRef());

  uint32_t slot = 0;
  uint8_t *dst = writer.BeginWrite(slot);
  ASSERT_NE(nullptr, dst);
  for (uint64_t i = 0; i < planeBytes; ++i)
    dst[i] = static_cast<uint8_t>((i * 13u + 7u) & 0xFFu);
  const uint64_t seq = writer.EndWrite(slot);

  const auto desc = writer.MakeDescriptor(
      slot, seq, 0u, planeBytes, 640u, 480u, 640u * 3u,
      static_cast<uint32_t>(PF_R8G8B8));
  EXPECT_EQ(BufferKind::IosurfaceRing, desc.kind);
  EXPECT_EQ(writer.IosurfaceId(), desc.iosurface_id);

  // Locate current test executable and fork+exec a fresh process (macOS
  // CoreFoundation requires exec after fork before calling IOSurfaceLookup).
  char exePath[4096];
  uint32_t exeSize = sizeof(exePath);
  ASSERT_EQ(0, _NSGetExecutablePath(exePath, &exeSize));

  const std::string idStr = std::to_string(desc.iosurface_id);
  const std::string slotStr = std::to_string(desc.slot_index);
  const std::string seqStr = std::to_string(desc.frame_seq);
  const std::string offStr = std::to_string(desc.byte_offset);
  const std::string lenStr = std::to_string(desc.byte_length);

  const pid_t pid = ::fork();
  ASSERT_GE(pid, 0);
  if (pid == 0)
  {
    ::setenv("GZ_SBR_TEST_IOSURFACE_ID", idStr.c_str(), 1);
    ::setenv("GZ_SBR_TEST_SLOT", slotStr.c_str(), 1);
    ::setenv("GZ_SBR_TEST_SEQ", seqStr.c_str(), 1);
    ::setenv("GZ_SBR_TEST_OFFSET", offStr.c_str(), 1);
    ::setenv("GZ_SBR_TEST_LEN", lenStr.c_str(), 1);
    ::execl(
        exePath, exePath,
        "--gtest_filter=SensorBufferRingTest.MacOsIosurfaceRingCrossProcessHelper",
        nullptr);
    ::_exit(99);
  }

  int status = 0;
  ASSERT_EQ(pid, ::waitpid(pid, &status, 0));
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_EQ(0, WEXITSTATUS(status));
  EXPECT_EQ(0u, writer.Header()->slot_pin_count[slot].load());

  writer.Close(true);
}
#endif

/////////////////////////////////////////////////
TEST(SensorBufferRingTest, DisjointCacheAcrossWorkersWithSamePoolId)
{
  const uint64_t planeBytes = 32u * 24u * 3u;

  // Simulate 3 separate worker processes that ALL independently allocate
  // pool_id = 1, generation = 1.
  SensorBufferPoolWriter w0, w1, w2;
  ASSERT_TRUE(w0.Create(
      1u, planeBytes, MakeShmSensorName("ut_mw_cache_w0", 1u, 1u), 1u,
      BufferKind::PosixShmRing));
  ASSERT_TRUE(w1.Create(
      1u, planeBytes, MakeShmSensorName("ut_mw_cache_w1", 1u, 1u), 1u,
      PreferredSensorBufferKind()));
  ASSERT_TRUE(w2.Create(
      1u, planeBytes, MakeShmSensorName("ut_mw_cache_w2", 1u, 1u), 1u,
      BufferKind::PosixShmRing));

  auto writeTag = [](SensorBufferPoolWriter &_w, uint8_t _tag)
  {
    uint32_t slot = 0;
    uint8_t *dst = _w.BeginWrite(slot);
    EXPECT_NE(nullptr, dst);
    std::memset(dst, _tag, planeBytes);
    const uint64_t seq = _w.EndWrite(slot);
    return _w.MakeDescriptor(
        slot, seq, 0u, planeBytes, 32u, 24u, 32u * 3u,
        static_cast<uint32_t>(PF_R8G8B8));
  };

  const auto d0 = writeTag(w0, 0x11u);
  const auto d1 = writeTag(w1, 0x22u);
  const auto d2 = writeTag(w2, 0x33u);

  // 1. Worker-indexed cache: all 3 pools coexist cleanly with zero eviction.
  SensorBufferPoolCache cache;
  auto r0 = cache.GetOrOpen(d0, /*_workerIndex=*/0u);
  auto r1 = cache.GetOrOpen(d1, /*_workerIndex=*/1u);
  auto r2 = cache.GetOrOpen(d2, /*_workerIndex=*/2u);
  ASSERT_NE(nullptr, r0);
  ASSERT_NE(nullptr, r1);
  ASSERT_NE(nullptr, r2);
  EXPECT_NE(r0.get(), r1.get());
  EXPECT_NE(r1.get(), r2.get());
  EXPECT_NE(r0.get(), r2.get());
  EXPECT_EQ(3u, cache.Size());

  // Re-querying returns exact same cached readers (zero re-open thrashing).
  EXPECT_EQ(r0.get(), cache.GetOrOpen(d0, 0u).get());
  EXPECT_EQ(r1.get(), cache.GetOrOpen(d1, 1u).get());
  EXPECT_EQ(r2.get(), cache.GetOrOpen(d2, 2u).get());

  SensorBufferView v0, v1, v2;
  ASSERT_TRUE(r0->AcquireSlot(d0, v0));
  ASSERT_TRUE(r1->AcquireSlot(d1, v1));
  ASSERT_TRUE(r2->AcquireSlot(d2, v2));
  EXPECT_EQ(0x11u, v0.data[0]);
  EXPECT_EQ(0x22u, v1.data[0]);
  EXPECT_EQ(0x33u, v2.data[0]);

  // Hold an active lease on worker 1 gen 1 while worker 1 resizes to gen 2.
  RemoteSensorBufferLease leaseW1Gen1(r1, v1);
  r0->ReleaseSlot(v0.slot_index);
  r2->ReleaseSlot(v2.slot_index);

  SensorBufferPoolWriter w1Gen2;
  ASSERT_TRUE(w1Gen2.Create(
      1u, planeBytes * 2u, MakeShmSensorName("ut_mw_cache_w1", 1u, 2u), 2u,
      PreferredSensorBufferKind()));
  const auto d1Gen2 = writeTag(w1Gen2, 0x44u);
  auto r1Gen2 = cache.GetOrOpen(d1Gen2, /*_workerIndex=*/1u);
  ASSERT_NE(nullptr, r1Gen2);
  EXPECT_NE(r1.get(), r1Gen2.get());
  // Worker 1's old gen-1 entry is evicted, while worker 0 & 2 remain cached.
  EXPECT_EQ(3u, cache.Size());
  EXPECT_EQ(r0.get(), cache.GetOrOpen(d0, 0u).get());
  EXPECT_EQ(r2.get(), cache.GetOrOpen(d2, 2u).get());
  // Existing lease on worker 1 gen 1 stays safely readable!
  EXPECT_EQ(0x22u, leaseW1Gen1.Data()[0]);
  leaseW1Gen1.Release();

  // 2. Default 1-arg cache (unindexed) also keeps all 3 distinct pools intact.
  SensorBufferPoolCache unindexedCache;
  auto u0 = unindexedCache.GetOrOpen(d0);
  auto u1 = unindexedCache.GetOrOpen(d1);
  auto u2 = unindexedCache.GetOrOpen(d2);
  ASSERT_NE(nullptr, u0);
  ASSERT_NE(nullptr, u1);
  ASSERT_NE(nullptr, u2);
  EXPECT_EQ(3u, unindexedCache.Size());
  EXPECT_EQ(u0.get(), unindexedCache.GetOrOpen(d0).get());
  EXPECT_EQ(u1.get(), unindexedCache.GetOrOpen(d1).get());
  EXPECT_EQ(u2.get(), unindexedCache.GetOrOpen(d2).get());

  unindexedCache.Clear();
  cache.Clear();
  w1Gen2.Close(true);
  w2.Close(true);
  w1.Close(true);
  w0.Close(true);
}
