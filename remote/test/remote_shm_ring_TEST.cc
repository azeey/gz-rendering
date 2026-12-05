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
#include <cstdint>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include "gz/rendering/remote/ShmViewportRing.hh"

using namespace gz::rendering::remote;

/////////////////////////////////////////////////
TEST(RemoteShmViewportRingTest, MakeShmNameLengthSafety)
{
  const std::string shortName = MakeShmViewportName("default", 1, 1);
  EXPECT_LE(shortName.size(), 30u);
  EXPECT_EQ('/', shortName[0]);

  const std::string longName =
      MakeShmViewportName("very_long_simulation_session_name_1234567890", 987654, 42);
  EXPECT_LE(longName.size(), 30u);
  EXPECT_EQ('/', longName[0]);
}

/////////////////////////////////////////////////
TEST(RemoteShmViewportRingTest, WriteReadTripleBufferAndResize)
{
  const std::string name1 = MakeShmViewportName("ut_ring", 10, 1);
  ShmViewportWriter writer;
  ASSERT_TRUE(writer.Create(name1, 64, 32, ShmPixelFormat::RGBA8_SRGB, 1));
  EXPECT_EQ(64u, writer.Width());
  EXPECT_EQ(32u, writer.Height());
  EXPECT_EQ(256u, writer.StrideBytes());
  EXPECT_EQ(1u, writer.Generation());

  ShmViewportReader reader;
  ASSERT_TRUE(reader.Open(name1));
  EXPECT_EQ(1u, reader.Generation());
  EXPECT_EQ(64u, reader.Width());
  EXPECT_EQ(32u, reader.Height());

  // No frame published yet
  ShmFrameView view;
  EXPECT_FALSE(reader.AcquireLatest(view, 0));

  // Write RGB8 frame packed into RGBA8_SRGB
  std::vector<uint8_t> rgb(64 * 32 * 3, 0);
  for (size_t i = 0; i < 64 * 32; ++i)
  {
    rgb[i * 3 + 0] = static_cast<uint8_t>(i & 0xFF);
    rgb[i * 3 + 1] = 123u;
    rgb[i * 3 + 2] = 200u;
  }
  ASSERT_TRUE(writer.WriteFrameRgb8ToRgba8(rgb.data(), 64, 32, 1, 1.5f, 60.0f));

  ASSERT_TRUE(reader.AcquireLatest(view, 0));
  EXPECT_EQ(1u, view.frame_id);
  EXPECT_EQ(1u, view.generation);
  EXPECT_EQ(64u, view.width);
  EXPECT_EQ(32u, view.height);
  EXPECT_FLOAT_EQ(1.5f, view.render_ms);
  EXPECT_FLOAT_EQ(60.0f, view.fps);
  EXPECT_EQ(0u, view.data[0]);
  EXPECT_EQ(123u, view.data[1]);
  EXPECT_EQ(200u, view.data[2]);
  EXPECT_EQ(255u, view.data[3]);

  // While reader pins view.slot, writer must never overwrite that slot!
  const uint32_t pinnedSlot = view.slot;
  for (uint64_t fid = 2; fid <= 10; ++fid)
  {
    uint32_t wslot = 99;
    uint8_t *dst = writer.BeginWrite(wslot);
    ASSERT_NE(nullptr, dst);
    EXPECT_NE(pinnedSlot, wslot);
    std::memset(dst, static_cast<int>(fid), writer.SlotSizeBytes());
    writer.EndWrite(wslot, fid, 2.0f, 59.0f);
  }
  // Pinned slot bytes must remain untouched
  EXPECT_EQ(123u, view.data[1]);
  reader.Release();

  // Polling with minFrameId == 10 returns false; minFrameId == 9 gets frame 10
  EXPECT_FALSE(reader.AcquireLatest(view, 10));
  {
    auto scoped = reader.AcquireScoped(9);
    ASSERT_TRUE(static_cast<bool>(scoped));
    EXPECT_EQ(10u, scoped.View().frame_id);
    EXPECT_EQ(10u, scoped.View().data[0]);
  }

  // Resize with incremented generation
  reader.Close();
  const std::string name2 = MakeShmViewportName("ut_ring", 10, 2);
  ASSERT_TRUE(writer.Create(name2, 128, 64, ShmPixelFormat::BGRA8_SRGB, 2));
  ASSERT_TRUE(reader.Open(name2));
  EXPECT_EQ(2u, reader.Generation());
  EXPECT_EQ(128u, reader.Width());
  EXPECT_EQ(64u, reader.Height());
  EXPECT_EQ(ShmPixelFormat::BGRA8_SRGB, reader.PixelFormat());

  reader.Close();
  writer.Close(true);
}

/////////////////////////////////////////////////
TEST(RemoteShmViewportRingTest, ConcurrentProducerConsumerNoTear)
{
  const std::string name = MakeShmViewportName("ut_conc", 11, 1);
  ShmViewportWriter writer;
  ASSERT_TRUE(writer.Create(name, 32, 16, ShmPixelFormat::RGBA8_SRGB, 1));
  ShmViewportReader reader;
  ASSERT_TRUE(reader.Open(name));

  std::atomic<bool> done{false};
  std::thread producer([&]()
  {
    for (uint64_t fid = 1; fid <= 300; ++fid)
    {
      uint32_t slot = 0;
      uint8_t *dst = writer.BeginWrite(slot);
      ASSERT_NE(nullptr, dst);
      const uint8_t tag = static_cast<uint8_t>((fid & 0x7Fu) + 1u);
      std::memset(dst, tag, writer.SlotSizeBytes());
      writer.EndWrite(slot, fid, 0.5f, 60.0f);
    }
    done.store(true, std::memory_order_release);
  });

  uint64_t lastFid = 0;
  size_t reads = 0;
  while (!done.load(std::memory_order_acquire) || reader.LatestFrameId() > lastFid)
  {
    auto scoped = reader.AcquireScoped(lastFid);
    if (!scoped)
      continue;
    const auto &v = scoped.View();
    const uint8_t expectedTag = static_cast<uint8_t>((v.frame_id & 0x7Fu) + 1u);
    // Verify entire buffer is consistent (zero tearing!)
    for (size_t i = 0; i < v.size_bytes; i += 64)
    {
      EXPECT_EQ(expectedTag, v.data[i]);
    }
    EXPECT_GT(v.frame_id, lastFid);
    lastFid = v.frame_id;
    ++reads;
  }

  producer.join();
  EXPECT_GT(reads, 0u);
  reader.Close();
  writer.Close(true);
}
