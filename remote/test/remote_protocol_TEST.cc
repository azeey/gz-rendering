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
#include <string>
#include <vector>

#include "gz/rendering/remote/RemoteProtocol.hh"

using namespace gz::rendering::remote;

/////////////////////////////////////////////////
TEST(RemoteProtocolTest, HandshakeRoundTrip)
{
  HandshakeRequest req;
  req.role = ClientRole::OverlayClient;
  req.requested_capabilities = kCapRayTracing | kCapMaterialX;
  req.supported_transports = kTransportShm | kTransportVideo;
  req.client_name = "gz-gui-test";
  req.asset_root_uris = {"/assets/a", "file:///assets/b"};

  const auto bytes = Encode(req);
  MsgHeader hdr;
  ASSERT_TRUE(PeekMsgHeader(bytes.data(), bytes.size(), hdr));
  EXPECT_EQ(kProtocolMagic, hdr.magic);
  EXPECT_EQ(kProtocolVersion, hdr.version);
  EXPECT_EQ(static_cast<uint16_t>(MsgType::HandshakeRequest), hdr.msg_type);

  HandshakeRequest out;
  ASSERT_TRUE(Decode(bytes.data(), bytes.size(), out));
  EXPECT_EQ(req.role, out.role);
  EXPECT_EQ(req.requested_capabilities, out.requested_capabilities);
  EXPECT_EQ(req.supported_transports, out.supported_transports);
  EXPECT_EQ(req.client_name, out.client_name);
  EXPECT_EQ(req.asset_root_uris, out.asset_root_uris);

  HandshakeReply rep;
  rep.accepted = 1;
  rep.authoritative_present = 1;
  rep.client_id = 42;
  rep.world_epoch = 7;
  rep.capabilities_mask = kCapRayTable | kCapAreaLights;
  rep.supported_transports = kTransportShm;
  rep.gpu_uuid[0] = 0xAB;
  rep.gpu_uuid[15] = 0xCD;
  rep.backend_name = "ogre2-ref";

  const auto rbytes = Encode(rep);
  HandshakeReply repOut;
  ASSERT_TRUE(Decode(rbytes.data(), rbytes.size(), repOut));
  EXPECT_EQ(rep.client_id, repOut.client_id);
  EXPECT_EQ(rep.world_epoch, repOut.world_epoch);
  EXPECT_EQ(rep.authoritative_present, repOut.authoritative_present);
  EXPECT_EQ(rep.gpu_uuid, repOut.gpu_uuid);
  EXPECT_EQ(rep.backend_name, repOut.backend_name);
}

/////////////////////////////////////////////////
TEST(RemoteProtocolTest, SceneDeltaBatchWithExtensionsAndOverlays)
{
  SceneDeltaBatch batch;
  batch.client_id = 5;
  batch.namespace_prefix = "gui/5";
  batch.world_epoch = 3;
  batch.seq = 12;
  batch.sim_time = 1.25;
  batch.has_scene_config = true;
  batch.scene_config.has_ambient = true;
  batch.scene_config.ambient[0] = 0.5f;
  batch.scene_config.properties.push_back(
      PropertyKV::String(props::kHdriUri, "file:///sky.exr"));

  MaterialUpsert mat;
  mat.material_id = 100;
  mat.name = "car_paint";
  mat.metallic = 0.9f;
  mat.roughness = 0.2f;
  mat.albedo_map.asset_id = HashAssetUri64("file:///albedo.png");
  mat.albedo_map.uri = "file:///albedo.png";
  mat.albedo_map.kind = AssetKind::Texture2D;
  mat.properties.push_back(PropertyKV::Float(props::kClearcoat, 0.8f));
  mat.properties.push_back(PropertyKV::Float(props::kIor, 1.5f));
  mat.properties.push_back(
      PropertyKV::String(props::kMaterialXUri, "file:///paint.mtlx"));
  batch.materials.push_back(mat);

  NodeUpsert node;
  node.node_id = 200;
  node.parent_id = 0;
  node.entity_id = 99;
  node.name = "chassis_visual";
  node.is_visual = true;
  node.geom_kind = GeometryKind::MeshUri;
  node.mesh_asset.uri = "file:///chassis.glb";
  node.mesh_asset.kind = AssetKind::MeshGltf;
  node.mesh_asset.asset_id = HashAssetUri64(node.mesh_asset.uri);
  node.material_id = 100;
  node.label = 7;
  node.has_temperature = true;
  node.temperature = 310.5f;
  batch.nodes.push_back(node);

  DynamicGeometryUpsert dg;
  dg.geom_id = 300;
  dg.parent_visual_id = 200;
  dg.prim_type = DynamicPrimType::Lines;
  dg.line_width = 2.0f;
  dg.positions = {0.f, 0.f, 0.f, 1.f, 2.f, 3.f};
  dg.colors = {1.f, 0.f, 0.f, 1.f, 0.f, 1.f, 0.f, 1.f};
  batch.dynamic_geoms.push_back(dg);

  VisualFlagsUpdate vf;
  vf.visual_id = 200;
  vf.entity_id = 99;
  vf.mask_bits = kVisualFlagWireframe | kVisualFlagTransparency |
                 kVisualFlagDepthCheck | kVisualFlagVisibilityMask;
  vf.wireframe = true;
  vf.transparency_override = 0.5f;
  vf.depth_check_enabled = false;
  vf.visibility_mask = 0x0Fu;
  batch.visual_flags.push_back(vf);

  SensorUpsert lidar;
  lidar.sensor_id = 400;
  lidar.kind = SensorKind::GpuRays;
  lidar.h_count = 640;
  lidar.v_count = 16;
  lidar.has_ray_table = true;
  lidar.ray_table.ray_count = 2;
  lidar.ray_table.max_returns = 2;
  lidar.ray_table.ray_dirs = {1.f, 0.f, 0.f, 0.f, 1.f, 0.f};
  lidar.ray_table.ray_time_offsets_ns = {0, 1000};
  batch.sensors.push_back(lidar);

  batch.destroy_nodes = {501, 502};

  const auto bytes = Encode(batch);
  SceneDeltaBatch out;
  ASSERT_TRUE(Decode(bytes.data(), bytes.size(), out));
  EXPECT_EQ("gui/5", out.namespace_prefix);
  EXPECT_EQ(12u, out.seq);
  ASSERT_EQ(1u, out.materials.size());
  EXPECT_EQ("car_paint", out.materials[0].name);
  ASSERT_EQ(3u, out.materials[0].properties.size());
  EXPECT_FLOAT_EQ(0.8f, out.materials[0].properties[0].vec_val[0]);
  ASSERT_EQ(1u, out.nodes.size());
  EXPECT_EQ("file:///chassis.glb", out.nodes[0].mesh_asset.uri);
  EXPECT_EQ(7u, out.nodes[0].label);
  EXPECT_FLOAT_EQ(310.5f, out.nodes[0].temperature);
  ASSERT_EQ(1u, out.dynamic_geoms.size());
  EXPECT_EQ(6u, out.dynamic_geoms[0].positions.size());
  ASSERT_EQ(1u, out.visual_flags.size());
  EXPECT_TRUE(out.visual_flags[0].wireframe);
  EXPECT_FALSE(out.visual_flags[0].depth_check_enabled);
  ASSERT_EQ(1u, out.sensors.size());
  EXPECT_TRUE(out.sensors[0].has_ray_table);
  EXPECT_EQ(2u, out.sensors[0].ray_table.ray_time_offsets_ns.size());
  EXPECT_EQ(2u, out.destroy_nodes.size());
}

/////////////////////////////////////////////////
TEST(RemoteProtocolTest, SensorBatchRayPickAndBoundsRejection)
{
  SensorBatchTrigger trig;
  trig.client_id = 2;
  trig.world_epoch = 1;
  trig.batch_seq = 9;
  trig.sim_time = 2.5;
  SensorTriggerItem it;
  it.sensor_id = 77;
  it.output_mask = kSensorOutRgb | kSensorOutDepth;
  it.width = 320;
  it.height = 240;
  trig.items.push_back(it);

  const auto tbytes = Encode(trig);
  SensorBatchTrigger trigOut;
  ASSERT_TRUE(Decode(tbytes.data(), tbytes.size(), trigOut));
  ASSERT_EQ(1u, trigOut.items.size());
  EXPECT_EQ(77u, trigOut.items[0].sensor_id);

  SensorBatchResult res;
  res.batch_seq = 9;
  SensorResultItem ritem;
  ritem.sensor_id = 77;
  ritem.kind = SensorKind::RgbdCamera;
  ritem.width = 2;
  ritem.height = 1;
  ritem.rgb_data = {10, 20, 30, 40, 50, 60};
  ritem.depth_data = {1.25f, 3.5f};
  ritem.intensity_data = {0.5f, 1.0f};
  ritem.return_index_data = {0, 1};
  ritem.semantic_id_data = {4, 5};
  res.results.push_back(ritem);

  const auto rbytes = Encode(res);
  EXPECT_EQ(EncodedSize(res), rbytes.size());
  std::vector<uint8_t> directBuf(EncodedSize(res), 0u);
  EXPECT_EQ(0u, EncodeInto(res, directBuf.data(), directBuf.size() - 1));
  EXPECT_EQ(directBuf.size(), EncodeInto(res, directBuf.data(), directBuf.size()));
  EXPECT_EQ(rbytes, directBuf);

  SensorBatchResult resOut;
  ASSERT_TRUE(Decode(rbytes.data(), rbytes.size(), resOut));
  ASSERT_EQ(1u, resOut.results.size());
  EXPECT_EQ(ritem.rgb_data, resOut.results[0].rgb_data);
  EXPECT_EQ(ritem.depth_data, resOut.results[0].depth_data);
  EXPECT_EQ(ritem.semantic_id_data, resOut.results[0].semantic_id_data);

  // Truncated buffer must fail cleanly
  SensorBatchResult badOut;
  EXPECT_FALSE(Decode(rbytes.data(), rbytes.size() / 2, badOut));
  EXPECT_FALSE(Decode(rbytes.data(), 4, badOut));
}

/////////////////////////////////////////////////
TEST(RemoteProtocolTest, SceneMetaLocalAabbRoundTrip)
{
  SceneMetaReply rep;
  rep.world_epoch = 4;
  rep.latest_seq = 99;
  rep.authoritative_present = 1;

  SceneMetaEntry m;
  m.entity_id = 10;
  m.visual_id = 100;
  m.parent_id = 0;
  m.name = "box_model";
  m.world_pose.px = 3.0;
  m.world_pose.py = -2.0;
  m.world_pose.pz = 0.5;
  m.aabb_min = {2.5, -2.5, 0.0};
  m.aabb_max = {3.5, -1.5, 1.0};
  m.is_visual = true;
  m.is_light = false;
  m.has_local_aabb = true;
  m.local_aabb_min = {-0.5, -0.5, -0.5};
  m.local_aabb_max = {0.5, 0.5, 0.5};
  rep.entries.push_back(m);

  SceneMetaEntry link;
  link.entity_id = 11;
  link.visual_id = 101;
  link.parent_id = 100;
  link.name = "box_link";
  link.has_local_aabb = false;
  rep.entries.push_back(link);

  const auto bytes = Encode(rep);
  SceneMetaReply out;
  ASSERT_TRUE(Decode(bytes.data(), bytes.size(), out));
  EXPECT_EQ(4u, out.world_epoch);
  EXPECT_EQ(99u, out.latest_seq);
  ASSERT_EQ(2u, out.entries.size());
  EXPECT_EQ(10u, out.entries[0].entity_id);
  EXPECT_EQ(0u, out.entries[0].parent_id);
  EXPECT_TRUE(out.entries[0].has_local_aabb);
  EXPECT_DOUBLE_EQ(-0.5, out.entries[0].local_aabb_min.x);
  EXPECT_DOUBLE_EQ(0.5, out.entries[0].local_aabb_max.z);
  EXPECT_EQ(100u, out.entries[1].parent_id);
  EXPECT_FALSE(out.entries[1].has_local_aabb);

  // Truncated SceneMetaReply must fail cleanly
  SceneMetaReply bad;
  EXPECT_FALSE(Decode(bytes.data(), bytes.size() - 1, bad));
}

/////////////////////////////////////////////////
TEST(RemoteProtocolTest, ExternalBufferDescriptorRoundTripAndReset)
{
  SensorBatchResult res;
  res.world_epoch = 2;
  res.batch_seq = 55;
  res.sim_time = 1.5;

  SensorResultItem item;
  item.sensor_id = 42;
  item.kind = SensorKind::RgbdCamera;
  item.width = 640;
  item.height = 480;
  item.output_mask = kSensorOutRgb | kSensorOutDepth;

  item.rgb_buf.kind = BufferKind::IosurfaceRing;
  item.rgb_buf.pool_id = 42;
  item.rgb_buf.slot_index = 2;
  item.rgb_buf.generation = 3;
  item.rgb_buf.frame_seq = 1001;
  item.rgb_buf.byte_offset = 16384;
  item.rgb_buf.byte_length = 640u * 480u * 3u;
  item.rgb_buf.width = 640;
  item.rgb_buf.height = 480;
  item.rgb_buf.stride_bytes = 640u * 3u;
  item.rgb_buf.pixel_format = 4;
  item.rgb_buf.iosurface_id = 8888;
  item.rgb_buf.sync_timeline_val = 1001;

  item.depth_buf.kind = BufferKind::PosixShmRing;
  item.depth_buf.pool_id = 43;
  item.depth_buf.slot_index = 1;
  item.depth_buf.generation = 1;
  item.depth_buf.frame_seq = 1001;
  item.depth_buf.byte_offset = 16384 + 921600;
  item.depth_buf.byte_length = 640u * 480u * 4u;
  item.depth_buf.width = 640;
  item.depth_buf.height = 480;
  item.depth_buf.stride_bytes = 640u * 4u;
  item.depth_buf.dma_buf_fd = 17;
  item.depth_buf.pool_name = "/gz_sb_deadbeef_43_1";

  res.results.push_back(item);

  const auto bytes = Encode(res);
  EXPECT_EQ(EncodedSize(res), bytes.size());
  // Zero-copy batch reply for 640x480 RGB-D must be tiny (< 300 bytes vs 2.15 MB!)
  EXPECT_LT(bytes.size(), 300u);

  std::vector<uint8_t> direct(EncodedSize(res), 0u);
  EXPECT_EQ(direct.size(), EncodeInto(res, direct.data(), direct.size()));
  EXPECT_EQ(bytes, direct);

  SensorBatchResult out;
  ASSERT_TRUE(Decode(bytes.data(), bytes.size(), out));
  ASSERT_EQ(1u, out.results.size());
  EXPECT_TRUE(out.results[0].rgb_data.empty());
  EXPECT_TRUE(out.results[0].depth_data.empty());
  EXPECT_EQ(BufferKind::IosurfaceRing, out.results[0].rgb_buf.kind);
  EXPECT_EQ(8888u, out.results[0].rgb_buf.iosurface_id);
  EXPECT_EQ(1001u, out.results[0].rgb_buf.frame_seq);
  EXPECT_EQ(BufferKind::PosixShmRing, out.results[0].depth_buf.kind);
  EXPECT_EQ("/gz_sb_deadbeef_43_1", out.results[0].depth_buf.pool_name);
  EXPECT_EQ(17, out.results[0].depth_buf.dma_buf_fd);
  EXPECT_EQ(BufferKind::InlineCpu, out.results[0].intensity_buf.kind);
  EXPECT_EQ(BufferKind::InlineCpu, out.results[0].thermal_buf.kind);
  EXPECT_EQ(BufferKind::InlineCpu, out.results[0].semantic_buf.kind);

  // Reusing `out` to decode an inline-only result must clear prior descriptors
  SensorBatchResult inlineRes;
  SensorResultItem inlineItem;
  inlineItem.sensor_id = 42;
  inlineItem.rgb_data = {1, 2, 3};
  inlineRes.results.push_back(inlineItem);
  const auto inlineBytes = Encode(inlineRes);
  ASSERT_TRUE(Decode(inlineBytes.data(), inlineBytes.size(), out));
  ASSERT_EQ(1u, out.results.size());
  EXPECT_EQ(BufferKind::InlineCpu, out.results[0].rgb_buf.kind);
  EXPECT_FALSE(out.results[0].rgb_buf.IsExternal());
  EXPECT_EQ(0u, out.results[0].rgb_buf.iosurface_id);
  EXPECT_TRUE(out.results[0].depth_buf.pool_name.empty());
}

/////////////////////////////////////////////////
TEST(RemoteProtocolTest, RendererSettingsRoundTripAndWireLayout)
{
  EXPECT_EQ("gz/render/v2/demo/rpc/renderer_settings",
            topics::RendererSettingsQuery("demo"));

  RendererSettingsRequest req;
  req.op = static_cast<uint8_t>(RendererSettingsOp::SetFeatures);
  req.quality_tier = static_cast<uint8_t>(QualityTier::Ultra);
  req.feature_mask = kFeatureIbl | kFeatureSsao | kFeatureGi;
  req.feature_values = kFeatureIbl | kFeatureGi;
  req.has_exposure_ev = 1;
  req.exposure_ev = -0.75f;
  req.has_ibl_intensity = 1;
  req.ibl_intensity = 1.4f;

  const auto reqBytes = Encode(req);
  // 16-byte MsgHeader + 20-byte fixed body = 36 bytes
  ASSERT_EQ(36u, reqBytes.size());

  MsgHeader hdr;
  ASSERT_TRUE(PeekMsgHeader(reqBytes.data(), reqBytes.size(), hdr));
  EXPECT_EQ(static_cast<uint16_t>(MsgType::RendererSettingsRequest),
            hdr.msg_type);
  EXPECT_EQ(20u, hdr.payload_bytes);

  RendererSettingsRequest reqOut;
  ASSERT_TRUE(Decode(reqBytes.data(), reqBytes.size(), reqOut));
  EXPECT_EQ(req.op, reqOut.op);
  EXPECT_EQ(req.quality_tier, reqOut.quality_tier);
  EXPECT_EQ(req.feature_mask, reqOut.feature_mask);
  EXPECT_EQ(req.feature_values, reqOut.feature_values);
  EXPECT_EQ(req.has_exposure_ev, reqOut.has_exposure_ev);
  EXPECT_FLOAT_EQ(req.exposure_ev, reqOut.exposure_ev);
  EXPECT_EQ(req.has_ibl_intensity, reqOut.has_ibl_intensity);
  EXPECT_FLOAT_EQ(req.ibl_intensity, reqOut.ibl_intensity);
  EXPECT_FALSE(Decode(reqBytes.data(), reqBytes.size() - 1, reqOut));

  RendererSettingsReply rep;
  rep.ok = 1;
  rep.error = "";
  rep.current.quality_tier = static_cast<uint8_t>(QualityTier::Ultra);
  rep.current.enabled_features =
      kFeatureIbl | kFeatureBloom | kFeatureAgx | kFeatureShadows | kFeatureGi;
  rep.current.supported_features =
      kFeatureIbl | kFeatureSsao | kFeatureBloom | kFeatureAgx |
      kFeatureShadows | kFeatureMsaa | kFeatureGi | kFeatureExposure |
      kFeatureIblIntensity | kFeatureQualityTiers;
  rep.current.exposure_ev = -0.75f;
  rep.current.ibl_intensity = 1.4f;
  rep.current.backend_name = "Bevy 0.20";

  const auto repBytes = Encode(rep);
  ASSERT_TRUE(PeekMsgHeader(repBytes.data(), repBytes.size(), hdr));
  EXPECT_EQ(static_cast<uint16_t>(MsgType::RendererSettingsReply),
            hdr.msg_type);

  RendererSettingsReply repOut;
  ASSERT_TRUE(Decode(repBytes.data(), repBytes.size(), repOut));
  EXPECT_EQ(1u, repOut.ok);
  EXPECT_EQ("", repOut.error);
  EXPECT_EQ(rep.current.quality_tier, repOut.current.quality_tier);
  EXPECT_EQ(rep.current.enabled_features, repOut.current.enabled_features);
  EXPECT_EQ(rep.current.supported_features, repOut.current.supported_features);
  EXPECT_FLOAT_EQ(rep.current.exposure_ev, repOut.current.exposure_ev);
  EXPECT_FLOAT_EQ(rep.current.ibl_intensity, repOut.current.ibl_intensity);
  EXPECT_EQ("Bevy 0.20", repOut.current.backend_name);
  EXPECT_FALSE(Decode(repBytes.data(), repBytes.size() - 1, repOut));
}

/////////////////////////////////////////////////
TEST(RemoteProtocolTest, BoundingBoxResultRoundTripAndBackwardCompat)
{
  // Wire enum values frozen by Phase 2 contract
  EXPECT_EQ(0u, static_cast<uint8_t>(BoundingBoxKind::Visible2D));
  EXPECT_EQ(1u, static_cast<uint8_t>(BoundingBoxKind::Full2D));
  EXPECT_EQ(2u, static_cast<uint8_t>(BoundingBoxKind::Box3D));
  EXPECT_EQ(1u << 7, kSensorOutBoundingBoxes);
  EXPECT_EQ(1ull << 10, kCapBoundingBox);
  EXPECT_EQ(1ull << 11, kCapWideAngle);

  // 1. Round-trip with kSensorOutBoundingBoxes set (2 boxes: 2D + 3D)
  SensorBatchResult res;
  res.world_epoch = 5;
  res.batch_seq = 123;
  res.sim_time = 4.25;

  SensorResultItem item;
  item.sensor_id = 88;
  item.kind = SensorKind::BoundingBoxCamera;
  item.width = 640;
  item.height = 480;
  item.output_mask = kSensorOutBoundingBoxes;

  BoundingBoxResult b2d;
  b2d.label = 7;
  b2d.center[0] = 320.5f;
  b2d.center[1] = 240.0f;
  b2d.center[2] = 0.0f;
  b2d.size[0] = 100.0f;
  b2d.size[1] = 80.0f;
  b2d.size[2] = 0.0f;
  b2d.orientation[0] = 0.0f;
  b2d.orientation[1] = 0.0f;
  b2d.orientation[2] = 0.0f;
  b2d.orientation[3] = 1.0f;

  BoundingBoxResult b3d;
  b3d.label = 12;
  b3d.center[0] = 0.5f;
  b3d.center[1] = -0.25f;
  b3d.center[2] = -3.5f;
  b3d.size[0] = 1.2f;
  b3d.size[1] = 0.8f;
  b3d.size[2] = 2.0f;
  b3d.orientation[0] = 0.0f;
  b3d.orientation[1] = 0.70710678f;
  b3d.orientation[2] = 0.0f;
  b3d.orientation[3] = 0.70710678f;

  item.bounding_boxes = {b2d, b3d};
  res.results.push_back(item);

  const auto bytes = Encode(res);
  EXPECT_EQ(EncodedSize(res), bytes.size());
  std::vector<uint8_t> direct(EncodedSize(res), 0u);
  EXPECT_EQ(direct.size(), EncodeInto(res, direct.data(), direct.size()));
  EXPECT_EQ(bytes, direct);

  SensorBatchResult out;
  ASSERT_TRUE(Decode(bytes.data(), bytes.size(), out));
  ASSERT_EQ(1u, out.results.size());
  EXPECT_EQ(kSensorOutBoundingBoxes, out.results[0].output_mask);
  ASSERT_EQ(2u, out.results[0].bounding_boxes.size());
  EXPECT_EQ(7u, out.results[0].bounding_boxes[0].label);
  EXPECT_FLOAT_EQ(320.5f, out.results[0].bounding_boxes[0].center[0]);
  EXPECT_FLOAT_EQ(80.0f, out.results[0].bounding_boxes[0].size[1]);
  EXPECT_EQ(12u, out.results[0].bounding_boxes[1].label);
  EXPECT_FLOAT_EQ(-3.5f, out.results[0].bounding_boxes[1].center[2]);
  EXPECT_FLOAT_EQ(0.70710678f, out.results[0].bounding_boxes[1].orientation[1]);
  EXPECT_FLOAT_EQ(0.70710678f, out.results[0].bounding_boxes[1].orientation[3]);

  // Truncated bounding-box payload must be rejected
  SensorBatchResult bad;
  EXPECT_FALSE(Decode(bytes.data(), bytes.size() - 1, bad));
  EXPECT_FALSE(Decode(bytes.data(), bytes.size() - 44, bad));

  // 2. Empty bounding box list with kSensorOutBoundingBoxes set encodes 4B count=0
  SensorBatchResult emptyBoxRes = res;
  emptyBoxRes.results[0].bounding_boxes.clear();
  const auto emptyBoxBytes = Encode(emptyBoxRes);
  EXPECT_EQ(bytes.size() - 2u * 44u, emptyBoxBytes.size());
  ASSERT_TRUE(Decode(emptyBoxBytes.data(), emptyBoxBytes.size(), out));
  ASSERT_EQ(1u, out.results.size());
  EXPECT_TRUE(out.results[0].bounding_boxes.empty());

  // 3. Backward compatibility: without kSensorOutBoundingBoxes bit, 0 extra
  // bytes are emitted (4 bytes smaller than emptyBoxBytes) and reusing `out`
  // clears any prior bounding_boxes!
  SensorBatchResult legacyRes;
  SensorResultItem legacyItem;
  legacyItem.sensor_id = 88;
  legacyItem.kind = SensorKind::BoundingBoxCamera;
  legacyItem.width = 640;
  legacyItem.height = 480;
  legacyItem.output_mask = 0u;
  legacyRes.results.push_back(legacyItem);
  const auto legacyBytes = Encode(legacyRes);
  EXPECT_EQ(emptyBoxBytes.size() - 4u, legacyBytes.size());

  // Re-decode into `out` after loading boxes to verify stale boxes are cleared
  ASSERT_TRUE(Decode(bytes.data(), bytes.size(), out));
  ASSERT_EQ(2u, out.results[0].bounding_boxes.size());
  ASSERT_TRUE(Decode(legacyBytes.data(), legacyBytes.size(), out));
  ASSERT_EQ(1u, out.results.size());
  EXPECT_TRUE(out.results[0].bounding_boxes.empty());
}
