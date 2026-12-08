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
#ifndef GZ_RENDERING_REMOTE_REMOTEPROTOCOL_HH_
#define GZ_RENDERING_REMOTE_REMOTEPROTOCOL_HH_

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>
#include <string_view>
#include <type_traits>
#include <vector>

#include "gz/rendering/config.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    namespace remote
    {
      /// \brief Wire Protocol v2 magic ("GZR2").
      static constexpr uint32_t kProtocolMagic = 0x475A5232u;

      /// \brief Wire Protocol v2 version number.
      static constexpr uint16_t kProtocolVersion = 2u;

      /// \brief Size of the binary packet envelope header in bytes.
      static constexpr size_t kMsgHeaderBytes = 16u;

      /// \brief Zenoh key expressions for Wire Protocol v2.
      namespace topics
      {
        inline std::string Prefix(const std::string &_session)
        {
          return "gz/render/v2/" +
              (_session.empty() ? std::string("default") : _session);
        }

        // Request-Reply Queryables (Zenoh z_declare_queryable / z_get)
        inline std::string HandshakeQuery(const std::string &_session)
        {
          return Prefix(_session) + "/rpc/handshake";
        }
        inline std::string SnapshotQuery(const std::string &_session)
        {
          return Prefix(_session) + "/rpc/snapshot";
        }
        inline std::string SceneMetaQuery(const std::string &_session)
        {
          return Prefix(_session) + "/rpc/scene_meta";
        }
        inline std::string RayPickQuery(const std::string &_session)
        {
          return Prefix(_session) + "/rpc/ray_pick";
        }
        inline std::string SensorBatchQuery(const std::string &_session)
        {
          return Prefix(_session) + "/rpc/sensor_batch";
        }
        inline std::string AssetBlobQuery(const std::string &_session)
        {
          return Prefix(_session) + "/rpc/asset_blob";
        }
        inline std::string ViewportConfigQuery(const std::string &_session)
        {
          return Prefix(_session) + "/rpc/viewport_config";
        }
        inline std::string RendererSettingsQuery(const std::string &_session)
        {
          return Prefix(_session) + "/rpc/renderer_settings";
        }

        // Reliable Pub/Sub (Z_CONGESTION_CONTROL_BLOCK)
        inline std::string SceneDeltaPub(const std::string &_session)
        {
          return Prefix(_session) + "/pub/scene_delta";
        }
        inline std::string ClientDisconnectPub(const std::string &_session)
        {
          return Prefix(_session) + "/pub/client_disconnect";
        }
        inline std::string ViewportNotifyPub(
            const std::string &_session, uint64_t _cameraId)
        {
          return Prefix(_session) + "/pub/viewport_notify/" +
              std::to_string(_cameraId);
        }
        inline std::string ViewportNotifyWildcard(const std::string &_session)
        {
          return Prefix(_session) + "/pub/viewport_notify/*";
        }
      }  // namespace topics

      /// \brief Well-known PropertyKV keys for photorealistic/RT extensions.
      namespace props
      {
        // PBR / MaterialX / USD material extensions
        inline constexpr const char *kMaterialXUri = "materialx_uri";
        inline constexpr const char *kUsdMaterialPath = "usd_material_path";
        inline constexpr const char *kClearcoat = "clearcoat";
        inline constexpr const char *kClearcoatRoughness = "clearcoat_roughness";
        inline constexpr const char *kTransmission = "transmission";
        inline constexpr const char *kIor = "ior";
        inline constexpr const char *kSubsurface = "subsurface";
        inline constexpr const char *kAnisotropy = "anisotropy";
        inline constexpr const char *kSheen = "sheen";
        inline constexpr const char *kAoMap = "ao_map";
        inline constexpr const char *kHeightMap = "height_map";

        // Area lights & IES extensions
        inline constexpr const char *kAreaWidth = "area_width";
        inline constexpr const char *kAreaHeight = "area_height";
        inline constexpr const char *kAreaRadius = "area_radius";
        inline constexpr const char *kIesProfileUri = "ies_profile_uri";
        inline constexpr const char *kLuminousFlux = "luminous_flux";
        inline constexpr const char *kSpreadAngle = "spread_angle";
        inline constexpr const char *kColorTempK = "color_temp_k";

        // Environment / Sky extensions
        inline constexpr const char *kHdriUri = "hdri_uri";
        inline constexpr const char *kHdriIntensity = "hdri_intensity";
        inline constexpr const char *kNishitaSunElevation = "nishita_sun_elevation";
        inline constexpr const char *kNishitaSunAzimuth = "nishita_sun_azimuth";
        inline constexpr const char *kNishitaTurbidity = "nishita_turbidity";

        // Physical camera extensions
        inline constexpr const char *kExposureEv = "exposure_ev";
        inline constexpr const char *kApertureFstop = "aperture_fstop";
        inline constexpr const char *kFocusDistance = "focus_distance";
        inline constexpr const char *kTonemapper = "tonemapper";

        // Per-node sensor metadata extensions (NodeUpsert::properties)
        inline constexpr const char *kLaserRetro = "laser_retro";
        inline constexpr const char *kTemperatureMapUri = "temperature_map_uri";
        inline constexpr const char *kTemperatureMin = "temperature_min";
        inline constexpr const char *kTemperatureMax = "temperature_max";
        inline constexpr const char *kTopLevelNodeId = "top_level_node_id";

        // Per-sensor configuration extensions (SensorUpsert::properties)
        inline constexpr const char *kAntiAliasing = "anti_aliasing";
        inline constexpr const char *kAspectRatio = "aspect_ratio";
        inline constexpr const char *kBackgroundColor = "background_color";
        inline constexpr const char *kProjectionMatrix = "projection_matrix";
        inline constexpr const char *kThermalAmbientRange = "thermal_ambient_range";
        inline constexpr const char *kThermalHeatSourceRange = "thermal_heat_source_range";
        inline constexpr const char *kSegBackgroundLabel = "seg_background_label";
        inline constexpr const char *kSegBackgroundColor = "seg_background_color";
        inline constexpr const char *kSegColoredMap = "seg_colored_map";
        inline constexpr const char *kBboxType = "bbox_type";
        inline constexpr const char *kLensType = "lens_type";
        inline constexpr const char *kLensC1 = "lens_c1";
        inline constexpr const char *kLensC2 = "lens_c2";
        inline constexpr const char *kLensC3 = "lens_c3";
        inline constexpr const char *kLensF = "lens_f";
        inline constexpr const char *kLensFun = "lens_fun";
        inline constexpr const char *kLensCutoffAngle = "lens_cutoff_angle";
        inline constexpr const char *kLensScaleToHfov = "lens_scale_to_hfov";
        inline constexpr const char *kLensEnvTextureSize = "lens_env_texture_size";
      }  // namespace props

      enum class MsgType : uint16_t
      {
        HandshakeRequest    = 1,
        HandshakeReply      = 2,
        AssetBlobRequest    = 3,
        AssetBlobReply      = 4,
        SceneDeltaBatch     = 5,
        SnapshotRequest     = 6,
        SnapshotChunk       = 7,
        SceneMetaRequest    = 8,
        SceneMetaReply      = 9,
        RayPickRequest      = 10,
        RayPickReply        = 11,
        SensorBatchTrigger  = 12,
        SensorBatchResult   = 13,
        ViewportConfig      = 14,
        ViewportConfigReply = 15,
        ViewportFrameNotify     = 16,
        ClientDisconnect        = 17,
        RendererSettingsRequest = 18,
        RendererSettingsReply   = 19,
      };

      enum class QualityTier : uint8_t
      {
        Low    = 0,
        Medium = 1,
        High   = 2,
        Ultra  = 3,
      };

      enum RendererFeatureFlags : uint32_t
      {
        kFeatureIbl          = 1u << 0,
        kFeatureSsao         = 1u << 1,
        kFeatureBloom        = 1u << 2,
        kFeatureAgx          = 1u << 3,
        kFeatureShadows      = 1u << 4,
        kFeatureMsaa         = 1u << 5,
        kFeatureGi           = 1u << 6,
        kFeatureExposure     = 1u << 7,
        kFeatureIblIntensity = 1u << 8,
        kFeatureQualityTiers = 1u << 9,
      };

      enum class RendererSettingsOp : uint8_t
      {
        Get           = 0,
        SetTier       = 1,
        SetFeatures   = 2,
        ResetDefaults = 3,
      };

      enum class ClientRole : uint8_t
      {
        Authoritative = 0,
        OverlayClient = 1,
        Standalone    = 2,
      };

      enum FrameTransportFlags : uint32_t
      {
        kTransportShm         = 1u << 0,
        kTransportVideo       = 1u << 1,
        kTransportGpuZeroCopy = 1u << 2,
        kTransportInProc      = 1u << 3,
      };

      enum CapabilitiesFlags : uint64_t
      {
        kCapRayTracing   = 1ull << 0,
        kCapRayTable     = 1ull << 1,
        kCapMultiReturn  = 1ull << 2,
        kCapMaterialX    = 1ull << 3,
        kCapUsd          = 1ull << 4,
        kCapAreaLights   = 1ull << 5,
        kCapHdriSky      = 1ull << 6,
        kCapVideoStream  = 1ull << 7,
        kCapSegmentation = 1ull << 8,
        kCapThermal      = 1ull << 9,
        kCapBoundingBox  = 1ull << 10,
        kCapWideAngle    = 1ull << 11,
      };

      enum class AssetKind : uint8_t
      {
        Unknown        = 0,
        MeshGltf       = 1,
        MeshUsd        = 2,
        MeshCollada    = 3,
        MeshObj        = 4,
        MeshStl        = 5,
        Texture2D      = 6,
        EnvironmentHdr = 7,
        MaterialX      = 8,
        IesProfile     = 9,
      };

      enum class PropertyValueType : uint8_t
      {
        Bool    = 0,
        Int64   = 1,
        Float32 = 2,
        Float64 = 3,
        Vec2f   = 4,
        Vec3f   = 5,
        Vec4f   = 6,
        String  = 7,
        Bytes   = 8,
      };

      enum class GeometryKind : uint8_t
      {
        None       = 0,
        Box        = 1,
        Sphere     = 2,
        Cylinder   = 3,
        Capsule    = 4,
        Cone       = 5,
        Plane      = 6,
        MeshUri    = 7,
        MeshInline = 8,
        Heightmap  = 9,
        Text       = 10,
      };

      enum class DynamicPrimType : uint8_t
      {
        Points        = 0,
        Lines         = 1,
        LineStrip     = 2,
        Triangles     = 3,
        TriangleStrip = 4,
        TriangleFan   = 5,
      };

      enum class AlphaMode : uint8_t
      {
        Opaque = 0,
        Mask   = 1,
        Blend  = 2,
      };

      enum class LightKind : uint8_t
      {
        Directional = 0,
        Point       = 1,
        Spot        = 2,
        RectArea    = 3,
        DiskArea    = 4,
        SphereArea  = 5,
      };

      enum class SensorKind : uint8_t
      {
        Camera             = 0,
        DepthCamera        = 1,
        RgbdCamera         = 2,
        GpuRays            = 3,
        ThermalCamera      = 4,
        SegmentationCamera = 5,
        WideAngleCamera    = 6,
        BoundingBoxCamera  = 7,
      };

      enum SensorOutputMask : uint32_t
      {
        kSensorOutRgb           = 1u << 0,
        kSensorOutDepth         = 1u << 1,
        kSensorOutIntensity     = 1u << 2,
        kSensorOutReturnIndex   = 1u << 3,
        kSensorOutSemanticId    = 1u << 4,
        kSensorOutThermal       = 1u << 5,
        kSensorOutRgba          = 1u << 6,
        kSensorOutBoundingBoxes = 1u << 7,
      };

      /// \brief Wire-level bounding box mode carried in SensorUpsert::properties
      /// under props::kBboxType (Int64). Note: intentionally explicit rather
      /// than casting gz::rendering::BoundingBoxType raw.
      enum class BoundingBoxKind : uint8_t
      {
        Visible2D = 0,
        Full2D    = 1,
        Box3D     = 2,
      };

      /// \brief Backing memory transport for zero-copy external sensor planes.
      enum class BufferKind : uint8_t
      {
        InlineCpu         = 0,  // Inline std::vector payload in SensorResultItem
        PosixShmRing      = 1,  // Cross-platform 4-slot POSIX/Win32 SHM ring
        IosurfaceRing     = 2,  // macOS unified GPU+CPU IOSurface 4-slot ring
        DmaBufRing        = 3,  // Linux DMA-BUF ring contract (FD + sync timeline)
        CudaIpcRing       = 4,  // CUDA IPC ring contract (future)
        SharedArrayBuffer = 5,  // Browser SharedArrayBuffer 4-slot sub-ring (Wasm)
        InProcHeap        = 6,  // In-process ref-counted 16KiB-aligned heap ring
      };

      enum VisualFlagBits : uint32_t
      {
        kVisualFlagVisibilityMask = 1u << 0,
        kVisualFlagDepthCheck     = 1u << 1,
        kVisualFlagWireframe      = 1u << 2,
        kVisualFlagTransparency   = 1u << 3,
        kVisualFlagVisible        = 1u << 4,
        kVisualFlagCastShadows    = 1u << 5,
        kVisualFlagMaterial       = 1u << 6,
      };

      struct MsgHeader
      {
        uint32_t magic = kProtocolMagic;
        uint16_t version = kProtocolVersion;
        uint16_t msg_type = 0;
        uint32_t flags = 0;
        uint32_t payload_bytes = 0;
      };

      struct Vec3f
      {
        float x = 0.0f;
        float y = 0.0f;
        float z = 0.0f;
      };

      struct Vec3d
      {
        double x = 0.0;
        double y = 0.0;
        double z = 0.0;
      };

      struct Pose3d
      {
        double px = 0.0;
        double py = 0.0;
        double pz = 0.0;
        double qx = 0.0;
        double qy = 0.0;
        double qz = 0.0;
        double qw = 1.0;
      };

      /// \brief Typed key-value extension entry (PBR, area lights, sky, camera).
      struct PropertyKV
      {
        std::string key;
        PropertyValueType type = PropertyValueType::Float32;
        bool bool_val = false;
        int64_t int_val = 0;
        double double_val = 0.0;
        float vec_val[4] = {0.0f, 0.0f, 0.0f, 0.0f};
        std::string str_val;
        std::vector<uint8_t> bytes_val;

        static PropertyKV Bool(std::string _k, bool _v)
        {
          PropertyKV kv;
          kv.key = std::move(_k);
          kv.type = PropertyValueType::Bool;
          kv.bool_val = _v;
          return kv;
        }
        static PropertyKV Int64(std::string _k, int64_t _v)
        {
          PropertyKV kv;
          kv.key = std::move(_k);
          kv.type = PropertyValueType::Int64;
          kv.int_val = _v;
          return kv;
        }
        static PropertyKV Float(std::string _k, float _v)
        {
          PropertyKV kv;
          kv.key = std::move(_k);
          kv.type = PropertyValueType::Float32;
          kv.vec_val[0] = _v;
          return kv;
        }
        static PropertyKV Double(std::string _k, double _v)
        {
          PropertyKV kv;
          kv.key = std::move(_k);
          kv.type = PropertyValueType::Float64;
          kv.double_val = _v;
          return kv;
        }
        static PropertyKV Vec2(std::string _k, float _x, float _y)
        {
          PropertyKV kv;
          kv.key = std::move(_k);
          kv.type = PropertyValueType::Vec2f;
          kv.vec_val[0] = _x;
          kv.vec_val[1] = _y;
          return kv;
        }
        static PropertyKV Vec3(std::string _k, float _x, float _y, float _z)
        {
          PropertyKV kv;
          kv.key = std::move(_k);
          kv.type = PropertyValueType::Vec3f;
          kv.vec_val[0] = _x;
          kv.vec_val[1] = _y;
          kv.vec_val[2] = _z;
          return kv;
        }
        static PropertyKV Vec4(
            std::string _k, float _x, float _y, float _z, float _w)
        {
          PropertyKV kv;
          kv.key = std::move(_k);
          kv.type = PropertyValueType::Vec4f;
          kv.vec_val[0] = _x;
          kv.vec_val[1] = _y;
          kv.vec_val[2] = _z;
          kv.vec_val[3] = _w;
          return kv;
        }
        static PropertyKV String(std::string _k, std::string _v)
        {
          PropertyKV kv;
          kv.key = std::move(_k);
          kv.type = PropertyValueType::String;
          kv.str_val = std::move(_v);
          return kv;
        }
        static PropertyKV Bytes(std::string _k, std::vector<uint8_t> _v)
        {
          PropertyKV kv;
          kv.key = std::move(_k);
          kv.type = PropertyValueType::Bytes;
          kv.bytes_val = std::move(_v);
          return kv;
        }
      };

      /// \brief URI-first asset reference with content hash & kind.
      struct AssetRef
      {
        uint64_t asset_id = 0;
        AssetKind kind = AssetKind::Unknown;
        std::string uri;
        std::array<uint8_t, 32> sha256{};
        std::string submesh_name;
        bool center_submesh = false;

        bool Empty() const { return asset_id == 0 && uri.empty(); }
      };

      struct HandshakeRequest
      {
        uint16_t protocol_version = kProtocolVersion;
        ClientRole role = ClientRole::Standalone;
        uint64_t requested_capabilities = 0;
        uint32_t supported_transports = kTransportShm;
        std::string client_name;
        std::vector<std::string> asset_root_uris;
      };

      struct HandshakeReply
      {
        uint16_t protocol_version = kProtocolVersion;
        uint8_t accepted = 1;
        uint8_t authoritative_present = 0;
        uint64_t client_id = 0;
        uint64_t world_epoch = 0;
        uint64_t capabilities_mask = 0;
        uint32_t supported_transports = kTransportShm;
        std::array<uint8_t, 16> gpu_uuid{};
        std::string backend_name;
        std::string error_message;
      };

      struct AssetBlobRequest
      {
        uint64_t asset_id = 0;
        std::string uri;
      };

      struct AssetBlobReply
      {
        uint64_t asset_id = 0;
        uint8_t found = 0;
        AssetKind kind = AssetKind::Unknown;
        std::string extension;
        std::vector<uint8_t> data;
      };

      struct SceneConfigDelta
      {
        bool has_ambient = false;
        float ambient[4] = {0.4f, 0.4f, 0.4f, 1.0f};
        bool has_background = false;
        float background[4] = {0.2f, 0.2f, 0.2f, 1.0f};
        bool has_sky = false;
        uint8_t sky_enabled = 0;
        std::vector<PropertyKV> properties;
      };

      struct MaterialUpsert
      {
        uint64_t material_id = 0;
        std::string name;
        float ambient[4] = {0.4f, 0.4f, 0.4f, 1.0f};
        float diffuse[4] = {0.8f, 0.8f, 0.8f, 1.0f};
        float specular[4] = {0.1f, 0.1f, 0.1f, 1.0f};
        float emissive[4] = {0.0f, 0.0f, 0.0f, 1.0f};
        float shininess = 0.0f;
        float transparency = 0.0f;
        float metallic = 0.0f;
        float roughness = 0.5f;
        float alpha_cutoff = 0.5f;
        AlphaMode alpha_mode = AlphaMode::Opaque;
        bool lighting_enabled = true;
        bool depth_check_enabled = true;
        bool depth_write_enabled = true;
        bool double_sided = false;
        bool cast_shadows = true;
        bool receive_shadows = true;
        float render_order = 0.0f;
        AssetRef albedo_map;
        AssetRef normal_map;
        AssetRef roughness_map;
        AssetRef metalness_map;
        AssetRef emissive_map;
        AssetRef light_map;
        std::vector<PropertyKV> properties;
      };

      struct InlineMeshData
      {
        uint64_t mesh_id = 0;
        std::vector<float> positions;  // 3 floats per vertex
        std::vector<float> normals;    // 3 floats per vertex (optional)
        std::vector<float> uvs;        // 2 floats per vertex (optional)
        std::vector<uint32_t> indices;
      };

      struct NodeUpsert
      {
        uint64_t node_id = 0;
        uint64_t parent_id = 0;
        uint64_t entity_id = 0;
        std::string name;
        bool is_visual = false;
        Pose3d local_pose;
        Vec3d local_scale{1.0, 1.0, 1.0};
        GeometryKind geom_kind = GeometryKind::None;
        float geom_params[4] = {1.0f, 1.0f, 1.0f, 0.0f};
        AssetRef mesh_asset;
        bool has_inline_mesh = false;
        InlineMeshData inline_mesh;
        uint64_t material_id = 0;
        uint32_t visibility_flags = 0xFFFFFFFFu;
        bool visible = true;
        bool wireframe = false;
        bool cast_shadows = true;
        bool depth_check_enabled = true;
        float transparency = 0.0f;
        uint32_t label = 0;
        bool has_temperature = false;
        float temperature = 0.0f;
        std::string text_value;
        std::vector<PropertyKV> properties;
      };

      struct TransformUpdate
      {
        uint64_t node_id = 0;
        uint64_t parent_id = 0;
        bool reparent = false;
        Pose3d local_pose;
        Vec3d local_scale{1.0, 1.0, 1.0};
        Vec3f linear_velocity{0.0f, 0.0f, 0.0f};
        Vec3f angular_velocity{0.0f, 0.0f, 0.0f};
      };

      /// \brief Overlay Primitive 1: Dynamic procedural lines/points/triangles.
      struct DynamicGeometryUpsert
      {
        uint64_t geom_id = 0;
        uint64_t parent_visual_id = 0;
        uint64_t material_id = 0;
        DynamicPrimType prim_type = DynamicPrimType::Lines;
        float line_width = 1.0f;
        std::vector<float> positions;  // 3 floats per vertex
        std::vector<float> colors;     // 4 floats RGBA per vertex (optional)
        std::vector<uint32_t> indices; // optional
      };

      /// \brief Overlay Primitives 2-5: visibility_mask, depth_check,
      /// wireframe, transparency_override (usable on world/* or gui/* visuals).
      struct VisualFlagsUpdate
      {
        uint64_t visual_id = 0;
        uint64_t entity_id = 0;
        uint32_t mask_bits = 0;  // VisualFlagBits
        uint32_t visibility_mask = 0xFFFFFFFFu;
        bool depth_check_enabled = true;
        bool wireframe = false;
        bool visible = true;
        bool cast_shadows = true;
        float transparency_override = 0.0f;
        uint64_t material_id = 0;
      };

      struct LightUpsert
      {
        uint64_t light_id = 0;
        uint64_t parent_id = 0;
        std::string name;
        LightKind kind = LightKind::Point;
        Pose3d local_pose;
        Vec3f direction{0.0f, 0.0f, -1.0f};
        float diffuse[4] = {1.0f, 1.0f, 1.0f, 1.0f};
        float specular[4] = {1.0f, 1.0f, 1.0f, 1.0f};
        float intensity = 1.0f;
        float range = 20.0f;
        float atten_constant = 1.0f;
        float atten_linear = 0.0f;
        float atten_quadratic = 0.0f;
        float spot_inner_angle = 0.5f;
        float spot_outer_angle = 0.8f;
        float spot_falloff = 1.0f;
        bool cast_shadows = false;
        std::vector<PropertyKV> properties;
      };

      /// \brief Explicit hardware-RT rolling-shutter ray table extension.
      struct RayTableSpec
      {
        uint32_t ray_count = 0;
        uint8_t max_returns = 1;
        std::vector<float> ray_dirs;             // ray_count * 3
        std::vector<float> ray_origins;          // optional: ray_count * 3
        std::vector<int64_t> ray_time_offsets_ns;// optional: ray_count
      };

      struct SensorUpsert
      {
        uint64_t sensor_id = 0;
        uint64_t parent_id = 0;
        std::string name;
        SensorKind kind = SensorKind::Camera;
        bool is_viewport = false;
        Pose3d local_pose;
        uint32_t width = 640;
        uint32_t height = 480;
        uint32_t pixel_format = 0;
        double hfov = 1.0471975511965976;
        double near_clip = 0.05;
        double far_clip = 100.0;
        double depth_near = 0.0;
        double depth_far = 0.0;
        uint32_t visibility_mask = 0xFFFFFFFFu;
        uint32_t output_mask = kSensorOutRgb;
        double h_angle_min = -3.141592653589793;
        double h_angle_max = 3.141592653589793;
        double v_angle_min = 0.0;
        double v_angle_max = 0.0;
        uint32_t h_count = 640;
        uint32_t v_count = 1;
        double range_min = 0.08;
        double range_max = 10.0;
        bool has_ray_table = false;
        RayTableSpec ray_table;
        float thermal_min_temp = 0.0f;
        float thermal_max_temp = 0.0f;
        float thermal_resolution = 0.01f;
        float ambient_temp = 295.0f;
        uint8_t segmentation_type = 0;
        bool is_orthographic = false;
        std::vector<PropertyKV> properties;
      };

      struct SceneDeltaBatch
      {
        uint64_t client_id = 0;
        std::string namespace_prefix;  // "world" or "gui/<client_id>"
        uint64_t world_epoch = 0;
        uint64_t seq = 0;
        double sim_time = 0.0;
        bool clear_namespace = false;
        bool has_scene_config = false;
        SceneConfigDelta scene_config;
        std::vector<MaterialUpsert> materials;
        std::vector<NodeUpsert> nodes;
        std::vector<TransformUpdate> transforms;
        std::vector<LightUpsert> lights;
        std::vector<SensorUpsert> sensors;
        std::vector<DynamicGeometryUpsert> dynamic_geoms;
        std::vector<VisualFlagsUpdate> visual_flags;
        std::vector<uint64_t> destroy_nodes;
        std::vector<uint64_t> destroy_lights;
        std::vector<uint64_t> destroy_sensors;
        std::vector<uint64_t> destroy_materials;
        std::vector<uint64_t> destroy_dynamic_geoms;

        bool Empty() const
        {
          return !clear_namespace && !has_scene_config &&
              materials.empty() && nodes.empty() && transforms.empty() &&
              lights.empty() && sensors.empty() && dynamic_geoms.empty() &&
              visual_flags.empty() && destroy_nodes.empty() &&
              destroy_lights.empty() && destroy_sensors.empty() &&
              destroy_materials.empty() && destroy_dynamic_geoms.empty();
        }
      };

      struct SnapshotRequest
      {
        uint64_t client_id = 0;
        uint64_t known_epoch = 0;
        bool include_assets = false;
      };

      struct SnapshotChunk
      {
        uint64_t world_epoch = 0;
        uint32_t chunk_index = 0;
        uint32_t total_chunks = 1;
        SceneDeltaBatch batch;
      };

      struct SceneMetaEntry
      {
        uint64_t entity_id = 0;
        uint64_t visual_id = 0;
        uint64_t parent_id = 0;
        std::string name;
        Pose3d world_pose;
        Vec3d aabb_min{0.0, 0.0, 0.0};
        Vec3d aabb_max{0.0, 0.0, 0.0};
        bool is_visual = true;
        bool is_light = false;
        bool has_local_aabb = false;
        Vec3d local_aabb_min{0.0, 0.0, 0.0};
        Vec3d local_aabb_max{0.0, 0.0, 0.0};
      };

      struct SceneMetaRequest
      {
        uint64_t client_id = 0;
        uint64_t known_epoch = 0;
        uint64_t since_seq = 0;
      };

      struct SceneMetaReply
      {
        uint64_t world_epoch = 0;
        uint64_t latest_seq = 0;
        uint8_t authoritative_present = 0;
        std::vector<SceneMetaEntry> entries;
      };

      struct RayPickRequest
      {
        uint64_t client_id = 0;
        uint64_t camera_id = 0;
        float u = 0.5f;  // normalized [0, 1] left-to-right
        float v = 0.5f;  // normalized [0, 1] top-to-bottom
        uint32_t visibility_mask = 0xFFFFFFFFu;
        bool use_explicit_ray = false;
        Vec3d ray_origin{0.0, 0.0, 0.0};
        Vec3d ray_dir{1.0, 0.0, 0.0};
      };

      struct RayPickReply
      {
        uint8_t hit = 0;
        uint64_t entity_id = 0;
        uint64_t visual_id = 0;
        double hit_pos[3] = {0.0, 0.0, 0.0};
        double hit_normal[3] = {0.0, 0.0, 1.0};
        double distance = 0.0;
        std::string visual_name;
      };

      struct SensorTriggerItem
      {
        uint64_t sensor_id = 0;
        Pose3d world_pose;
        uint32_t output_mask = 0;
        uint32_t width = 0;
        uint32_t height = 0;
      };

      struct SensorBatchTrigger
      {
        uint64_t client_id = 0;
        uint64_t world_epoch = 0;
        uint64_t batch_seq = 0;
        double sim_time = 0.0;
        std::vector<SensorTriggerItem> items;
      };

      /// \brief Compact descriptor for a zero-copy external sensor buffer slot
      /// (macOS IOSurface, universal POSIX SHM, or Linux DMA-BUF contract).
      /// When kind == BufferKind::InlineCpu, serializes as a single 0x00 byte.
      struct ExternalBufferDescriptor
      {
        BufferKind kind = BufferKind::InlineCpu;
        uint32_t pool_id = 0;
        uint32_t slot_index = 0;
        uint32_t generation = 0;
        uint64_t frame_seq = 0;
        uint64_t byte_offset = 0;
        uint64_t byte_length = 0;
        uint32_t width = 0;
        uint32_t height = 0;
        uint32_t stride_bytes = 0;
        uint32_t pixel_format = 0;
        uint32_t iosurface_id = 0;
        int32_t dma_buf_fd = -1;
        uint64_t sync_timeline_val = 0;
        std::string pool_name;

        bool IsExternal() const
        {
          return kind != BufferKind::InlineCpu && byte_length > 0;
        }
      };

      /// \brief One detected 2D or 3D bounding box returned by
      /// SensorKind::BoundingBoxCamera (44 bytes LE on the wire).
      /// - For Visible2D / Full2D: center=(cx, cy, 0) and size=(w, h, 0) in
      ///   top-left pixel coordinates [0,width) x [0,height);
      ///   orientation=(0, 0, 0, 1).
      /// - For Box3D: center=(x, y, z) and orientation=(qx, qy, qz, qw) in
      ///   OpenGL/Ogre camera view coordinates (+X right, +Y up, -Z forward,
      ///   matching BaseCamera::ViewMatrix() & Ogre2BoundingBoxCamera), with
      ///   size=(sizeX, sizeY, sizeZ) in meters along the OBB's local axes.
      struct BoundingBoxResult
      {
        uint32_t label = 0;
        float center[3] = {0.0f, 0.0f, 0.0f};
        float size[3] = {0.0f, 0.0f, 0.0f};
        float orientation[4] = {0.0f, 0.0f, 0.0f, 1.0f};  // (qx, qy, qz, qw)
      };

      struct SensorResultItem
      {
        uint64_t sensor_id = 0;
        SensorKind kind = SensorKind::Camera;
        uint32_t width = 0;
        uint32_t height = 0;
        uint32_t output_mask = 0;
        uint32_t pixel_format = 0;
        float render_ms = 0.0f;
        std::vector<uint8_t> rgb_data;
        std::vector<float> depth_data;
        std::vector<float> intensity_data;
        std::vector<uint8_t> return_index_data;
        std::vector<uint32_t> semantic_id_data;
        std::vector<uint16_t> thermal_data;
        // Optional per-plane external buffer descriptors (zero-copy ring).
        // When kind != InlineCpu, the corresponding inline vector is empty.
        ExternalBufferDescriptor rgb_buf;
        ExternalBufferDescriptor depth_buf;
        ExternalBufferDescriptor intensity_buf;
        ExternalBufferDescriptor thermal_buf;
        ExternalBufferDescriptor semantic_buf;
        // Optional bounding boxes: serialized immediately after semantic_buf
        // ONLY when (output_mask & kSensorOutBoundingBoxes) != 0.
        std::vector<BoundingBoxResult> bounding_boxes;
      };

      struct SensorBatchResult
      {
        uint64_t world_epoch = 0;
        uint64_t batch_seq = 0;
        double sim_time = 0.0;
        std::vector<SensorResultItem> results;
      };

      struct ViewportConfig
      {
        uint64_t client_id = 0;
        uint64_t camera_id = 0;
        uint32_t width = 1280;
        uint32_t height = 720;
        uint32_t pixel_format = 0;  // ShmPixelFormat
        uint32_t requested_transport = kTransportShm;
        uint32_t visibility_mask = 0xFFFFFFFFu;
        Pose3d camera_pose;
        double hfov = 1.0471975511965976;
        double near_clip = 0.05;
        double far_clip = 1000.0;
        bool is_orthographic = false;
        bool active = true;
        std::vector<PropertyKV> properties;
      };

      struct ViewportConfigReply
      {
        uint8_t ok = 1;
        uint64_t camera_id = 0;
        uint32_t generation = 0;
        uint32_t width = 0;
        uint32_t height = 0;
        uint32_t pixel_format = 0;
        uint32_t active_transport = kTransportShm;
        std::string shm_name;
        std::string error_message;
      };

      struct ViewportFrameNotify
      {
        uint64_t camera_id = 0;
        uint32_t generation = 0;
        uint32_t latest_slot = 0;
        uint64_t frame_id = 0;
        uint32_t width = 0;
        uint32_t height = 0;
        uint32_t pixel_format = 0;
        float render_ms = 0.0f;
        float fps = 0.0f;
        std::string shm_name;
      };

      struct ClientDisconnect
      {
        uint64_t client_id = 0;
        std::string namespace_prefix;
      };

      struct RendererSettings
      {
        uint8_t quality_tier = static_cast<uint8_t>(QualityTier::High);
        uint32_t enabled_features = 0;
        uint32_t supported_features = 0;
        float exposure_ev = 0.0f;
        float ibl_intensity = 1.0f;
        std::string backend_name;
      };

      struct RendererSettingsRequest
      {
        uint8_t op = static_cast<uint8_t>(RendererSettingsOp::Get);
        uint8_t quality_tier = static_cast<uint8_t>(QualityTier::High);
        uint32_t feature_mask = 0;
        uint32_t feature_values = 0;
        uint8_t has_exposure_ev = 0;
        float exposure_ev = 0.0f;
        uint8_t has_ibl_intensity = 0;
        float ibl_intensity = 1.0f;
      };

      struct RendererSettingsReply
      {
        uint8_t ok = 1;
        std::string error;
        RendererSettings current;
      };

      /// \brief Deterministic 64-bit FNV-1a hash for asset/URI IDs.
      inline uint64_t HashAssetUri64(std::string_view _uri)
      {
        uint64_t h = 14695981039346656037ull;
        for (unsigned char c : _uri)
        {
          h ^= static_cast<uint64_t>(c);
          h *= 1099511628211ull;
        }
        return h == 0 ? 1ull : h;
      }

      /// \brief Compact little-endian binary writer.
      class ByteWriter
      {
        public: explicit ByteWriter(size_t _reserve = 256)
        {
          this->buf_.reserve(_reserve);
        }

        public: void BeginMsg(MsgType _type, uint32_t _flags = 0)
        {
          this->buf_.clear();
          this->WriteU32(kProtocolMagic);
          this->WriteU16(kProtocolVersion);
          this->WriteU16(static_cast<uint16_t>(_type));
          this->WriteU32(_flags);
          this->WriteU32(0u);  // placeholder for payload_bytes
        }

        public: std::vector<uint8_t> FinishMsg()
        {
          if (this->buf_.size() >= kMsgHeaderBytes)
          {
            const uint32_t payloadBytes =
                static_cast<uint32_t>(this->buf_.size() - kMsgHeaderBytes);
            this->buf_[12] = static_cast<uint8_t>(payloadBytes & 0xFFu);
            this->buf_[13] = static_cast<uint8_t>((payloadBytes >> 8) & 0xFFu);
            this->buf_[14] = static_cast<uint8_t>((payloadBytes >> 16) & 0xFFu);
            this->buf_[15] = static_cast<uint8_t>((payloadBytes >> 24) & 0xFFu);
          }
          return std::move(this->buf_);
        }

        public: void WriteU8(uint8_t _v) { this->buf_.push_back(_v); }
        public: void WriteBool(bool _v) { this->WriteU8(_v ? 1u : 0u); }

        public: void WriteU16(uint16_t _v)
        {
          this->buf_.push_back(static_cast<uint8_t>(_v & 0xFFu));
          this->buf_.push_back(static_cast<uint8_t>((_v >> 8) & 0xFFu));
        }

        public: void WriteU32(uint32_t _v)
        {
          this->buf_.push_back(static_cast<uint8_t>(_v & 0xFFu));
          this->buf_.push_back(static_cast<uint8_t>((_v >> 8) & 0xFFu));
          this->buf_.push_back(static_cast<uint8_t>((_v >> 16) & 0xFFu));
          this->buf_.push_back(static_cast<uint8_t>((_v >> 24) & 0xFFu));
        }

        public: void WriteU64(uint64_t _v)
        {
          for (int i = 0; i < 8; ++i)
            this->buf_.push_back(static_cast<uint8_t>((_v >> (i * 8)) & 0xFFu));
        }

        public: void WriteI64(int64_t _v)
        {
          uint64_t u = 0;
          std::memcpy(&u, &_v, sizeof(u));
          this->WriteU64(u);
        }

        public: void WriteF32(float _v)
        {
          uint32_t u = 0;
          std::memcpy(&u, &_v, sizeof(u));
          this->WriteU32(u);
        }

        public: void WriteF64(double _v)
        {
          uint64_t u = 0;
          std::memcpy(&u, &_v, sizeof(u));
          this->WriteU64(u);
        }

        public: void WriteRaw(const void *_data, size_t _len)
        {
          if (_len == 0)
            return;
          const auto *p = static_cast<const uint8_t *>(_data);
          this->buf_.insert(this->buf_.end(), p, p + _len);
        }

        public: void WriteString(const std::string &_s)
        {
          this->WriteU32(static_cast<uint32_t>(_s.size()));
          this->WriteRaw(_s.data(), _s.size());
        }

        public: void WriteBytes(const std::vector<uint8_t> &_b)
        {
          this->WriteU32(static_cast<uint32_t>(_b.size()));
          this->WriteRaw(_b.data(), _b.size());
        }

        public: template <typename T>
        void WritePodVec(const std::vector<T> &_v)
        {
          this->WriteU32(static_cast<uint32_t>(_v.size()));
          if (!_v.empty())
            this->WriteRaw(_v.data(), _v.size() * sizeof(T));
        }

        public: void WriteVec3f(const Vec3f &_v)
        {
          this->WriteF32(_v.x);
          this->WriteF32(_v.y);
          this->WriteF32(_v.z);
        }

        public: void WriteVec3d(const Vec3d &_v)
        {
          this->WriteF64(_v.x);
          this->WriteF64(_v.y);
          this->WriteF64(_v.z);
        }

        public: void WritePose3d(const Pose3d &_p)
        {
          this->WriteF64(_p.px);
          this->WriteF64(_p.py);
          this->WriteF64(_p.pz);
          this->WriteF64(_p.qx);
          this->WriteF64(_p.qy);
          this->WriteF64(_p.qz);
          this->WriteF64(_p.qw);
        }

        public: void WriteFloat4(const float _v[4])
        {
          for (int i = 0; i < 4; ++i)
            this->WriteF32(_v[i]);
        }

        private: std::vector<uint8_t> buf_;
      };

      /// \brief Bounds-checked little-endian binary reader.
      class ByteReader
      {
        public: ByteReader(const uint8_t *_data, size_t _len)
          : data_(_data), len_(_len) {}

        public: bool Ok() const { return this->ok_; }
        public: size_t Remaining() const
        {
          return (this->pos_ <= this->len_) ? (this->len_ - this->pos_) : 0u;
        }

        public: bool ReadHeader(MsgHeader &_hdr)
        {
          if (!this->ReadU32(_hdr.magic) ||
              !this->ReadU16(_hdr.version) ||
              !this->ReadU16(_hdr.msg_type) ||
              !this->ReadU32(_hdr.flags) ||
              !this->ReadU32(_hdr.payload_bytes))
          {
            return false;
          }
          if (_hdr.magic != kProtocolMagic ||
              _hdr.version != kProtocolVersion ||
              _hdr.payload_bytes > this->Remaining())
          {
            this->ok_ = false;
            return false;
          }
          // Restrict reader view to exact payload_bytes
          this->len_ = this->pos_ + _hdr.payload_bytes;
          return true;
        }

        public: bool ReadU8(uint8_t &_v)
        {
          if (this->Remaining() < 1) { this->ok_ = false; return false; }
          _v = this->data_[this->pos_++];
          return true;
        }

        public: bool ReadBool(bool &_v)
        {
          uint8_t u = 0;
          if (!this->ReadU8(u)) return false;
          _v = (u != 0);
          return true;
        }

        public: bool ReadU16(uint16_t &_v)
        {
          if (this->Remaining() < 2) { this->ok_ = false; return false; }
          _v = static_cast<uint16_t>(this->data_[this->pos_]) |
               (static_cast<uint16_t>(this->data_[this->pos_ + 1]) << 8);
          this->pos_ += 2;
          return true;
        }

        public: bool ReadU32(uint32_t &_v)
        {
          if (this->Remaining() < 4) { this->ok_ = false; return false; }
          _v = static_cast<uint32_t>(this->data_[this->pos_]) |
               (static_cast<uint32_t>(this->data_[this->pos_ + 1]) << 8) |
               (static_cast<uint32_t>(this->data_[this->pos_ + 2]) << 16) |
               (static_cast<uint32_t>(this->data_[this->pos_ + 3]) << 24);
          this->pos_ += 4;
          return true;
        }

        public: bool ReadU64(uint64_t &_v)
        {
          if (this->Remaining() < 8) { this->ok_ = false; return false; }
          _v = 0;
          for (int i = 0; i < 8; ++i)
            _v |= static_cast<uint64_t>(this->data_[this->pos_ + i]) << (i * 8);
          this->pos_ += 8;
          return true;
        }

        public: bool ReadI64(int64_t &_v)
        {
          uint64_t u = 0;
          if (!this->ReadU64(u)) return false;
          std::memcpy(&_v, &u, sizeof(_v));
          return true;
        }

        public: bool ReadF32(float &_v)
        {
          uint32_t u = 0;
          if (!this->ReadU32(u)) return false;
          std::memcpy(&_v, &u, sizeof(_v));
          return true;
        }

        public: bool ReadF64(double &_v)
        {
          uint64_t u = 0;
          if (!this->ReadU64(u)) return false;
          std::memcpy(&_v, &u, sizeof(_v));
          return true;
        }

        public: bool ReadRaw(void *_dst, size_t _len)
        {
          if (this->Remaining() < _len) { this->ok_ = false; return false; }
          if (_len > 0)
            std::memcpy(_dst, this->data_ + this->pos_, _len);
          this->pos_ += _len;
          return true;
        }

        public: bool ReadString(std::string &_s)
        {
          uint32_t n = 0;
          if (!this->ReadU32(n) || n > this->Remaining())
          {
            this->ok_ = false;
            return false;
          }
          _s.assign(reinterpret_cast<const char *>(this->data_ + this->pos_), n);
          this->pos_ += n;
          return true;
        }

        public: bool ReadBytes(std::vector<uint8_t> &_b)
        {
          uint32_t n = 0;
          if (!this->ReadU32(n) || n > this->Remaining())
          {
            this->ok_ = false;
            return false;
          }
          _b.resize(n);
          if (n > 0)
            std::memcpy(_b.data(), this->data_ + this->pos_, n);
          this->pos_ += n;
          return true;
        }

        public: template <typename T>
        bool ReadPodVec(std::vector<T> &_v)
        {
          uint32_t n = 0;
          if (!this->ReadU32(n))
            return false;
          const size_t bytes = static_cast<size_t>(n) * sizeof(T);
          if (n > (std::numeric_limits<size_t>::max() / sizeof(T)) ||
              bytes > this->Remaining())
          {
            this->ok_ = false;
            return false;
          }
          _v.resize(n);
          if (bytes > 0)
            std::memcpy(_v.data(), this->data_ + this->pos_, bytes);
          this->pos_ += bytes;
          return true;
        }

        public: bool ReadVec3f(Vec3f &_v)
        {
          return this->ReadF32(_v.x) && this->ReadF32(_v.y) && this->ReadF32(_v.z);
        }

        public: bool ReadVec3d(Vec3d &_v)
        {
          return this->ReadF64(_v.x) && this->ReadF64(_v.y) && this->ReadF64(_v.z);
        }

        public: bool ReadPose3d(Pose3d &_p)
        {
          return this->ReadF64(_p.px) && this->ReadF64(_p.py) &&
                 this->ReadF64(_p.pz) && this->ReadF64(_p.qx) &&
                 this->ReadF64(_p.qy) && this->ReadF64(_p.qz) &&
                 this->ReadF64(_p.qw);
        }

        public: bool ReadFloat4(float _v[4])
        {
          for (int i = 0; i < 4; ++i)
            if (!this->ReadF32(_v[i])) return false;
          return true;
        }

        private: const uint8_t *data_ = nullptr;
        private: size_t len_ = 0;
        private: size_t pos_ = 0;
        private: bool ok_ = true;
      };

      /// \brief Peek the wire envelope header without decoding payload.
      inline bool PeekMsgHeader(
          const uint8_t *_data, size_t _len, MsgHeader &_hdr)
      {
        ByteReader r(_data, _len);
        return r.ReadHeader(_hdr);
      }

      namespace wire
      {
        inline void WritePropertyKV(ByteWriter &_w, const PropertyKV &_kv)
        {
          _w.WriteString(_kv.key);
          _w.WriteU8(static_cast<uint8_t>(_kv.type));
          switch (_kv.type)
          {
            case PropertyValueType::Bool:    _w.WriteBool(_kv.bool_val); break;
            case PropertyValueType::Int64:   _w.WriteI64(_kv.int_val); break;
            case PropertyValueType::Float32: _w.WriteF32(_kv.vec_val[0]); break;
            case PropertyValueType::Float64: _w.WriteF64(_kv.double_val); break;
            case PropertyValueType::Vec2f:
              _w.WriteF32(_kv.vec_val[0]);
              _w.WriteF32(_kv.vec_val[1]);
              break;
            case PropertyValueType::Vec3f:
              _w.WriteF32(_kv.vec_val[0]);
              _w.WriteF32(_kv.vec_val[1]);
              _w.WriteF32(_kv.vec_val[2]);
              break;
            case PropertyValueType::Vec4f:
              _w.WriteFloat4(_kv.vec_val);
              break;
            case PropertyValueType::String:  _w.WriteString(_kv.str_val); break;
            case PropertyValueType::Bytes:   _w.WriteBytes(_kv.bytes_val); break;
            default: break;
          }
        }

        inline bool ReadPropertyKV(ByteReader &_r, PropertyKV &_kv)
        {
          uint8_t t = 0;
          if (!_r.ReadString(_kv.key) || !_r.ReadU8(t))
            return false;
          _kv.type = static_cast<PropertyValueType>(t);
          switch (_kv.type)
          {
            case PropertyValueType::Bool:    return _r.ReadBool(_kv.bool_val);
            case PropertyValueType::Int64:   return _r.ReadI64(_kv.int_val);
            case PropertyValueType::Float32: return _r.ReadF32(_kv.vec_val[0]);
            case PropertyValueType::Float64: return _r.ReadF64(_kv.double_val);
            case PropertyValueType::Vec2f:
              return _r.ReadF32(_kv.vec_val[0]) && _r.ReadF32(_kv.vec_val[1]);
            case PropertyValueType::Vec3f:
              return _r.ReadF32(_kv.vec_val[0]) &&
                     _r.ReadF32(_kv.vec_val[1]) &&
                     _r.ReadF32(_kv.vec_val[2]);
            case PropertyValueType::Vec4f:
              return _r.ReadFloat4(_kv.vec_val);
            case PropertyValueType::String:  return _r.ReadString(_kv.str_val);
            case PropertyValueType::Bytes:   return _r.ReadBytes(_kv.bytes_val);
            default: return false;
          }
        }

        inline void WriteProps(ByteWriter &_w, const std::vector<PropertyKV> &_p)
        {
          _w.WriteU32(static_cast<uint32_t>(_p.size()));
          for (const auto &kv : _p)
            WritePropertyKV(_w, kv);
        }

        inline bool ReadProps(ByteReader &_r, std::vector<PropertyKV> &_p)
        {
          uint32_t n = 0;
          if (!_r.ReadU32(n) || n > 65536u)
            return false;
          _p.resize(n);
          for (uint32_t i = 0; i < n; ++i)
            if (!ReadPropertyKV(_r, _p[i])) return false;
          return true;
        }

        inline void WriteAssetRef(ByteWriter &_w, const AssetRef &_a)
        {
          _w.WriteU64(_a.asset_id);
          _w.WriteU8(static_cast<uint8_t>(_a.kind));
          _w.WriteString(_a.uri);
          _w.WriteRaw(_a.sha256.data(), _a.sha256.size());
          _w.WriteString(_a.submesh_name);
          _w.WriteBool(_a.center_submesh);
        }

        inline bool ReadAssetRef(ByteReader &_r, AssetRef &_a)
        {
          uint8_t k = 0;
          if (!_r.ReadU64(_a.asset_id) || !_r.ReadU8(k) ||
              !_r.ReadString(_a.uri) ||
              !_r.ReadRaw(_a.sha256.data(), _a.sha256.size()) ||
              !_r.ReadString(_a.submesh_name) ||
              !_r.ReadBool(_a.center_submesh))
          {
            return false;
          }
          _a.kind = static_cast<AssetKind>(k);
          return true;
        }

        inline void WriteSceneConfig(ByteWriter &_w, const SceneConfigDelta &_c)
        {
          _w.WriteBool(_c.has_ambient);
          _w.WriteFloat4(_c.ambient);
          _w.WriteBool(_c.has_background);
          _w.WriteFloat4(_c.background);
          _w.WriteBool(_c.has_sky);
          _w.WriteU8(_c.sky_enabled);
          WriteProps(_w, _c.properties);
        }

        inline bool ReadSceneConfig(ByteReader &_r, SceneConfigDelta &_c)
        {
          return _r.ReadBool(_c.has_ambient) && _r.ReadFloat4(_c.ambient) &&
                 _r.ReadBool(_c.has_background) && _r.ReadFloat4(_c.background) &&
                 _r.ReadBool(_c.has_sky) && _r.ReadU8(_c.sky_enabled) &&
                 ReadProps(_r, _c.properties);
        }

        inline void WriteMaterial(ByteWriter &_w, const MaterialUpsert &_m)
        {
          _w.WriteU64(_m.material_id);
          _w.WriteString(_m.name);
          _w.WriteFloat4(_m.ambient);
          _w.WriteFloat4(_m.diffuse);
          _w.WriteFloat4(_m.specular);
          _w.WriteFloat4(_m.emissive);
          _w.WriteF32(_m.shininess);
          _w.WriteF32(_m.transparency);
          _w.WriteF32(_m.metallic);
          _w.WriteF32(_m.roughness);
          _w.WriteF32(_m.alpha_cutoff);
          _w.WriteU8(static_cast<uint8_t>(_m.alpha_mode));
          _w.WriteBool(_m.lighting_enabled);
          _w.WriteBool(_m.depth_check_enabled);
          _w.WriteBool(_m.depth_write_enabled);
          _w.WriteBool(_m.double_sided);
          _w.WriteBool(_m.cast_shadows);
          _w.WriteBool(_m.receive_shadows);
          _w.WriteF32(_m.render_order);
          WriteAssetRef(_w, _m.albedo_map);
          WriteAssetRef(_w, _m.normal_map);
          WriteAssetRef(_w, _m.roughness_map);
          WriteAssetRef(_w, _m.metalness_map);
          WriteAssetRef(_w, _m.emissive_map);
          WriteAssetRef(_w, _m.light_map);
          WriteProps(_w, _m.properties);
        }

        inline bool ReadMaterial(ByteReader &_r, MaterialUpsert &_m)
        {
          uint8_t am = 0;
          bool ok = _r.ReadU64(_m.material_id) && _r.ReadString(_m.name) &&
                    _r.ReadFloat4(_m.ambient) && _r.ReadFloat4(_m.diffuse) &&
                    _r.ReadFloat4(_m.specular) && _r.ReadFloat4(_m.emissive) &&
                    _r.ReadF32(_m.shininess) && _r.ReadF32(_m.transparency) &&
                    _r.ReadF32(_m.metallic) && _r.ReadF32(_m.roughness) &&
                    _r.ReadF32(_m.alpha_cutoff) && _r.ReadU8(am) &&
                    _r.ReadBool(_m.lighting_enabled) &&
                    _r.ReadBool(_m.depth_check_enabled) &&
                    _r.ReadBool(_m.depth_write_enabled) &&
                    _r.ReadBool(_m.double_sided) &&
                    _r.ReadBool(_m.cast_shadows) &&
                    _r.ReadBool(_m.receive_shadows) &&
                    _r.ReadF32(_m.render_order) &&
                    ReadAssetRef(_r, _m.albedo_map) &&
                    ReadAssetRef(_r, _m.normal_map) &&
                    ReadAssetRef(_r, _m.roughness_map) &&
                    ReadAssetRef(_r, _m.metalness_map) &&
                    ReadAssetRef(_r, _m.emissive_map) &&
                    ReadAssetRef(_r, _m.light_map) &&
                    ReadProps(_r, _m.properties);
          _m.alpha_mode = static_cast<AlphaMode>(am);
          return ok;
        }

        inline void WriteNode(ByteWriter &_w, const NodeUpsert &_n)
        {
          _w.WriteU64(_n.node_id);
          _w.WriteU64(_n.parent_id);
          _w.WriteU64(_n.entity_id);
          _w.WriteString(_n.name);
          _w.WriteBool(_n.is_visual);
          _w.WritePose3d(_n.local_pose);
          _w.WriteVec3d(_n.local_scale);
          _w.WriteU8(static_cast<uint8_t>(_n.geom_kind));
          _w.WriteFloat4(_n.geom_params);
          WriteAssetRef(_w, _n.mesh_asset);
          _w.WriteBool(_n.has_inline_mesh);
          if (_n.has_inline_mesh)
          {
            _w.WriteU64(_n.inline_mesh.mesh_id);
            _w.WritePodVec(_n.inline_mesh.positions);
            _w.WritePodVec(_n.inline_mesh.normals);
            _w.WritePodVec(_n.inline_mesh.uvs);
            _w.WritePodVec(_n.inline_mesh.indices);
          }
          _w.WriteU64(_n.material_id);
          _w.WriteU32(_n.visibility_flags);
          _w.WriteBool(_n.visible);
          _w.WriteBool(_n.wireframe);
          _w.WriteBool(_n.cast_shadows);
          _w.WriteBool(_n.depth_check_enabled);
          _w.WriteF32(_n.transparency);
          _w.WriteU32(_n.label);
          _w.WriteBool(_n.has_temperature);
          _w.WriteF32(_n.temperature);
          _w.WriteString(_n.text_value);
          WriteProps(_w, _n.properties);
        }

        inline bool ReadNode(ByteReader &_r, NodeUpsert &_n)
        {
          uint8_t gk = 0;
          if (!_r.ReadU64(_n.node_id) || !_r.ReadU64(_n.parent_id) ||
              !_r.ReadU64(_n.entity_id) || !_r.ReadString(_n.name) ||
              !_r.ReadBool(_n.is_visual) || !_r.ReadPose3d(_n.local_pose) ||
              !_r.ReadVec3d(_n.local_scale) || !_r.ReadU8(gk) ||
              !_r.ReadFloat4(_n.geom_params) ||
              !ReadAssetRef(_r, _n.mesh_asset) ||
              !_r.ReadBool(_n.has_inline_mesh))
          {
            return false;
          }
          _n.geom_kind = static_cast<GeometryKind>(gk);
          if (_n.has_inline_mesh)
          {
            if (!_r.ReadU64(_n.inline_mesh.mesh_id) ||
                !_r.ReadPodVec(_n.inline_mesh.positions) ||
                !_r.ReadPodVec(_n.inline_mesh.normals) ||
                !_r.ReadPodVec(_n.inline_mesh.uvs) ||
                !_r.ReadPodVec(_n.inline_mesh.indices))
            {
              return false;
            }
          }
          return _r.ReadU64(_n.material_id) &&
                 _r.ReadU32(_n.visibility_flags) &&
                 _r.ReadBool(_n.visible) &&
                 _r.ReadBool(_n.wireframe) &&
                 _r.ReadBool(_n.cast_shadows) &&
                 _r.ReadBool(_n.depth_check_enabled) &&
                 _r.ReadF32(_n.transparency) &&
                 _r.ReadU32(_n.label) &&
                 _r.ReadBool(_n.has_temperature) &&
                 _r.ReadF32(_n.temperature) &&
                 _r.ReadString(_n.text_value) &&
                 ReadProps(_r, _n.properties);
        }

        inline void WriteTransform(ByteWriter &_w, const TransformUpdate &_t)
        {
          _w.WriteU64(_t.node_id);
          _w.WriteU64(_t.parent_id);
          _w.WriteBool(_t.reparent);
          _w.WritePose3d(_t.local_pose);
          _w.WriteVec3d(_t.local_scale);
          _w.WriteVec3f(_t.linear_velocity);
          _w.WriteVec3f(_t.angular_velocity);
        }

        inline bool ReadTransform(ByteReader &_r, TransformUpdate &_t)
        {
          return _r.ReadU64(_t.node_id) && _r.ReadU64(_t.parent_id) &&
                 _r.ReadBool(_t.reparent) && _r.ReadPose3d(_t.local_pose) &&
                 _r.ReadVec3d(_t.local_scale) &&
                 _r.ReadVec3f(_t.linear_velocity) &&
                 _r.ReadVec3f(_t.angular_velocity);
        }

        inline void WriteDynamicGeom(
            ByteWriter &_w, const DynamicGeometryUpsert &_g)
        {
          _w.WriteU64(_g.geom_id);
          _w.WriteU64(_g.parent_visual_id);
          _w.WriteU64(_g.material_id);
          _w.WriteU8(static_cast<uint8_t>(_g.prim_type));
          _w.WriteF32(_g.line_width);
          _w.WritePodVec(_g.positions);
          _w.WritePodVec(_g.colors);
          _w.WritePodVec(_g.indices);
        }

        inline bool ReadDynamicGeom(ByteReader &_r, DynamicGeometryUpsert &_g)
        {
          uint8_t pt = 0;
          bool ok = _r.ReadU64(_g.geom_id) && _r.ReadU64(_g.parent_visual_id) &&
                    _r.ReadU64(_g.material_id) && _r.ReadU8(pt) &&
                    _r.ReadF32(_g.line_width) && _r.ReadPodVec(_g.positions) &&
                    _r.ReadPodVec(_g.colors) && _r.ReadPodVec(_g.indices);
          _g.prim_type = static_cast<DynamicPrimType>(pt);
          return ok;
        }

        inline void WriteVisualFlags(
            ByteWriter &_w, const VisualFlagsUpdate &_f)
        {
          _w.WriteU64(_f.visual_id);
          _w.WriteU64(_f.entity_id);
          _w.WriteU32(_f.mask_bits);
          _w.WriteU32(_f.visibility_mask);
          _w.WriteBool(_f.depth_check_enabled);
          _w.WriteBool(_f.wireframe);
          _w.WriteBool(_f.visible);
          _w.WriteBool(_f.cast_shadows);
          _w.WriteF32(_f.transparency_override);
          _w.WriteU64(_f.material_id);
        }

        inline bool ReadVisualFlags(ByteReader &_r, VisualFlagsUpdate &_f)
        {
          return _r.ReadU64(_f.visual_id) && _r.ReadU64(_f.entity_id) &&
                 _r.ReadU32(_f.mask_bits) && _r.ReadU32(_f.visibility_mask) &&
                 _r.ReadBool(_f.depth_check_enabled) &&
                 _r.ReadBool(_f.wireframe) && _r.ReadBool(_f.visible) &&
                 _r.ReadBool(_f.cast_shadows) &&
                 _r.ReadF32(_f.transparency_override) &&
                 _r.ReadU64(_f.material_id);
        }

        inline void WriteLight(ByteWriter &_w, const LightUpsert &_l)
        {
          _w.WriteU64(_l.light_id);
          _w.WriteU64(_l.parent_id);
          _w.WriteString(_l.name);
          _w.WriteU8(static_cast<uint8_t>(_l.kind));
          _w.WritePose3d(_l.local_pose);
          _w.WriteVec3f(_l.direction);
          _w.WriteFloat4(_l.diffuse);
          _w.WriteFloat4(_l.specular);
          _w.WriteF32(_l.intensity);
          _w.WriteF32(_l.range);
          _w.WriteF32(_l.atten_constant);
          _w.WriteF32(_l.atten_linear);
          _w.WriteF32(_l.atten_quadratic);
          _w.WriteF32(_l.spot_inner_angle);
          _w.WriteF32(_l.spot_outer_angle);
          _w.WriteF32(_l.spot_falloff);
          _w.WriteBool(_l.cast_shadows);
          WriteProps(_w, _l.properties);
        }

        inline bool ReadLight(ByteReader &_r, LightUpsert &_l)
        {
          uint8_t k = 0;
          bool ok = _r.ReadU64(_l.light_id) && _r.ReadU64(_l.parent_id) &&
                    _r.ReadString(_l.name) && _r.ReadU8(k) &&
                    _r.ReadPose3d(_l.local_pose) &&
                    _r.ReadVec3f(_l.direction) &&
                    _r.ReadFloat4(_l.diffuse) && _r.ReadFloat4(_l.specular) &&
                    _r.ReadF32(_l.intensity) && _r.ReadF32(_l.range) &&
                    _r.ReadF32(_l.atten_constant) &&
                    _r.ReadF32(_l.atten_linear) &&
                    _r.ReadF32(_l.atten_quadratic) &&
                    _r.ReadF32(_l.spot_inner_angle) &&
                    _r.ReadF32(_l.spot_outer_angle) &&
                    _r.ReadF32(_l.spot_falloff) &&
                    _r.ReadBool(_l.cast_shadows) &&
                    ReadProps(_r, _l.properties);
          _l.kind = static_cast<LightKind>(k);
          return ok;
        }

        inline void WriteSensor(ByteWriter &_w, const SensorUpsert &_s)
        {
          _w.WriteU64(_s.sensor_id);
          _w.WriteU64(_s.parent_id);
          _w.WriteString(_s.name);
          _w.WriteU8(static_cast<uint8_t>(_s.kind));
          _w.WriteBool(_s.is_viewport);
          _w.WritePose3d(_s.local_pose);
          _w.WriteU32(_s.width);
          _w.WriteU32(_s.height);
          _w.WriteU32(_s.pixel_format);
          _w.WriteF64(_s.hfov);
          _w.WriteF64(_s.near_clip);
          _w.WriteF64(_s.far_clip);
          _w.WriteF64(_s.depth_near);
          _w.WriteF64(_s.depth_far);
          _w.WriteU32(_s.visibility_mask);
          _w.WriteU32(_s.output_mask);
          _w.WriteF64(_s.h_angle_min);
          _w.WriteF64(_s.h_angle_max);
          _w.WriteF64(_s.v_angle_min);
          _w.WriteF64(_s.v_angle_max);
          _w.WriteU32(_s.h_count);
          _w.WriteU32(_s.v_count);
          _w.WriteF64(_s.range_min);
          _w.WriteF64(_s.range_max);
          _w.WriteBool(_s.has_ray_table);
          if (_s.has_ray_table)
          {
            _w.WriteU32(_s.ray_table.ray_count);
            _w.WriteU8(_s.ray_table.max_returns);
            _w.WritePodVec(_s.ray_table.ray_dirs);
            _w.WritePodVec(_s.ray_table.ray_origins);
            _w.WritePodVec(_s.ray_table.ray_time_offsets_ns);
          }
          _w.WriteF32(_s.thermal_min_temp);
          _w.WriteF32(_s.thermal_max_temp);
          _w.WriteF32(_s.thermal_resolution);
          _w.WriteF32(_s.ambient_temp);
          _w.WriteU8(_s.segmentation_type);
          _w.WriteBool(_s.is_orthographic);
          WriteProps(_w, _s.properties);
        }

        inline bool ReadSensor(ByteReader &_r, SensorUpsert &_s)
        {
          uint8_t k = 0;
          if (!_r.ReadU64(_s.sensor_id) || !_r.ReadU64(_s.parent_id) ||
              !_r.ReadString(_s.name) || !_r.ReadU8(k) ||
              !_r.ReadBool(_s.is_viewport) || !_r.ReadPose3d(_s.local_pose) ||
              !_r.ReadU32(_s.width) || !_r.ReadU32(_s.height) ||
              !_r.ReadU32(_s.pixel_format) || !_r.ReadF64(_s.hfov) ||
              !_r.ReadF64(_s.near_clip) || !_r.ReadF64(_s.far_clip) ||
              !_r.ReadF64(_s.depth_near) || !_r.ReadF64(_s.depth_far) ||
              !_r.ReadU32(_s.visibility_mask) || !_r.ReadU32(_s.output_mask) ||
              !_r.ReadF64(_s.h_angle_min) || !_r.ReadF64(_s.h_angle_max) ||
              !_r.ReadF64(_s.v_angle_min) || !_r.ReadF64(_s.v_angle_max) ||
              !_r.ReadU32(_s.h_count) || !_r.ReadU32(_s.v_count) ||
              !_r.ReadF64(_s.range_min) || !_r.ReadF64(_s.range_max) ||
              !_r.ReadBool(_s.has_ray_table))
          {
            return false;
          }
          _s.kind = static_cast<SensorKind>(k);
          if (_s.has_ray_table)
          {
            if (!_r.ReadU32(_s.ray_table.ray_count) ||
                !_r.ReadU8(_s.ray_table.max_returns) ||
                !_r.ReadPodVec(_s.ray_table.ray_dirs) ||
                !_r.ReadPodVec(_s.ray_table.ray_origins) ||
                !_r.ReadPodVec(_s.ray_table.ray_time_offsets_ns))
            {
              return false;
            }
          }
          return _r.ReadF32(_s.thermal_min_temp) &&
                 _r.ReadF32(_s.thermal_max_temp) &&
                 _r.ReadF32(_s.thermal_resolution) &&
                 _r.ReadF32(_s.ambient_temp) &&
                 _r.ReadU8(_s.segmentation_type) &&
                 _r.ReadBool(_s.is_orthographic) &&
                 ReadProps(_r, _s.properties);
        }

        inline void WriteDeltaBatchBody(
            ByteWriter &_w, const SceneDeltaBatch &_b)
        {
          _w.WriteU64(_b.client_id);
          _w.WriteString(_b.namespace_prefix);
          _w.WriteU64(_b.world_epoch);
          _w.WriteU64(_b.seq);
          _w.WriteF64(_b.sim_time);
          _w.WriteBool(_b.clear_namespace);
          _w.WriteBool(_b.has_scene_config);
          if (_b.has_scene_config)
            WriteSceneConfig(_w, _b.scene_config);

          _w.WriteU32(static_cast<uint32_t>(_b.materials.size()));
          for (const auto &m : _b.materials) WriteMaterial(_w, m);

          _w.WriteU32(static_cast<uint32_t>(_b.nodes.size()));
          for (const auto &n : _b.nodes) WriteNode(_w, n);

          _w.WriteU32(static_cast<uint32_t>(_b.transforms.size()));
          for (const auto &t : _b.transforms) WriteTransform(_w, t);

          _w.WriteU32(static_cast<uint32_t>(_b.lights.size()));
          for (const auto &l : _b.lights) WriteLight(_w, l);

          _w.WriteU32(static_cast<uint32_t>(_b.sensors.size()));
          for (const auto &s : _b.sensors) WriteSensor(_w, s);

          _w.WriteU32(static_cast<uint32_t>(_b.dynamic_geoms.size()));
          for (const auto &g : _b.dynamic_geoms) WriteDynamicGeom(_w, g);

          _w.WriteU32(static_cast<uint32_t>(_b.visual_flags.size()));
          for (const auto &f : _b.visual_flags) WriteVisualFlags(_w, f);

          _w.WritePodVec(_b.destroy_nodes);
          _w.WritePodVec(_b.destroy_lights);
          _w.WritePodVec(_b.destroy_sensors);
          _w.WritePodVec(_b.destroy_materials);
          _w.WritePodVec(_b.destroy_dynamic_geoms);
        }

        inline bool ReadDeltaBatchBody(ByteReader &_r, SceneDeltaBatch &_b)
        {
          if (!_r.ReadU64(_b.client_id) ||
              !_r.ReadString(_b.namespace_prefix) ||
              !_r.ReadU64(_b.world_epoch) ||
              !_r.ReadU64(_b.seq) ||
              !_r.ReadF64(_b.sim_time) ||
              !_r.ReadBool(_b.clear_namespace) ||
              !_r.ReadBool(_b.has_scene_config))
          {
            return false;
          }
          if (_b.has_scene_config && !ReadSceneConfig(_r, _b.scene_config))
            return false;

          uint32_t n = 0;
          if (!_r.ReadU32(n) || n > 1000000u) return false;
          _b.materials.resize(n);
          for (uint32_t i = 0; i < n; ++i)
            if (!ReadMaterial(_r, _b.materials[i])) return false;

          if (!_r.ReadU32(n) || n > 1000000u) return false;
          _b.nodes.resize(n);
          for (uint32_t i = 0; i < n; ++i)
            if (!ReadNode(_r, _b.nodes[i])) return false;

          if (!_r.ReadU32(n) || n > 1000000u) return false;
          _b.transforms.resize(n);
          for (uint32_t i = 0; i < n; ++i)
            if (!ReadTransform(_r, _b.transforms[i])) return false;

          if (!_r.ReadU32(n) || n > 1000000u) return false;
          _b.lights.resize(n);
          for (uint32_t i = 0; i < n; ++i)
            if (!ReadLight(_r, _b.lights[i])) return false;

          if (!_r.ReadU32(n) || n > 1000000u) return false;
          _b.sensors.resize(n);
          for (uint32_t i = 0; i < n; ++i)
            if (!ReadSensor(_r, _b.sensors[i])) return false;

          if (!_r.ReadU32(n) || n > 1000000u) return false;
          _b.dynamic_geoms.resize(n);
          for (uint32_t i = 0; i < n; ++i)
            if (!ReadDynamicGeom(_r, _b.dynamic_geoms[i])) return false;

          if (!_r.ReadU32(n) || n > 1000000u) return false;
          _b.visual_flags.resize(n);
          for (uint32_t i = 0; i < n; ++i)
            if (!ReadVisualFlags(_r, _b.visual_flags[i])) return false;

          return _r.ReadPodVec(_b.destroy_nodes) &&
                 _r.ReadPodVec(_b.destroy_lights) &&
                 _r.ReadPodVec(_b.destroy_sensors) &&
                 _r.ReadPodVec(_b.destroy_materials) &&
                 _r.ReadPodVec(_b.destroy_dynamic_geoms);
        }
      }  // namespace wire

      // ======================================================================
      // Top-level message Encode / Decode functions
      // ======================================================================

      inline std::vector<uint8_t> Encode(const HandshakeRequest &_m)
      {
        ByteWriter w;
        w.BeginMsg(MsgType::HandshakeRequest);
        w.WriteU16(_m.protocol_version);
        w.WriteU8(static_cast<uint8_t>(_m.role));
        w.WriteU64(_m.requested_capabilities);
        w.WriteU32(_m.supported_transports);
        w.WriteString(_m.client_name);
        w.WriteU32(static_cast<uint32_t>(_m.asset_root_uris.size()));
        for (const auto &u : _m.asset_root_uris)
          w.WriteString(u);
        return w.FinishMsg();
      }

      inline bool Decode(
          const uint8_t *_data, size_t _len, HandshakeRequest &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::HandshakeRequest))
        {
          return false;
        }
        uint8_t role = 0;
        uint32_t nRoots = 0;
        if (!r.ReadU16(_m.protocol_version) || !r.ReadU8(role) ||
            !r.ReadU64(_m.requested_capabilities) ||
            !r.ReadU32(_m.supported_transports) ||
            !r.ReadString(_m.client_name) || !r.ReadU32(nRoots) ||
            nRoots > 4096u)
        {
          return false;
        }
        _m.role = static_cast<ClientRole>(role);
        _m.asset_root_uris.resize(nRoots);
        for (uint32_t i = 0; i < nRoots; ++i)
          if (!r.ReadString(_m.asset_root_uris[i])) return false;
        return r.Ok();
      }

      inline std::vector<uint8_t> Encode(const HandshakeReply &_m)
      {
        ByteWriter w;
        w.BeginMsg(MsgType::HandshakeReply);
        w.WriteU16(_m.protocol_version);
        w.WriteU8(_m.accepted);
        w.WriteU8(_m.authoritative_present);
        w.WriteU64(_m.client_id);
        w.WriteU64(_m.world_epoch);
        w.WriteU64(_m.capabilities_mask);
        w.WriteU32(_m.supported_transports);
        w.WriteRaw(_m.gpu_uuid.data(), _m.gpu_uuid.size());
        w.WriteString(_m.backend_name);
        w.WriteString(_m.error_message);
        return w.FinishMsg();
      }

      inline bool Decode(const uint8_t *_data, size_t _len, HandshakeReply &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::HandshakeReply))
        {
          return false;
        }
        return r.ReadU16(_m.protocol_version) && r.ReadU8(_m.accepted) &&
               r.ReadU8(_m.authoritative_present) && r.ReadU64(_m.client_id) &&
               r.ReadU64(_m.world_epoch) && r.ReadU64(_m.capabilities_mask) &&
               r.ReadU32(_m.supported_transports) &&
               r.ReadRaw(_m.gpu_uuid.data(), _m.gpu_uuid.size()) &&
               r.ReadString(_m.backend_name) &&
               r.ReadString(_m.error_message);
      }

      inline std::vector<uint8_t> Encode(const AssetBlobRequest &_m)
      {
        ByteWriter w;
        w.BeginMsg(MsgType::AssetBlobRequest);
        w.WriteU64(_m.asset_id);
        w.WriteString(_m.uri);
        return w.FinishMsg();
      }

      inline bool Decode(
          const uint8_t *_data, size_t _len, AssetBlobRequest &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::AssetBlobRequest))
        {
          return false;
        }
        return r.ReadU64(_m.asset_id) && r.ReadString(_m.uri);
      }

      inline std::vector<uint8_t> Encode(const AssetBlobReply &_m)
      {
        ByteWriter w(64 + _m.data.size());
        w.BeginMsg(MsgType::AssetBlobReply);
        w.WriteU64(_m.asset_id);
        w.WriteU8(_m.found);
        w.WriteU8(static_cast<uint8_t>(_m.kind));
        w.WriteString(_m.extension);
        w.WriteBytes(_m.data);
        return w.FinishMsg();
      }

      inline bool Decode(const uint8_t *_data, size_t _len, AssetBlobReply &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::AssetBlobReply))
        {
          return false;
        }
        uint8_t k = 0;
        bool ok = r.ReadU64(_m.asset_id) && r.ReadU8(_m.found) &&
                  r.ReadU8(k) && r.ReadString(_m.extension) &&
                  r.ReadBytes(_m.data);
        _m.kind = static_cast<AssetKind>(k);
        return ok;
      }

      inline std::vector<uint8_t> Encode(const SceneDeltaBatch &_m)
      {
        ByteWriter w(1024);
        w.BeginMsg(MsgType::SceneDeltaBatch);
        wire::WriteDeltaBatchBody(w, _m);
        return w.FinishMsg();
      }

      inline bool Decode(const uint8_t *_data, size_t _len, SceneDeltaBatch &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::SceneDeltaBatch))
        {
          return false;
        }
        return wire::ReadDeltaBatchBody(r, _m);
      }

      inline std::vector<uint8_t> Encode(const SnapshotRequest &_m)
      {
        ByteWriter w;
        w.BeginMsg(MsgType::SnapshotRequest);
        w.WriteU64(_m.client_id);
        w.WriteU64(_m.known_epoch);
        w.WriteBool(_m.include_assets);
        return w.FinishMsg();
      }

      inline bool Decode(const uint8_t *_data, size_t _len, SnapshotRequest &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::SnapshotRequest))
        {
          return false;
        }
        return r.ReadU64(_m.client_id) && r.ReadU64(_m.known_epoch) &&
               r.ReadBool(_m.include_assets);
      }

      inline std::vector<uint8_t> Encode(const SnapshotChunk &_m)
      {
        ByteWriter w(1024);
        w.BeginMsg(MsgType::SnapshotChunk);
        w.WriteU64(_m.world_epoch);
        w.WriteU32(_m.chunk_index);
        w.WriteU32(_m.total_chunks);
        wire::WriteDeltaBatchBody(w, _m.batch);
        return w.FinishMsg();
      }

      inline bool Decode(const uint8_t *_data, size_t _len, SnapshotChunk &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::SnapshotChunk))
        {
          return false;
        }
        return r.ReadU64(_m.world_epoch) && r.ReadU32(_m.chunk_index) &&
               r.ReadU32(_m.total_chunks) &&
               wire::ReadDeltaBatchBody(r, _m.batch);
      }

      inline std::vector<uint8_t> Encode(const SceneMetaRequest &_m)
      {
        ByteWriter w;
        w.BeginMsg(MsgType::SceneMetaRequest);
        w.WriteU64(_m.client_id);
        w.WriteU64(_m.known_epoch);
        w.WriteU64(_m.since_seq);
        return w.FinishMsg();
      }

      inline bool Decode(
          const uint8_t *_data, size_t _len, SceneMetaRequest &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::SceneMetaRequest))
        {
          return false;
        }
        return r.ReadU64(_m.client_id) && r.ReadU64(_m.known_epoch) &&
               r.ReadU64(_m.since_seq);
      }

      inline std::vector<uint8_t> Encode(const SceneMetaReply &_m)
      {
        ByteWriter w(256 + _m.entries.size() * 192);
        w.BeginMsg(MsgType::SceneMetaReply);
        w.WriteU64(_m.world_epoch);
        w.WriteU64(_m.latest_seq);
        w.WriteU8(_m.authoritative_present);
        w.WriteU32(static_cast<uint32_t>(_m.entries.size()));
        for (const auto &e : _m.entries)
        {
          w.WriteU64(e.entity_id);
          w.WriteU64(e.visual_id);
          w.WriteU64(e.parent_id);
          w.WriteString(e.name);
          w.WritePose3d(e.world_pose);
          w.WriteVec3d(e.aabb_min);
          w.WriteVec3d(e.aabb_max);
          w.WriteBool(e.is_visual);
          w.WriteBool(e.is_light);
          w.WriteBool(e.has_local_aabb);
          w.WriteVec3d(e.local_aabb_min);
          w.WriteVec3d(e.local_aabb_max);
        }
        return w.FinishMsg();
      }

      inline bool Decode(const uint8_t *_data, size_t _len, SceneMetaReply &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::SceneMetaReply))
        {
          return false;
        }
        uint32_t n = 0;
        if (!r.ReadU64(_m.world_epoch) || !r.ReadU64(_m.latest_seq) ||
            !r.ReadU8(_m.authoritative_present) || !r.ReadU32(n) ||
            n > 1000000u)
        {
          return false;
        }
        _m.entries.resize(n);
        for (uint32_t i = 0; i < n; ++i)
        {
          auto &e = _m.entries[i];
          if (!r.ReadU64(e.entity_id) || !r.ReadU64(e.visual_id) ||
              !r.ReadU64(e.parent_id) || !r.ReadString(e.name) ||
              !r.ReadPose3d(e.world_pose) || !r.ReadVec3d(e.aabb_min) ||
              !r.ReadVec3d(e.aabb_max) || !r.ReadBool(e.is_visual) ||
              !r.ReadBool(e.is_light) || !r.ReadBool(e.has_local_aabb) ||
              !r.ReadVec3d(e.local_aabb_min) || !r.ReadVec3d(e.local_aabb_max))
          {
            return false;
          }
        }
        return r.Ok();
      }

      inline std::vector<uint8_t> Encode(const RayPickRequest &_m)
      {
        ByteWriter w;
        w.BeginMsg(MsgType::RayPickRequest);
        w.WriteU64(_m.client_id);
        w.WriteU64(_m.camera_id);
        w.WriteF32(_m.u);
        w.WriteF32(_m.v);
        w.WriteU32(_m.visibility_mask);
        w.WriteBool(_m.use_explicit_ray);
        w.WriteVec3d(_m.ray_origin);
        w.WriteVec3d(_m.ray_dir);
        return w.FinishMsg();
      }

      inline bool Decode(const uint8_t *_data, size_t _len, RayPickRequest &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::RayPickRequest))
        {
          return false;
        }
        return r.ReadU64(_m.client_id) && r.ReadU64(_m.camera_id) &&
               r.ReadF32(_m.u) && r.ReadF32(_m.v) &&
               r.ReadU32(_m.visibility_mask) &&
               r.ReadBool(_m.use_explicit_ray) &&
               r.ReadVec3d(_m.ray_origin) && r.ReadVec3d(_m.ray_dir);
      }

      inline std::vector<uint8_t> Encode(const RayPickReply &_m)
      {
        ByteWriter w;
        w.BeginMsg(MsgType::RayPickReply);
        w.WriteU8(_m.hit);
        w.WriteU64(_m.entity_id);
        w.WriteU64(_m.visual_id);
        w.WriteF64(_m.hit_pos[0]);
        w.WriteF64(_m.hit_pos[1]);
        w.WriteF64(_m.hit_pos[2]);
        w.WriteF64(_m.hit_normal[0]);
        w.WriteF64(_m.hit_normal[1]);
        w.WriteF64(_m.hit_normal[2]);
        w.WriteF64(_m.distance);
        w.WriteString(_m.visual_name);
        return w.FinishMsg();
      }

      inline bool Decode(const uint8_t *_data, size_t _len, RayPickReply &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::RayPickReply))
        {
          return false;
        }
        return r.ReadU8(_m.hit) && r.ReadU64(_m.entity_id) &&
               r.ReadU64(_m.visual_id) && r.ReadF64(_m.hit_pos[0]) &&
               r.ReadF64(_m.hit_pos[1]) && r.ReadF64(_m.hit_pos[2]) &&
               r.ReadF64(_m.hit_normal[0]) && r.ReadF64(_m.hit_normal[1]) &&
               r.ReadF64(_m.hit_normal[2]) && r.ReadF64(_m.distance) &&
               r.ReadString(_m.visual_name);
      }

      inline std::vector<uint8_t> Encode(const SensorBatchTrigger &_m)
      {
        ByteWriter w(128 + _m.items.size() * 80);
        w.BeginMsg(MsgType::SensorBatchTrigger);
        w.WriteU64(_m.client_id);
        w.WriteU64(_m.world_epoch);
        w.WriteU64(_m.batch_seq);
        w.WriteF64(_m.sim_time);
        w.WriteU32(static_cast<uint32_t>(_m.items.size()));
        for (const auto &it : _m.items)
        {
          w.WriteU64(it.sensor_id);
          w.WritePose3d(it.world_pose);
          w.WriteU32(it.output_mask);
          w.WriteU32(it.width);
          w.WriteU32(it.height);
        }
        return w.FinishMsg();
      }

      inline bool Decode(
          const uint8_t *_data, size_t _len, SensorBatchTrigger &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::SensorBatchTrigger))
        {
          return false;
        }
        uint32_t n = 0;
        if (!r.ReadU64(_m.client_id) || !r.ReadU64(_m.world_epoch) ||
            !r.ReadU64(_m.batch_seq) || !r.ReadF64(_m.sim_time) ||
            !r.ReadU32(n) || n > 65536u)
        {
          return false;
        }
        _m.items.resize(n);
        for (uint32_t i = 0; i < n; ++i)
        {
          auto &it = _m.items[i];
          if (!r.ReadU64(it.sensor_id) || !r.ReadPose3d(it.world_pose) ||
              !r.ReadU32(it.output_mask) || !r.ReadU32(it.width) ||
              !r.ReadU32(it.height))
          {
            return false;
          }
        }
        return r.Ok();
      }

      /// \brief Exact encoded byte size of one ExternalBufferDescriptor.
      /// InlineCpu encodes as 1 byte (0x00); external descriptors encode as
      /// 73 + pool_name.size() bytes.
      inline size_t EncodedSize(const ExternalBufferDescriptor &_d)
      {
        if (_d.kind == BufferKind::InlineCpu)
          return 1u;
        // kind(1) + pool_id(4) + slot_index(4) + generation(4) + frame_seq(8)
        // + byte_offset(8) + byte_length(8) + width(4) + height(4)
        // + stride_bytes(4) + pixel_format(4) + iosurface_id(4) + dma_buf_fd(4)
        // + sync_timeline_val(8) + pool_name_len(4) = 73 bytes + name bytes
        return 73u + _d.pool_name.size();
      }

      /// \brief Compute exact wire-encoded byte size of SensorBatchResult
      /// (including the 16-byte MsgHeader), enabling zero-copy direct-to-SHM
      /// serialization via EncodeInto().
      inline size_t EncodedSize(const SensorBatchResult &_m)
      {
        // Header (16) + world_epoch (8) + batch_seq (8) + sim_time (8) +
        // count (4) = 44 bytes
        size_t total = kMsgHeaderBytes + 8u + 8u + 8u + 4u;
        for (const auto &res : _m.results)
        {
          // sensor_id (8) + kind (1) + width (4) + height (4) +
          // output_mask (4) + pixel_format (4) + render_ms (4) +
          // 6 length prefixes (6 * 4 = 24) = 53 bytes + vector payloads +
          // 5 external buffer descriptors
          total += 53u +
                   res.rgb_data.size() +
                   res.depth_data.size() * sizeof(float) +
                   res.intensity_data.size() * sizeof(float) +
                   res.return_index_data.size() +
                   res.semantic_id_data.size() * sizeof(uint32_t) +
                   res.thermal_data.size() * sizeof(uint16_t) +
                   EncodedSize(res.rgb_buf) +
                   EncodedSize(res.depth_buf) +
                   EncodedSize(res.intensity_buf) +
                   EncodedSize(res.thermal_buf) +
                   EncodedSize(res.semantic_buf);
          if ((res.output_mask & kSensorOutBoundingBoxes) != 0u)
          {
            // count(4) + count * (label(4)+center(12)+size(12)+orient(16)=44)
            total += 4u + res.bounding_boxes.size() * 44u;
          }
        }
        return total;
      }

      /// \brief Serialize SensorBatchResult directly into a pre-allocated
      /// buffer (such as a Zenoh z_shm_mut buffer) with zero intermediate
      /// heap allocations or copies. Returns total bytes written, or 0 if
      /// _dst is null or _capacity < EncodedSize(_m).
      inline size_t EncodeInto(
          const SensorBatchResult &_m, uint8_t *_dst, size_t _capacity)
      {
        const size_t total = EncodedSize(_m);
        if (!_dst || _capacity < total || total < kMsgHeaderBytes)
          return 0u;

        uint8_t *p = _dst;
        auto putU8 = [&p](uint8_t _v) { *p++ = _v; };
        auto putU16 = [&p](uint16_t _v)
        {
          p[0] = static_cast<uint8_t>(_v & 0xFFu);
          p[1] = static_cast<uint8_t>((_v >> 8) & 0xFFu);
          p += 2;
        };
        auto putU32 = [&p](uint32_t _v)
        {
          p[0] = static_cast<uint8_t>(_v & 0xFFu);
          p[1] = static_cast<uint8_t>((_v >> 8) & 0xFFu);
          p[2] = static_cast<uint8_t>((_v >> 16) & 0xFFu);
          p[3] = static_cast<uint8_t>((_v >> 24) & 0xFFu);
          p += 4;
        };
        auto putU64 = [&p](uint64_t _v)
        {
          for (int i = 0; i < 8; ++i)
            p[i] = static_cast<uint8_t>((_v >> (i * 8)) & 0xFFu);
          p += 8;
        };
        auto putF32 = [&putU32](float _v)
        {
          uint32_t u = 0;
          std::memcpy(&u, &_v, sizeof(u));
          putU32(u);
        };
        auto putF64 = [&putU64](double _v)
        {
          uint64_t u = 0;
          std::memcpy(&u, &_v, sizeof(u));
          putU64(u);
        };
        auto putPodVec = [&p, &putU32](const auto &_vec)
        {
          putU32(static_cast<uint32_t>(_vec.size()));
          const size_t bytes =
              _vec.size() * sizeof(typename std::decay_t<decltype(_vec)>::value_type);
          if (bytes > 0)
          {
            std::memcpy(p, _vec.data(), bytes);
            p += bytes;
          }
        };
        auto putExtBuf = [&p, &putU8, &putU32, &putU64](
                             const ExternalBufferDescriptor &_d)
        {
          putU8(static_cast<uint8_t>(_d.kind));
          if (_d.kind == BufferKind::InlineCpu)
            return;
          putU32(_d.pool_id);
          putU32(_d.slot_index);
          putU32(_d.generation);
          putU64(_d.frame_seq);
          putU64(_d.byte_offset);
          putU64(_d.byte_length);
          putU32(_d.width);
          putU32(_d.height);
          putU32(_d.stride_bytes);
          putU32(_d.pixel_format);
          putU32(_d.iosurface_id);
          uint32_t fdBits = 0;
          std::memcpy(&fdBits, &_d.dma_buf_fd, sizeof(fdBits));
          putU32(fdBits);
          putU64(_d.sync_timeline_val);
          putU32(static_cast<uint32_t>(_d.pool_name.size()));
          if (!_d.pool_name.empty())
          {
            std::memcpy(p, _d.pool_name.data(), _d.pool_name.size());
            p += _d.pool_name.size();
          }
        };

        // Envelope header
        putU32(kProtocolMagic);
        putU16(kProtocolVersion);
        putU16(static_cast<uint16_t>(MsgType::SensorBatchResult));
        putU32(0u);
        putU32(static_cast<uint32_t>(total - kMsgHeaderBytes));

        // Body
        putU64(_m.world_epoch);
        putU64(_m.batch_seq);
        putF64(_m.sim_time);
        putU32(static_cast<uint32_t>(_m.results.size()));
        for (const auto &res : _m.results)
        {
          putU64(res.sensor_id);
          putU8(static_cast<uint8_t>(res.kind));
          putU32(res.width);
          putU32(res.height);
          putU32(res.output_mask);
          putU32(res.pixel_format);
          putF32(res.render_ms);
          putPodVec(res.rgb_data);
          putPodVec(res.depth_data);
          putPodVec(res.intensity_data);
          putPodVec(res.return_index_data);
          putPodVec(res.semantic_id_data);
          putPodVec(res.thermal_data);
          putExtBuf(res.rgb_buf);
          putExtBuf(res.depth_buf);
          putExtBuf(res.intensity_buf);
          putExtBuf(res.thermal_buf);
          putExtBuf(res.semantic_buf);
          if ((res.output_mask & kSensorOutBoundingBoxes) != 0u)
          {
            putU32(static_cast<uint32_t>(res.bounding_boxes.size()));
            for (const auto &bb : res.bounding_boxes)
            {
              putU32(bb.label);
              putF32(bb.center[0]);
              putF32(bb.center[1]);
              putF32(bb.center[2]);
              putF32(bb.size[0]);
              putF32(bb.size[1]);
              putF32(bb.size[2]);
              putF32(bb.orientation[0]);
              putF32(bb.orientation[1]);
              putF32(bb.orientation[2]);
              putF32(bb.orientation[3]);
            }
          }
        }
        return static_cast<size_t>(p - _dst);
      }

      inline std::vector<uint8_t> Encode(const SensorBatchResult &_m)
      {
        const size_t total = EncodedSize(_m);
        std::vector<uint8_t> out(total);
        EncodeInto(_m, out.data(), out.size());
        return out;
      }

      inline bool Decode(
          const uint8_t *_data, size_t _len, SensorBatchResult &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::SensorBatchResult))
        {
          return false;
        }
        uint32_t n = 0;
        if (!r.ReadU64(_m.world_epoch) || !r.ReadU64(_m.batch_seq) ||
            !r.ReadF64(_m.sim_time) || !r.ReadU32(n) || n > 65536u)
        {
          return false;
        }
        auto readExtBuf = [&r](ExternalBufferDescriptor &_d) -> bool
        {
          uint8_t k = 0;
          if (!r.ReadU8(k))
            return false;
          _d.kind = static_cast<BufferKind>(k);
          if (_d.kind == BufferKind::InlineCpu)
          {
            _d.pool_id = 0;
            _d.slot_index = 0;
            _d.generation = 0;
            _d.frame_seq = 0;
            _d.byte_offset = 0;
            _d.byte_length = 0;
            _d.width = 0;
            _d.height = 0;
            _d.stride_bytes = 0;
            _d.pixel_format = 0;
            _d.iosurface_id = 0;
            _d.dma_buf_fd = -1;
            _d.sync_timeline_val = 0;
            _d.pool_name.clear();
            return true;
          }
          uint32_t fdBits = 0;
          if (!r.ReadU32(_d.pool_id) || !r.ReadU32(_d.slot_index) ||
              !r.ReadU32(_d.generation) || !r.ReadU64(_d.frame_seq) ||
              !r.ReadU64(_d.byte_offset) || !r.ReadU64(_d.byte_length) ||
              !r.ReadU32(_d.width) || !r.ReadU32(_d.height) ||
              !r.ReadU32(_d.stride_bytes) || !r.ReadU32(_d.pixel_format) ||
              !r.ReadU32(_d.iosurface_id) || !r.ReadU32(fdBits) ||
              !r.ReadU64(_d.sync_timeline_val) || !r.ReadString(_d.pool_name))
          {
            return false;
          }
          std::memcpy(&_d.dma_buf_fd, &fdBits, sizeof(_d.dma_buf_fd));
          return true;
        };

        _m.results.resize(n);
        for (uint32_t i = 0; i < n; ++i)
        {
          auto &res = _m.results[i];
          uint8_t k = 0;
          if (!r.ReadU64(res.sensor_id) || !r.ReadU8(k) ||
              !r.ReadU32(res.width) || !r.ReadU32(res.height) ||
              !r.ReadU32(res.output_mask) || !r.ReadU32(res.pixel_format) ||
              !r.ReadF32(res.render_ms) || !r.ReadBytes(res.rgb_data) ||
              !r.ReadPodVec(res.depth_data) ||
              !r.ReadPodVec(res.intensity_data) ||
              !r.ReadBytes(res.return_index_data) ||
              !r.ReadPodVec(res.semantic_id_data) ||
              !r.ReadPodVec(res.thermal_data) ||
              !readExtBuf(res.rgb_buf) ||
              !readExtBuf(res.depth_buf) ||
              !readExtBuf(res.intensity_buf) ||
              !readExtBuf(res.thermal_buf) ||
              !readExtBuf(res.semantic_buf))
          {
            return false;
          }
          res.kind = static_cast<SensorKind>(k);
          res.bounding_boxes.clear();
          if ((res.output_mask & kSensorOutBoundingBoxes) != 0u)
          {
            uint32_t bbCount = 0;
            if (!r.ReadU32(bbCount) || bbCount > 65536u)
              return false;
            res.bounding_boxes.resize(bbCount);
            for (uint32_t b = 0; b < bbCount; ++b)
            {
              auto &bb = res.bounding_boxes[b];
              if (!r.ReadU32(bb.label) ||
                  !r.ReadF32(bb.center[0]) || !r.ReadF32(bb.center[1]) ||
                  !r.ReadF32(bb.center[2]) ||
                  !r.ReadF32(bb.size[0]) || !r.ReadF32(bb.size[1]) ||
                  !r.ReadF32(bb.size[2]) ||
                  !r.ReadF32(bb.orientation[0]) ||
                  !r.ReadF32(bb.orientation[1]) ||
                  !r.ReadF32(bb.orientation[2]) ||
                  !r.ReadF32(bb.orientation[3]))
              {
                return false;
              }
            }
          }
        }
        return r.Ok();
      }

      inline std::vector<uint8_t> Encode(const ViewportConfig &_m)
      {
        ByteWriter w;
        w.BeginMsg(MsgType::ViewportConfig);
        w.WriteU64(_m.client_id);
        w.WriteU64(_m.camera_id);
        w.WriteU32(_m.width);
        w.WriteU32(_m.height);
        w.WriteU32(_m.pixel_format);
        w.WriteU32(_m.requested_transport);
        w.WriteU32(_m.visibility_mask);
        w.WritePose3d(_m.camera_pose);
        w.WriteF64(_m.hfov);
        w.WriteF64(_m.near_clip);
        w.WriteF64(_m.far_clip);
        w.WriteBool(_m.is_orthographic);
        w.WriteBool(_m.active);
        wire::WriteProps(w, _m.properties);
        return w.FinishMsg();
      }

      inline bool Decode(const uint8_t *_data, size_t _len, ViewportConfig &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::ViewportConfig))
        {
          return false;
        }
        return r.ReadU64(_m.client_id) && r.ReadU64(_m.camera_id) &&
               r.ReadU32(_m.width) && r.ReadU32(_m.height) &&
               r.ReadU32(_m.pixel_format) &&
               r.ReadU32(_m.requested_transport) &&
               r.ReadU32(_m.visibility_mask) &&
               r.ReadPose3d(_m.camera_pose) && r.ReadF64(_m.hfov) &&
               r.ReadF64(_m.near_clip) && r.ReadF64(_m.far_clip) &&
               r.ReadBool(_m.is_orthographic) && r.ReadBool(_m.active) &&
               wire::ReadProps(r, _m.properties);
      }

      inline std::vector<uint8_t> Encode(const ViewportConfigReply &_m)
      {
        ByteWriter w;
        w.BeginMsg(MsgType::ViewportConfigReply);
        w.WriteU8(_m.ok);
        w.WriteU64(_m.camera_id);
        w.WriteU32(_m.generation);
        w.WriteU32(_m.width);
        w.WriteU32(_m.height);
        w.WriteU32(_m.pixel_format);
        w.WriteU32(_m.active_transport);
        w.WriteString(_m.shm_name);
        w.WriteString(_m.error_message);
        return w.FinishMsg();
      }

      inline bool Decode(
          const uint8_t *_data, size_t _len, ViewportConfigReply &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::ViewportConfigReply))
        {
          return false;
        }
        return r.ReadU8(_m.ok) && r.ReadU64(_m.camera_id) &&
               r.ReadU32(_m.generation) && r.ReadU32(_m.width) &&
               r.ReadU32(_m.height) && r.ReadU32(_m.pixel_format) &&
               r.ReadU32(_m.active_transport) && r.ReadString(_m.shm_name) &&
               r.ReadString(_m.error_message);
      }

      inline std::vector<uint8_t> Encode(const ViewportFrameNotify &_m)
      {
        ByteWriter w;
        w.BeginMsg(MsgType::ViewportFrameNotify);
        w.WriteU64(_m.camera_id);
        w.WriteU32(_m.generation);
        w.WriteU32(_m.latest_slot);
        w.WriteU64(_m.frame_id);
        w.WriteU32(_m.width);
        w.WriteU32(_m.height);
        w.WriteU32(_m.pixel_format);
        w.WriteF32(_m.render_ms);
        w.WriteF32(_m.fps);
        w.WriteString(_m.shm_name);
        return w.FinishMsg();
      }

      inline bool Decode(
          const uint8_t *_data, size_t _len, ViewportFrameNotify &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::ViewportFrameNotify))
        {
          return false;
        }
        return r.ReadU64(_m.camera_id) && r.ReadU32(_m.generation) &&
               r.ReadU32(_m.latest_slot) && r.ReadU64(_m.frame_id) &&
               r.ReadU32(_m.width) && r.ReadU32(_m.height) &&
               r.ReadU32(_m.pixel_format) && r.ReadF32(_m.render_ms) &&
               r.ReadF32(_m.fps) && r.ReadString(_m.shm_name);
      }

      inline std::vector<uint8_t> Encode(const ClientDisconnect &_m)
      {
        ByteWriter w;
        w.BeginMsg(MsgType::ClientDisconnect);
        w.WriteU64(_m.client_id);
        w.WriteString(_m.namespace_prefix);
        return w.FinishMsg();
      }

      inline bool Decode(
          const uint8_t *_data, size_t _len, ClientDisconnect &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type != static_cast<uint16_t>(MsgType::ClientDisconnect))
        {
          return false;
        }
        return r.ReadU64(_m.client_id) && r.ReadString(_m.namespace_prefix);
      }

      inline std::vector<uint8_t> Encode(const RendererSettingsRequest &_m)
      {
        ByteWriter w;
        w.BeginMsg(MsgType::RendererSettingsRequest);
        w.WriteU8(_m.op);
        w.WriteU8(_m.quality_tier);
        w.WriteU32(_m.feature_mask);
        w.WriteU32(_m.feature_values);
        w.WriteU8(_m.has_exposure_ev);
        w.WriteF32(_m.exposure_ev);
        w.WriteU8(_m.has_ibl_intensity);
        w.WriteF32(_m.ibl_intensity);
        return w.FinishMsg();
      }

      inline bool Decode(
          const uint8_t *_data, size_t _len, RendererSettingsRequest &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type !=
                static_cast<uint16_t>(MsgType::RendererSettingsRequest))
        {
          return false;
        }
        return r.ReadU8(_m.op) && r.ReadU8(_m.quality_tier) &&
               r.ReadU32(_m.feature_mask) && r.ReadU32(_m.feature_values) &&
               r.ReadU8(_m.has_exposure_ev) && r.ReadF32(_m.exposure_ev) &&
               r.ReadU8(_m.has_ibl_intensity) && r.ReadF32(_m.ibl_intensity);
      }

      inline std::vector<uint8_t> Encode(const RendererSettingsReply &_m)
      {
        ByteWriter w;
        w.BeginMsg(MsgType::RendererSettingsReply);
        w.WriteU8(_m.ok);
        w.WriteString(_m.error);
        w.WriteU8(_m.current.quality_tier);
        w.WriteU32(_m.current.enabled_features);
        w.WriteU32(_m.current.supported_features);
        w.WriteF32(_m.current.exposure_ev);
        w.WriteF32(_m.current.ibl_intensity);
        w.WriteString(_m.current.backend_name);
        return w.FinishMsg();
      }

      inline bool Decode(
          const uint8_t *_data, size_t _len, RendererSettingsReply &_m)
      {
        ByteReader r(_data, _len);
        MsgHeader hdr;
        if (!r.ReadHeader(hdr) ||
            hdr.msg_type !=
                static_cast<uint16_t>(MsgType::RendererSettingsReply))
        {
          return false;
        }
        return r.ReadU8(_m.ok) && r.ReadString(_m.error) &&
               r.ReadU8(_m.current.quality_tier) &&
               r.ReadU32(_m.current.enabled_features) &&
               r.ReadU32(_m.current.supported_features) &&
               r.ReadF32(_m.current.exposure_ev) &&
               r.ReadF32(_m.current.ibl_intensity) &&
               r.ReadString(_m.current.backend_name);
      }
    }  // namespace remote
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTEPROTOCOL_HH_
