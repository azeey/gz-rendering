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
#ifndef GZ_RENDERING_REMOTE_REMOTEVIEWPORTINTERFACE_HH_
#define GZ_RENDERING_REMOTE_REMOTEVIEWPORTINTERFACE_HH_

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include <gz/math/AxisAlignedBox.hh>
#include <gz/math/Pose3.hh>
#include <gz/math/Vector3.hh>

#include "gz/rendering/config.hh"
#include "gz/rendering/RenderTypes.hh"
#include "gz/rendering/remote/RemoteProtocol.hh"
#include "gz/rendering/remote/SensorBufferRing.hh"
#include "gz/rendering/remote/ShmViewportRing.hh"

#if defined(__GNUC__) || defined(__clang__)
  #define GZ_RENDERING_REMOTE_IFACE_VISIBLE __attribute__((visibility("default")))
#else
  #define GZ_RENDERING_REMOTE_IFACE_VISIBLE
#endif

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    namespace remote
    {
      /// \brief Compact entity metadata mirrored from an authoritative remote
      /// renderer for `role=overlay_client` GUI attachment (zero mesh/texture
      /// traffic).
      struct RemoteEntityMeta
      {
        uint64_t entity_id = 0;
        uint64_t visual_id = 0;
        uint64_t parent_id = 0;
        std::string name;
        math::Pose3d world_pose;
        math::Vector3d aabb_min;
        math::Vector3d aabb_max;
        math::AxisAlignedBox aabb;
        bool is_visual = true;
        bool is_light = false;
        bool has_local_aabb = false;
        math::Vector3d local_aabb_min;
        math::Vector3d local_aabb_max;
        math::AxisAlignedBox local_aabb;
      };

      /// \brief Live viewport and scene statistics polled with zero Zenoh RPCs.
      struct RemoteViewportStats
      {
        /// \brief Smoothed viewport FPS (from SHM header / notify, or
        /// moving-average FPS computed from frame_id deltas if renderer reports 0).
        float fps = 0.0f;
        /// \brief Renderer frame time in milliseconds (from SHM header / notify).
        float render_ms = 0.0f;
        /// \brief Active viewport dimensions in pixels.
        uint32_t width = 0;
        uint32_t height = 0;
        /// \brief Latest published viewport frame sequence number.
        uint64_t frame_id = 0;
        /// \brief Active SHM ring generation (increments on resize).
        uint32_t generation = 0;
        /// \brief Scene counts (includes mirrored SceneMeta counts in
        /// overlay_client mode).
        uint32_t visual_count = 0;
        uint32_t light_count = 0;
        uint32_t sensor_count = 0;
        /// \brief Active frame transport ("shm", "video", "gpu_zerocopy").
        std::string transport;
        /// \brief Remote engine role ("overlay_client", "standalone",
        /// "authoritative").
        std::string role;
      };

      /// \brief Abstract viewport interface implemented by RemoteCamera.
      ///
      /// Obtain via `std::dynamic_pointer_cast<gz::rendering::remote::RemoteViewportInterface>(camera)`
      /// when `engine->GraphicsAPI() == gz::rendering::GraphicsAPI::REMOTE`.
      /// Header-only with default visibility so `gz-gui` needs no extra link
      /// dependencies on `zenohc` or `libgz-rendering-remote`.
      class GZ_RENDERING_REMOTE_IFACE_VISIBLE RemoteViewportInterface
      {
        public: using FrameReadyCallback = std::function<void(
            uint64_t _frameId, uint32_t _generation,
            uint32_t _width, uint32_t _height)>;

        public: virtual ~RemoteViewportInterface() = default;

        /// \brief Remote camera identifier in the wire protocol.
        public: virtual uint64_t RemoteCameraId() const = 0;

        /// \brief Mark/unmark this camera as an active interactive GUI viewport
        /// (distinguishes the GUI viewport camera from sensor cameras).
        public: virtual void SetViewportEnabled(bool _enabled) = 0;

        /// \brief True if this camera is enabled as a remote GUI viewport.
        public: virtual bool IsViewportEnabled() const = 0;

        /// \brief Active SHM ring name negotiated with the external renderer.
        public: virtual std::string ShmName() const = 0;

        /// \brief Alias for ShmName().
        public: std::string ShmRingName() const { return this->ShmName(); }

        /// \brief Current SHM ring generation (increments on resize).
        public: virtual uint32_t ShmGeneration() const = 0;

        /// \brief Active viewport pixel format (RGBA8_SRGB, BGRA8_SRGB, NV12).
        /// Row order is always top-down (row 0 = top scanline).
        public: virtual ShmPixelFormat ViewportPixelFormat() const = 0;

        /// \brief Active frame transport bitmask (kTransportShm / kTransportVideo
        /// / kTransportGpuZeroCopy).
        public: virtual uint32_t FrameTransport() const = 0;

        /// \brief Alias for FrameTransport().
        public: uint32_t ActiveFrameTransport() const
        {
          return this->FrameTransport();
        }

        /// \brief Request resize / configure the remote viewport and negotiate
        /// the SHM ring name + generation with the external renderer.
        /// Note: calling SetImageWidth()/SetImageHeight() followed by
        /// Scene::PreRender() also emits ViewportConfig automatically.
        public: virtual bool RequestResize(
            uint32_t _width, uint32_t _height) = 0;

        /// \brief Alias for RequestResize().
        public: bool ConfigureViewport(uint32_t _width, uint32_t _height)
        {
          return this->RequestResize(_width, _height);
        }

        /// \brief Push latest camera pose, HFOV, clip planes, visibility mask,
        /// and projection type to the remote renderer.
        public: virtual void SyncViewportCamera() = 0;

        /// \brief Obtain the ShmViewportReader bound to the active SHM ring.
        /// Automatically re-opens if the SHM name or generation changed.
        public: virtual std::shared_ptr<ShmViewportReader> ViewportReader() = 0;

        /// \brief Returns true if a frame newer than _lastFrameId is ready.
        public: virtual bool HasNewViewportFrame(
            uint64_t _lastFrameId) const = 0;

        /// \brief Lock-free acquire of the latest viewport frame from SHM.
        /// Caller must call ReleaseViewportFrame() after uploading pixels.
        public: virtual bool AcquireViewportFrame(
            ShmFrameView &_outFrame, uint64_t _minFrameId = 0) = 0;

        /// \brief Release the currently held SHM viewport slot.
        public: virtual void ReleaseViewportFrame() = 0;

        /// \brief Register callback invoked when ViewportFrameNotify arrives
        /// (may be called from a Zenoh worker thread).
        public: virtual void SetViewportFrameCallback(
            FrameReadyCallback _cb) = 0;
      };

      using RemoteViewportInterfacePtr =
          std::shared_ptr<RemoteViewportInterface>;

      /// \brief Abstract scene control interface implemented by RemoteScene.
      ///
      /// Obtain via `std::dynamic_pointer_cast<gz::rendering::remote::RemoteSceneInterface>(scene)`
      /// for dual-authority `overlay_client` synchronization (`GzSceneManager` /
      /// `RenderUtil`) and batched per-tick sensor triggers (`Sensors` system).
      class GZ_RENDERING_REMOTE_IFACE_VISIBLE RemoteSceneInterface
      {
        public: virtual ~RemoteSceneInterface() = default;

        /// \brief Role string: "authoritative", "overlay_client", or "standalone".
        public: virtual std::string Role() const = 0;

        /// \brief Alias for Role().
        public: std::string RemoteRole() const { return this->Role(); }

        /// \brief True when running in dual-authority GUI overlay mode.
        public: virtual bool IsOverlayClient() const = 0;

        /// \brief True if handshake/meta reported an authoritative server peer.
        public: virtual bool AuthoritativePresent() const = 0;

        /// \brief Alias for AuthoritativePresent().
        public: bool IsAuthoritativePresent() const
        {
          return this->AuthoritativePresent();
        }

        /// \brief True if connected to a live remote renderer endpoint.
        public: virtual bool IsRemoteConnected() const = 0;

        /// \brief Client ID assigned by the remote renderer during handshake.
        public: virtual uint64_t RemoteClientId() const = 0;

        /// \brief World epoch reported by the remote renderer.
        public: virtual uint64_t RemoteWorldEpoch() const = 0;

        /// \brief Scene namespace prefix ("world" or "gui/<client_id>").
        public: virtual std::string NamespacePrefix() const = 0;

        /// \brief Query compact entity metadata from SceneMetaQueryable and
        /// populate local mirror proxy nodes/visuals (with "gazebo-entity"
        /// user data, VisualById/VisualByName lookup, cached world poses, and
        /// AABBs) without uploading mesh or texture geometry.
        public: virtual bool SyncSceneMeta(
            std::vector<RemoteEntityMeta> &_outMeta) = 0;

        /// \brief Convenience overload of SyncSceneMeta() discarding output list.
        public: bool SyncSceneMeta()
        {
          std::vector<RemoteEntityMeta> tmp;
          return this->SyncSceneMeta(tmp);
        }

        /// \brief Emit a VisualFlagsUpdate targeting either a local/remote
        /// visual_id or a server-owned entity_id.
        public: virtual void SetRemoteVisualFlags(
            uint64_t _id,
            bool _byEntityId,
            bool _setVisibilityMask, uint32_t _visibilityMask,
            bool _setDepthCheck, bool _depthCheck,
            bool _setWireframe, bool _wireframe,
            bool _setTransparency, float _transparency,
            bool _setVisible = false, bool _visible = true) = 0;

        /// \brief Trigger all due sensors in a single SensorBatchTrigger RPC
        /// right after Scene::PreRender() and before sensorManager.RunOnce().
        /// Populates each sensor's cached frame/range buffer so subsequent
        /// Render()/PostRender()/Copy() calls reuse the batched result with
        /// zero additional RPC round trips.
        public: virtual bool ExecuteSensorBatch(
            std::chrono::steady_clock::duration _simTime,
            const std::vector<std::string> &_sensorNames) = 0;

        /// \brief Begin accumulating due sensors for a single batched
        /// SensorBatchTrigger RPC at _simTimeSec.
        public: virtual void BeginSensorBatch(double _simTimeSec) = 0;

        /// \brief Queue a sensor (Camera, DepthCamera, GpuRays, ThermalCamera,
        /// SegmentationCamera) into the current batch.
        public: virtual void QueueSensorForBatch(const SensorPtr &_sensor) = 0;

        /// \brief Flush dirty transforms once and execute ONE SensorBatchTrigger
        /// RPC for all queued sensors, populating their local image/range
        /// buffers for subsequent Copy() / PostRender() calls.
        public: virtual bool FlushSensorBatch() = 0;

        /// \brief Trigger immediate flush of dirty scene deltas (normally called
        /// by Scene::PreRender()).
        public: virtual void FlushSceneDeltas() = 0;

        /// \brief Query live runtime renderer settings (quality tier, enabled
        /// and supported feature flags, exposure EV, IBL intensity, backend).
        public: virtual bool GetRendererSettings(RendererSettings &_out) = 0;

        /// \brief Apply a runtime renderer settings request (Get, SetTier,
        /// SetFeatures, ResetDefaults) and return effective post-apply settings.
        public: virtual bool SetRendererSettings(
                    const RendererSettingsRequest &_req,
                    RendererSettings &_out) = 0;

        /// \brief Poll live viewport & scene statistics with zero Zenoh RPCs.
        /// Reads directly from the active viewport camera's SHM header / cached
        /// notify metadata and local/mirrored scene counts.
        public: virtual bool GetViewportStats(
                    RemoteViewportStats &_out) const = 0;
      };

      using RemoteSceneInterfacePtr = std::shared_ptr<RemoteSceneInterface>;

      /// \brief Identifies a single output plane of a remote sensor for
      /// zero-copy external buffer handoff (e.g. to rosidl_buffer / ros_gz).
      enum class SensorPlane : uint8_t
      {
        Rgb       = 0,
        Depth     = 1,
        Intensity = 2,
        Thermal   = 3,
        Semantic  = 4,
      };

      /// \brief RAII-pinned zero-copy lease on an external GPU/SHM sensor
      /// buffer plane. Keeps the backing SensorBufferPoolReader mapped and the
      /// ring slot pinned until Release() or destruction, enabling direct
      /// handoff to rosidl_buffer / Metal / CUDA consumers without copying.
      class GZ_RENDERING_REMOTE_IFACE_VISIBLE RemoteSensorBufferLease
      {
        public: RemoteSensorBufferLease() = default;

        public: RemoteSensorBufferLease(
                    std::shared_ptr<SensorBufferPoolReader> _reader,
                    const SensorBufferView &_view)
          : reader_(std::move(_reader)), view_(_view), valid_(true)
        {}

        public: ~RemoteSensorBufferLease() { this->Release(); }

        public: RemoteSensorBufferLease(const RemoteSensorBufferLease &) = delete;
        public: RemoteSensorBufferLease &operator=(
                    const RemoteSensorBufferLease &) = delete;

        public: RemoteSensorBufferLease(
                    RemoteSensorBufferLease &&_other) noexcept
          : reader_(std::move(_other.reader_)),
            view_(_other.view_),
            valid_(_other.valid_)
        {
          _other.valid_ = false;
          _other.view_ = SensorBufferView{};
        }

        public: RemoteSensorBufferLease &operator=(
                    RemoteSensorBufferLease &&_other) noexcept
        {
          if (this != &_other)
          {
            this->Release();
            this->reader_ = std::move(_other.reader_);
            this->view_ = _other.view_;
            this->valid_ = _other.valid_;
            _other.valid_ = false;
            _other.view_ = SensorBufferView{};
          }
          return *this;
        }

        public: bool Valid() const { return this->valid_; }
        public: explicit operator bool() const { return this->valid_; }

        public: const ExternalBufferDescriptor &Descriptor() const
        {
          return this->view_.descriptor;
        }
        public: const SensorBufferView &View() const { return this->view_; }
        public: const uint8_t *Data() const
        {
          return this->valid_ ? this->view_.data : nullptr;
        }
        public: uint64_t ByteLength() const
        {
          return this->valid_ ? this->view_.byte_length : 0u;
        }
        public: BufferKind Kind() const { return this->view_.kind; }
        public: uint32_t IosurfaceId() const { return this->view_.iosurface_id; }
        public: void *NativeHandle() const
        {
          return this->valid_ ? this->view_.native_handle : nullptr;
        }

        /// \brief Release the slot pin and drop the reader reference.
        public: void Release()
        {
          if (this->valid_ && this->reader_)
            this->reader_->ReleaseSlot(this->view_.slot_index);
          this->reader_.reset();
          this->view_ = SensorBufferView{};
          this->valid_ = false;
        }

        private: std::shared_ptr<SensorBufferPoolReader> reader_;
        private: SensorBufferView view_{};
        private: bool valid_ = false;
      };

      /// \brief Zero-copy external sensor buffer interface implemented by
      /// RemoteSensor (inherited by RemoteCamera, RemoteDepthCamera,
      /// RemoteGpuRays, RemoteThermalCamera, RemoteSegmentationCamera).
      ///
      /// Obtain via:
      ///   std::dynamic_pointer_cast<gz::rendering::remote::RemoteSensorBufferInterface>(sensor)
      /// Ready for direct handoff to rosidl_buffer / ros_gz zero-copy bridges.
      class GZ_RENDERING_REMOTE_IFACE_VISIBLE RemoteSensorBufferInterface
      {
        public: virtual ~RemoteSensorBufferInterface() = default;

        /// \brief True if the latest frame for _plane is backed by a zero-copy
        /// external GPU/SHM ring buffer (kind != BufferKind::InlineCpu).
        public: virtual bool HasExternalBuffer(SensorPlane _plane) const = 0;

        /// \brief Acquire a newly pinned zero-copy lease on the latest external
        /// buffer for _plane. The returned lease holds its own slot pin and
        /// remains valid across subsequent frames until Release()/destruction.
        public: virtual bool LatestExternalBuffer(
                    SensorPlane _plane,
                    RemoteSensorBufferLease &_outLease) const = 0;

        /// \brief Convenience overload returning a lease by value.
        public: RemoteSensorBufferLease LatestExternalBuffer(
                    SensorPlane _plane) const
        {
          RemoteSensorBufferLease lease;
          this->LatestExternalBuffer(_plane, lease);
          return lease;
        }

        /// \brief Release internal pinned external buffer slots held by this
        /// sensor (does not invalidate external leases already handed out).
        public: virtual void ReleaseExternalBuffers() = 0;
      };

      using RemoteSensorBufferInterfacePtr =
          std::shared_ptr<RemoteSensorBufferInterface>;
    }  // namespace remote
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTEVIEWPORTINTERFACE_HH_
