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
#ifndef GZ_RENDERING_REMOTE_REMOTESENSOR_HH_
#define GZ_RENDERING_REMOTE_REMOTESENSOR_HH_

#include <array>
#include <atomic>
#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <gz/common/Event.hh>

#include "gz/rendering/base/BaseBoundingBoxCamera.hh"
#include "gz/rendering/base/BaseCamera.hh"
#include "gz/rendering/base/BaseDepthCamera.hh"
#include "gz/rendering/base/BaseGpuRays.hh"
#include "gz/rendering/base/BaseSegmentationCamera.hh"
#include "gz/rendering/base/BaseSensor.hh"
#include "gz/rendering/base/BaseThermalCamera.hh"
#include "gz/rendering/base/BaseWideAngleCamera.hh"
#include "gz/rendering/remote/Export.hh"
#include "gz/rendering/remote/RemoteNode.hh"
#include "gz/rendering/remote/RemoteProtocol.hh"
#include "gz/rendering/remote/RemoteRenderTarget.hh"
#include "gz/rendering/remote/RemoteViewportInterface.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    /// \brief Base proxy Sensor with unified Wire Protocol v2 batching hooks
    /// and zero-copy external GPU/SHM buffer handoff (RemoteSensorBufferInterface).
    class GZ_RENDERING_REMOTE_VISIBLE RemoteSensor :
      public BaseSensor<RemoteNode>,
      public remote::RemoteSensorBufferInterface
    {
      protected: RemoteSensor();

      public: virtual ~RemoteSensor();

      // Documentation inherited
      public: virtual void SetVisibilityMask(uint32_t _mask) override;

      // Documentation inherited
      public: virtual void Destroy() override;

      // Documentation inherited
      public: virtual bool IsWireNode() const override { return false; }

      // RemoteSensorBufferInterface implementation
      public: virtual bool HasExternalBuffer(
                  remote::SensorPlane _plane) const override;
      public: virtual bool LatestExternalBuffer(
                  remote::SensorPlane _plane,
                  remote::RemoteSensorBufferLease &_outLease) const override;
      public: virtual void ReleaseExternalBuffers() override;

      /// \brief Serialize sensor specification for SceneDeltaBatch::sensors.
      public: virtual remote::SensorUpsert ToSensorUpsert() const;

      /// \brief Build trigger item for SensorBatchTrigger.
      public: virtual remote::SensorTriggerItem ToTriggerItem() const;

      /// \brief Apply a rendered SensorResultItem from SensorBatchResult.
      public: virtual void ApplyBatchResult(
                  const remote::SensorResultItem &_result);

      /// \brief Zero-copy overload taking a mutable SensorResultItem so the
      /// sensor can swap internal buffers in O(1) and return prior capacity
      /// to the caller's reusable SensorBatchResult.
      public: virtual void ApplyBatchResultMutable(
                  remote::SensorResultItem &_result);

      /// \brief True if a pre-fetched batch result is waiting to be consumed.
      public: bool HasPendingBatchResult() const
      {
        return this->hasPendingBatchResult;
      }

      public: void ClearPendingBatchResult()
      {
        this->hasPendingBatchResult = false;
      }

      /// \brief True if this sensor is an interactive GUI viewport camera
      /// (excluded from automatic sensor-batch fan-out).
      public: virtual bool IsRemoteViewportCamera() const { return false; }

      /// \brief Attach physical-camera / sensor PropertyKV extension (e.g.
      /// exposure_ev, aperture_fstop, focus_distance, tonemapper).
      public: void SetExtensionProperty(const remote::PropertyKV &_prop);

      /// \brief Inspect attached Sensor PropertyKV extensions.
      public: const std::vector<remote::PropertyKV> &ExtensionProperties() const
      {
        return this->extProps;
      }

      /// \brief Mark this sensor dirty so RemoteScene emits SensorUpsert.
      public: void MarkSensorDirty();

      /// \brief Record which sensor worker index owns this sensor (for
      /// worker-scoped SensorBufferPoolCache keying).
      public: void SetAssignedWorkerIndex(uint32_t _workerIdx)
      {
        this->assignedWorkerIndex.store(_workerIdx, std::memory_order_release);
      }

      /// \brief Assigned sensor worker index (or
      /// SensorBufferPoolCache::kDefaultWorkerIndex when unassigned).
      public: uint32_t AssignedWorkerIndex() const
      {
        return this->assignedWorkerIndex.load(std::memory_order_acquire);
      }

      /// \brief Pin an external buffer plane from a cached SensorBufferPoolReader.
      protected: bool AcquireExternalPlane(
                     remote::SensorPlane _plane,
                     const remote::ExternalBufferDescriptor &_desc);

      /// \brief Release the sensor's internal pin for one plane.
      protected: void ClearExternalPlane(remote::SensorPlane _plane);

      /// \brief Borrow raw pointer to sensor's currently pinned plane (caller
      /// must only use while sensor holds activeExtLeases[_plane]).
      protected: const uint8_t *ExternalPlaneData(
                     remote::SensorPlane _plane,
                     remote::SensorBufferView *_outView = nullptr) const;

      protected: bool hasPendingBatchResult = false;
      protected: std::vector<remote::PropertyKV> extProps;
      protected: std::atomic<uint32_t> assignedWorkerIndex{
                     remote::SensorBufferPoolCache::kDefaultWorkerIndex};
      protected: mutable std::mutex extBufMtx;
      protected: remote::SensorBufferPoolCache poolCache;
      protected: std::array<remote::RemoteSensorBufferLease, 5> activeExtLeases;
      protected: std::array<
                     std::shared_ptr<remote::SensorBufferPoolReader>, 5>
                     activeExtReaders;

      private: friend class RemoteScene;
    };

    /// \brief Proxy Camera supporting both sensor RGB capture AND interactive
    /// GUI viewport presentation via RemoteViewportInterface + ShmViewportRing.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteCamera :
      public BaseCamera<RemoteSensor>,
      public remote::RemoteViewportInterface
    {
      protected: RemoteCamera();

      public: virtual ~RemoteCamera();

      // BaseCamera overrides
      public: virtual void Init() override;
      public: virtual void PreRender() override;
      public: virtual void Render() override;
      public: virtual void PostRender() override;
      public: virtual void Capture(Image &_image) override;
      public: virtual void Copy(Image &_image) const override;
      public: virtual VisualPtr VisualAt(
                  const math::Vector2i &_mousePos) override;
      public: virtual void SetImageWidth(const unsigned int _width) override;
      public: virtual void SetImageHeight(const unsigned int _height) override;
      public: virtual void SetImageFormat(
                  PixelFormat _format, bool _reinterpretable = false) override;
      public: virtual void SetHFOV(const math::Angle &_hfov) override;
      public: virtual void SetAspectRatio(const double _ratio) override;
      public: virtual void SetAntiAliasing(const unsigned int _aa) override;
      public: virtual void SetNearClipPlane(const double _near) override;
      public: virtual void SetFarClipPlane(const double _far) override;
      public: virtual void SetProjectionType(
                  CameraProjectionType _type) override;
      public: virtual void SetProjectionMatrix(
                  const math::Matrix4d &_matrix) override;
      public: virtual math::Matrix4d ProjectionMatrix() const override;
      public: virtual bool SaveFrame(const std::string &_name) override;
      public: virtual void Destroy() override;

      // RemoteSensor overrides
      public: virtual remote::SensorUpsert ToSensorUpsert() const override;
      public: virtual remote::SensorTriggerItem ToTriggerItem() const override;
      public: virtual void ApplyBatchResult(
                  const remote::SensorResultItem &_result) override;
      public: virtual void ApplyBatchResultMutable(
                  remote::SensorResultItem &_result) override;
      public: virtual bool IsRemoteViewportCamera() const override
      {
        return this->viewportEnabled;
      }

      // RemoteViewportInterface implementation
      public: virtual uint64_t RemoteCameraId() const override;
      public: virtual void SetViewportEnabled(bool _enabled) override;
      public: virtual bool IsViewportEnabled() const override;
      public: virtual std::string ShmName() const override;
      public: virtual uint32_t ShmGeneration() const override;
      public: virtual remote::ShmPixelFormat ViewportPixelFormat()
                  const override;
      public: virtual uint32_t FrameTransport() const override;
      public: virtual bool RequestResize(
                  uint32_t _width, uint32_t _height) override;
      public: virtual void SyncViewportCamera() override;
      public: virtual std::shared_ptr<remote::ShmViewportReader>
                  ViewportReader() override;
      public: virtual bool HasNewViewportFrame(
                  uint64_t _lastFrameId) const override;
      public: virtual bool AcquireViewportFrame(
                  remote::ShmFrameView &_outFrame,
                  uint64_t _minFrameId = 0) override;
      public: virtual void ReleaseViewportFrame() override;
      public: virtual void SetViewportFrameCallback(
                  FrameReadyCallback _cb) override;

      /// \brief Called by RemoteScene when a ViewportFrameNotify arrives.
      public: void OnViewportFrameNotify(
                  const remote::ViewportFrameNotify &_notify);

      /// \brief Populate live viewport stats directly from SHM header / cached
      /// notify metadata without pinning a slot or issuing an RPC.
      public: bool ReadViewportStats(remote::RemoteViewportStats &_out) const;

      protected: virtual RenderTargetPtr RenderTarget() const override;

      private: bool EnsureShmReaderOpenLocked();

      private: RemoteRenderTexturePtr renderTexture;
      private: bool customProjectionMatrix = false;
      private: bool renderPassesApplied = false;
      private: mutable std::mutex viewportMtx;
      private: bool viewportEnabled = false;
      private: bool viewportResizeDirty = false;
      private: uint32_t lastConfiguredWidth = 0;
      private: uint32_t lastConfiguredHeight = 0;
      private: std::string shmName;
      private: uint32_t shmGeneration = 0;
      private: remote::ShmPixelFormat shmFormat =
          remote::ShmPixelFormat::RGBA8_SRGB;
      private: uint32_t activeTransport = remote::kTransportShm;
      private: std::atomic<uint64_t> latestNotifiedFrameId{0};
      private: float lastRenderMs = 0.0f;
      private: float lastFps = 0.0f;
      private: mutable uint64_t lastStatsFrameId = 0;
      private: mutable std::chrono::steady_clock::time_point lastStatsTime{};
      private: mutable float computedFps = 0.0f;
      private: std::shared_ptr<remote::ShmViewportReader> shmReader;
      private: std::shared_ptr<remote::ShmViewportReader> acquiredReader;
      private: FrameReadyCallback frameCallback;

      private: friend class RemoteScene;
    };

    /// \brief Proxy DepthCamera (also backs RgbdCameraSensor via
    /// ConnectNewDepthFrame + ConnectNewRgbPointCloud).
    class GZ_RENDERING_REMOTE_VISIBLE RemoteDepthCamera :
      public BaseDepthCamera<RemoteSensor>
    {
      protected: RemoteDepthCamera();

      public: virtual ~RemoteDepthCamera();

      public: virtual void Init() override;
      public: virtual void PreRender() override;
      public: virtual void Render() override;
      public: virtual void PostRender() override;
      public: virtual void Copy(Image &_image) const override;
      public: virtual void Destroy() override;
      public: virtual void CreateDepthTexture() override;
      public: virtual const float *DepthData() const override;
      public: virtual common::ConnectionPtr ConnectNewDepthFrame(
                  std::function<void(const float *, unsigned int, unsigned int,
                  unsigned int, const std::string &)> _subscriber) override;
      public: virtual common::ConnectionPtr ConnectNewRgbPointCloud(
                  std::function<void(const float *, unsigned int, unsigned int,
                  unsigned int, const std::string &)> _subscriber) override;

      public: virtual void SetImageWidth(const unsigned int _width) override;
      public: virtual void SetImageHeight(const unsigned int _height) override;
      public: virtual void SetImageFormat(
                  PixelFormat _format, bool _reinterpretable = false) override;
      public: virtual void SetHFOV(const math::Angle &_hfov) override;
      public: virtual void SetAspectRatio(const double _ratio) override;
      public: virtual void SetAntiAliasing(const unsigned int _aa) override;
      public: virtual void SetNearClipPlane(const double _near) override;
      public: virtual void SetFarClipPlane(const double _far) override;
      public: virtual void SetProjectionType(
                  CameraProjectionType _type) override;
      public: virtual void SetProjectionMatrix(
                  const math::Matrix4d &_matrix) override;
      public: virtual math::Matrix4d ProjectionMatrix() const override;

      public: virtual remote::SensorUpsert ToSensorUpsert() const override;
      public: virtual remote::SensorTriggerItem ToTriggerItem() const override;
      public: virtual void ApplyBatchResult(
                  const remote::SensorResultItem &_result) override;
      public: virtual void ApplyBatchResultMutable(
                  remote::SensorResultItem &_result) override;

      protected: virtual RenderTargetPtr RenderTarget() const override;

      private: void SynthesizeRgbPointCloud(
                   uint32_t _w, uint32_t _h,
                   const float *_depth,
                   const uint8_t *_rgb,
                   uint32_t _rgbStrideBytes,
                   uint32_t _rgbChannels);

      private: RemoteRenderTexturePtr depthTexture;
      private: bool customProjectionMatrix = false;
      private: bool renderPassesApplied = false;
      private: std::vector<float> depthImage;
      private: std::vector<float> rgbPointCloud;  // PF_FLOAT32_RGBA (4 floats/px)
      private: uint32_t lutWidth = 0;
      private: uint32_t lutHeight = 0;
      private: double lutHfov = -1.0;
      private: bool lutCustomProj = false;
      private: math::Matrix4d lutProjMatrix = math::Matrix4d::Zero;
      private: std::vector<float> tanYawLut;
      private: std::vector<float> tanPitchLut;
      private: bool pendingBatchHasRgb = false;
      private: bool depthUsesExternal = false;
      private: bool rgbUsesExternal = false;
      private: common::EventT<void(const float *, unsigned int, unsigned int,
                   unsigned int, const std::string &)> newDepthFrame;
      private: common::EventT<void(const float *, unsigned int, unsigned int,
                   unsigned int, const std::string &)> newRgbPointCloud;

      private: friend class RemoteScene;
    };

    /// \brief Proxy GpuRays supporting uniform spherical scans and optional
    /// rolling-shutter RayTable extension.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteGpuRays :
      public BaseGpuRays<RemoteSensor>
    {
      protected: RemoteGpuRays();

      public: virtual ~RemoteGpuRays();

      public: virtual void Init() override;
      public: virtual void PreRender() override;
      public: virtual void Render() override;
      public: virtual void PostRender() override;
      public: virtual void Destroy() override;
      public: virtual const float *Data() const override;
      public: virtual void Copy(float *_dataDest) override;
      public: virtual common::ConnectionPtr ConnectNewGpuRaysFrame(
                  std::function<void(const float *_frame, unsigned int _width,
                  unsigned int _height, unsigned int _depth,
                  const std::string &_format)> _subscriber) override;
      public: virtual RenderTargetPtr RenderTarget() const override;

      public: virtual void SetRayCount(int _samples) override;
      public: virtual void SetVerticalRayCount(int _samples) override;
      public: virtual void SetAngleMin(double _angle) override;
      public: virtual void SetAngleMax(double _angle) override;
      public: virtual void SetVerticalAngleMin(const double _angle) override;
      public: virtual void SetVerticalAngleMax(const double _angle) override;
      public: virtual void SetNearClipPlane(const double _near) override;
      public: virtual void SetFarClipPlane(const double _far) override;
      public: virtual void SetHorizontalResolution(double _resolution) override;
      public: virtual void SetVerticalResolution(double _resolution) override;

      /// \brief Attach explicit hardware-RT RayTable spec (rolling-shutter /
      /// non-uniform beam pattern).
      public: void SetRayTable(const remote::RayTableSpec &_rayTable);

      /// \brief Clear explicit RayTable and revert to uniform spherical scan.
      public: void ClearRayTable();

      /// \brief True if an explicit RayTableSpec is attached.
      public: bool HasRayTable() const { return this->hasRayTable; }

      /// \brief Inspect attached RayTableSpec.
      public: const remote::RayTableSpec &RayTable() const
      {
        return this->rayTable;
      }

      /// \brief Request per-ray semantic IDs in SensorBatchResult.
      public: void SetRequestSemanticIds(bool _enable);

      /// \brief Latest per-ray semantic IDs returned by the remote renderer.
      public: const std::vector<uint32_t> &SemanticIds() const
      {
        return this->lastSemanticIds;
      }

      /// \brief Latest per-ray return indices returned by the remote renderer.
      public: const std::vector<uint8_t> &ReturnIndices() const
      {
        return this->lastReturnIndices;
      }

      public: virtual remote::SensorUpsert ToSensorUpsert() const override;
      public: virtual remote::SensorTriggerItem ToTriggerItem() const override;
      public: virtual void ApplyBatchResult(
                  const remote::SensorResultItem &_result) override;
      public: virtual void ApplyBatchResultMutable(
                  remote::SensorResultItem &_result) override;

      private: void PopulateGpuRaysScan(
                   const remote::SensorResultItem &_result);

      private: RemoteRenderTexturePtr renderTexture;
      private: std::vector<float> scanBuffer;  // 3 floats/ray: [range, intensity, 0]
      private: bool scanUsesExternal = false;
      private: std::vector<uint32_t> lastSemanticIds;
      private: std::vector<uint8_t> lastReturnIndices;
      private: bool hasRayTable = false;
      private: bool requestSemanticIds = false;
      private: remote::RayTableSpec rayTable;
      private: common::EventT<void(const float *, unsigned int, unsigned int,
                   unsigned int, const std::string &)> newGpuRaysFrame;

      private: friend class RemoteScene;
    };

    /// \brief Proxy ThermalCamera.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteThermalCamera :
      public BaseThermalCamera<RemoteSensor>
    {
      protected: RemoteThermalCamera();

      public: virtual ~RemoteThermalCamera();

      public: virtual void Init() override;
      public: virtual void PreRender() override;
      public: virtual void Render() override;
      public: virtual void PostRender() override;
      public: virtual void Destroy() override;
      public: virtual common::ConnectionPtr ConnectNewThermalFrame(
                  std::function<void(const uint16_t *, unsigned int,
                  unsigned int, unsigned int,
                  const std::string &)> _subscriber) override;

      public: virtual void SetImageWidth(const unsigned int _width) override;
      public: virtual void SetImageHeight(const unsigned int _height) override;
      public: virtual void SetImageFormat(
                  PixelFormat _format, bool _reinterpretable = false) override;
      public: virtual void SetHFOV(const math::Angle &_hfov) override;
      public: virtual void SetAspectRatio(const double _ratio) override;
      public: virtual void SetAntiAliasing(const unsigned int _aa) override;
      public: virtual void SetNearClipPlane(const double _near) override;
      public: virtual void SetFarClipPlane(const double _far) override;
      public: virtual void SetProjectionType(
                  CameraProjectionType _type) override;
      public: virtual void SetProjectionMatrix(
                  const math::Matrix4d &_matrix) override;
      public: virtual math::Matrix4d ProjectionMatrix() const override;
      public: virtual void SetAmbientTemperature(float _ambient) override;
      public: virtual void SetAmbientTemperatureRange(float _range) override;
      public: virtual void SetMinTemperature(float _min) override;
      public: virtual void SetMaxTemperature(float _max) override;
      public: virtual void SetLinearResolution(float _resolution) override;
      public: virtual void SetHeatSourceTemperatureRange(
                  float _range) override;

      public: virtual remote::SensorUpsert ToSensorUpsert() const override;
      public: virtual remote::SensorTriggerItem ToTriggerItem() const override;
      public: virtual void ApplyBatchResult(
                  const remote::SensorResultItem &_result) override;
      public: virtual void ApplyBatchResultMutable(
                  remote::SensorResultItem &_result) override;

      protected: virtual RenderTargetPtr RenderTarget() const override;

      private: RemoteRenderTexturePtr thermalTexture;
      private: bool customProjectionMatrix = false;
      private: bool renderPassesApplied = false;
      private: std::vector<uint16_t> thermalBuffer;
      private: bool thermalUsesExternal = false;
      private: common::EventT<void(const uint16_t *, unsigned int, unsigned int,
                   unsigned int, const std::string &)> newThermalFrame;

      private: friend class RemoteScene;
    };

    /// \brief Proxy SegmentationCamera.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteSegmentationCamera :
      public BaseSegmentationCamera<RemoteSensor>
    {
      protected: RemoteSegmentationCamera();

      public: virtual ~RemoteSegmentationCamera();

      public: virtual void Init() override;
      public: virtual void PreRender() override;
      public: virtual void Render() override;
      public: virtual void PostRender() override;
      public: virtual void Destroy() override;
      public: virtual void CreateSegmentationTexture() override;
      public: virtual uint8_t *SegmentationData() const override;
      public: virtual void LabelMapFromColoredBuffer(
                  uint8_t *_labelBuffer) const override;
      public: virtual common::ConnectionPtr ConnectNewSegmentationFrame(
                  std::function<void(const uint8_t *, unsigned int,
                  unsigned int, unsigned int,
                  const std::string &)> _subscriber) override;

      public: virtual void SetImageWidth(const unsigned int _width) override;
      public: virtual void SetImageHeight(const unsigned int _height) override;
      public: virtual void SetImageFormat(
                  PixelFormat _format, bool _reinterpretable = false) override;
      public: virtual void SetHFOV(const math::Angle &_hfov) override;
      public: virtual void SetAspectRatio(const double _ratio) override;
      public: virtual void SetAntiAliasing(const unsigned int _aa) override;
      public: virtual void SetNearClipPlane(const double _near) override;
      public: virtual void SetFarClipPlane(const double _far) override;
      public: virtual void SetProjectionType(
                  CameraProjectionType _type) override;
      public: virtual void SetProjectionMatrix(
                  const math::Matrix4d &_matrix) override;
      public: virtual math::Matrix4d ProjectionMatrix() const override;
      public: virtual void SetSegmentationType(
                  SegmentationType _type) override;
      public: virtual void EnableColoredMap(bool _enable) override;
      public: virtual void SetBackgroundColor(
                  const math::Color &_color) override;
      public: virtual void SetBackgroundLabel(int _label) override;

      public: virtual remote::SensorUpsert ToSensorUpsert() const override;
      public: virtual remote::SensorTriggerItem ToTriggerItem() const override;
      public: virtual void ApplyBatchResult(
                  const remote::SensorResultItem &_result) override;
      public: virtual void ApplyBatchResultMutable(
                  remote::SensorResultItem &_result) override;

      protected: virtual RenderTargetPtr RenderTarget() const override;

      private: RemoteRenderTexturePtr segTexture;
      private: bool customProjectionMatrix = false;
      private: std::vector<uint8_t> segBuffer;
      private: std::vector<uint32_t> lastSemanticIds;
      private: bool segUsesExternalRgb = false;
      private: bool segUsesExternalSemantic = false;
      private: common::EventT<void(const uint8_t *, unsigned int, unsigned int,
                   unsigned int, const std::string &)> newSegmentationFrame;

      private: friend class RemoteScene;
    };

    /// \brief Proxy WideAngleCamera.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteWideAngleCamera :
      public BaseWideAngleCamera<RemoteSensor>
    {
      protected: RemoteWideAngleCamera();
      public: virtual ~RemoteWideAngleCamera();

      public: virtual void Init() override;
      public: virtual void PreRender() override;
      public: virtual void Render() override;
      public: virtual void PostRender() override;
      public: virtual void Copy(Image &_image) const override;
      public: virtual void Destroy() override;
      public: virtual void SetLens(const CameraLens &_lens) override;
      public: virtual void SetImageWidth(const unsigned int _width) override;
      public: virtual void SetImageHeight(const unsigned int _height) override;
      public: virtual void SetImageFormat(
                  PixelFormat _format, bool _reinterpretable = false) override;
      public: virtual void SetHFOV(const math::Angle &_hfov) override;
      public: virtual void SetAspectRatio(const double _ratio) override;
      public: virtual void SetAntiAliasing(const unsigned int _aa) override;
      public: virtual void SetNearClipPlane(const double _near) override;
      public: virtual void SetFarClipPlane(const double _far) override;
      public: virtual math::Vector3d Project3d(
                  const math::Vector3d &_pt) const override;
      public: uint32_t EnvTextureSize() const;
      public: void SetEnvTextureSize(uint32_t _size);
      public: virtual common::ConnectionPtr ConnectNewWideAngleFrame(
                  std::function<void(const unsigned char *, unsigned int,
                  unsigned int, unsigned int,
                  const std::string &)> _subscriber) override;

      public: virtual remote::SensorUpsert ToSensorUpsert() const override;
      public: virtual remote::SensorTriggerItem ToTriggerItem() const override;
      public: virtual void ApplyBatchResult(
                  const remote::SensorResultItem &_result) override;
      public: virtual void ApplyBatchResultMutable(
                  remote::SensorResultItem &_result) override;

      protected: virtual RenderTargetPtr RenderTarget() const override;

      private: RemoteRenderTexturePtr wideTexture;
      private: uint32_t envTextureSize = 512u;
      private: bool renderPassesApplied = false;
      private: std::vector<unsigned char> wideBuffer;
      private: bool wideUsesExternal = false;
      private: common::EventT<void(const unsigned char *, unsigned int,
                   unsigned int, unsigned int,
                   const std::string &)> newWideAngleFrame;

      private: friend class RemoteScene;
    };

    /// \brief Proxy BoundingBoxCamera.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteBoundingBoxCamera :
      public BaseBoundingBoxCamera<RemoteSensor>
    {
      protected: RemoteBoundingBoxCamera();
      public: virtual ~RemoteBoundingBoxCamera();

      public: virtual void Init() override;
      public: virtual void PreRender() override;
      public: virtual void Render() override;
      public: virtual void PostRender() override;
      public: virtual void Destroy() override;
      public: virtual void SetImageWidth(const unsigned int _width) override;
      public: virtual void SetImageHeight(const unsigned int _height) override;
      public: virtual void SetImageFormat(
                  PixelFormat _format, bool _reinterpretable = false) override;
      public: virtual void SetHFOV(const math::Angle &_hfov) override;
      public: virtual void SetAspectRatio(const double _ratio) override;
      public: virtual void SetAntiAliasing(const unsigned int _aa) override;
      public: virtual void SetNearClipPlane(const double _near) override;
      public: virtual void SetFarClipPlane(const double _far) override;
      public: virtual void SetProjectionType(
                  CameraProjectionType _type) override;
      public: virtual void SetProjectionMatrix(
                  const math::Matrix4d &_matrix) override;
      public: virtual math::Matrix4d ProjectionMatrix() const override;
      public: virtual void SetBoundingBoxType(BoundingBoxType _type) override;
      public: virtual common::ConnectionPtr ConnectNewBoundingBoxes(
                  std::function<void(
                  const std::vector<BoundingBox> &)> _subscriber) override;
      public: virtual void DrawBoundingBox(unsigned char *_data,
                  const math::Color &_color,
                  const BoundingBox &_box) const override;

      public: virtual remote::SensorUpsert ToSensorUpsert() const override;
      public: virtual remote::SensorTriggerItem ToTriggerItem() const override;
      public: virtual void ApplyBatchResult(
                  const remote::SensorResultItem &_result) override;
      public: virtual void ApplyBatchResultMutable(
                  remote::SensorResultItem &_result) override;

      protected: virtual RenderTargetPtr RenderTarget() const override;

      private: RemoteRenderTexturePtr bboxTexture;
      private: bool customProjectionMatrix = false;
      private: common::EventT<void(const std::vector<BoundingBox> &)>
                   newBoundingBoxes;

      private: friend class RemoteScene;
    };
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTESENSOR_HH_
