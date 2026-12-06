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
#ifndef GZ_RENDERING_REMOTE_REMOTESCENE_HH_
#define GZ_RENDERING_REMOTE_REMOTESCENE_HH_

#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "gz/rendering/Storage.hh"
#include "gz/rendering/base/BaseScene.hh"
#include "gz/rendering/remote/Export.hh"
#include "gz/rendering/remote/RemoteProtocol.hh"
#include "gz/rendering/remote/RemoteRenderTypes.hh"
#include "gz/rendering/remote/RemoteViewportInterface.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    class RemoteScenePrivate;

    /// \brief Proxy Scene maintaining a CPU shadow scene graph, dirty-batch
    /// tracking flushed in PreRender(), zero-IPC local reads, flush-then-RPC
    /// RayPick/SensorBatch, and overlay_client SceneMeta mirroring.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteScene :
      public BaseScene,
      public remote::RemoteSceneInterface
    {
      protected: RemoteScene(unsigned int _id, const std::string &_name);

      public: virtual ~RemoteScene();

      // BaseScene overrides
      public: virtual void Fini() override;
      public: virtual RenderEngine *Engine() const override;
      public: virtual VisualPtr RootVisual() const override;
      public: virtual math::Color AmbientLight() const override;
      public: virtual void SetAmbientLight(const math::Color &_color) override;
      public: virtual void SetBackgroundColor(
                  const math::Color &_color) override;
      public: virtual void SetSkyEnabled(bool _enabled) override;
      public: virtual bool SkyEnabled() const override;
      public: virtual void PreRender() override;
      public: virtual void PostRender() override;
      public: virtual void Clear() override;
      public: virtual void Destroy() override;
      public: virtual VisualPtr VisualAt(
                  const CameraPtr &_camera,
                  const math::Vector2i &_mousePos) override;

      // RemoteSceneInterface overrides
      public: virtual std::string Role() const override;
      public: virtual bool IsOverlayClient() const override;
      public: virtual bool AuthoritativePresent() const override;
      public: virtual bool IsRemoteConnected() const override;
      public: virtual uint64_t RemoteClientId() const override;
      public: virtual uint64_t RemoteWorldEpoch() const override;
      public: virtual std::string NamespacePrefix() const override;
      public: virtual bool SyncSceneMeta(
                  std::vector<remote::RemoteEntityMeta> &_outMeta) override;
      public: virtual void SetRemoteVisualFlags(
                  uint64_t _id,
                  bool _byEntityId,
                  bool _setVisibilityMask, uint32_t _visibilityMask,
                  bool _setDepthCheck, bool _depthCheck,
                  bool _setWireframe, bool _wireframe,
                  bool _setTransparency, float _transparency,
                  bool _setVisible = false, bool _visible = true) override;
      public: virtual bool ExecuteSensorBatch(
                  std::chrono::steady_clock::duration _simTime,
                  const std::vector<std::string> &_sensorNames) override;
      public: virtual void BeginSensorBatch(double _simTimeSec) override;
      public: virtual void QueueSensorForBatch(
                  const SensorPtr &_sensor) override;
      public: virtual bool FlushSensorBatch() override;
      public: virtual void FlushSceneDeltas() override;
      public: virtual bool GetRendererSettings(
                  remote::RendererSettings &_out) override;
      public: virtual bool SetRendererSettings(
                  const remote::RendererSettingsRequest &_req,
                  remote::RendererSettings &_out) override;
      public: virtual bool GetViewportStats(
                  remote::RemoteViewportStats &_out) const override;

      // Internal dirty-tracking & RPC helpers used by Remote* objects
      public: void MarkNodeCreated(uint64_t _nodeId);
      public: void MarkNodeTransformDirty(
                  uint64_t _nodeId, bool _reparent = false);
      public: void MarkNodeDestroyed(uint64_t _nodeId);
      public: void MarkMaterialDirty(uint64_t _matId);
      public: void MarkMaterialDestroyed(uint64_t _matId);
      public: void MarkLightDirty(uint64_t _lightId);
      public: void MarkLightDestroyed(uint64_t _lightId);
      public: void MarkSensorDirty(uint64_t _sensorId);
      public: void MarkSensorDestroyed(uint64_t _sensorId);
      public: void RegisterDynamicGeometry(
                  const std::shared_ptr<RemoteDynamicGeometry> &_geom);
      public: void MarkDynamicGeometryDirty(uint64_t _geomId);
      public: void MarkDynamicGeometryDestroyed(uint64_t _geomId);
      public: void QueueVisualFlagsUpdate(
                  const remote::VisualFlagsUpdate &_flags);

      public: uint64_t NextDynamicGeomId();
      public: bool ExecuteSingleSensor(RemoteSensor *_sensor);
      public: int AssignedSensorWorkerIndex(uint64_t _sensorId) const;
      public: void OnCameraViewportEnabledChanged(
                  uint64_t _sensorId, bool _enabled);
      public: bool PerformRayPick(
                  const remote::RayPickRequest &_req,
                  remote::RayPickReply &_rep);
      public: bool ConfigureRemoteViewport(
                  const remote::ViewportConfig &_cfg,
                  remote::ViewportConfigReply &_rep);
      public: VisualPtr FindVisualByRemoteIdOrEntity(
                  uint64_t _visualId, uint64_t _entityId,
                  const std::string &_name) const;

      /// \brief Returns the most recently flushed SceneDeltaBatch (for
      /// diagnostics & unit testing).
      public: remote::SceneDeltaBatch LastFlushedBatch() const;

      /// \brief Total number of non-empty SceneDeltaBatch flushes performed.
      public: uint64_t FlushCount() const;

      /// \brief Set scene-level PropertyKV (e.g. hdri_uri, Nishita sky params).
      public: void SetSceneExtensionProperty(const remote::PropertyKV &_prop);

      // BaseScene protected factory overrides
      protected: virtual bool LoadImpl() override;
      protected: virtual bool InitImpl() override;

      protected: virtual COMVisualPtr CreateCOMVisualImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual InertiaVisualPtr CreateInertiaVisualImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual JointVisualPtr CreateJointVisualImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual LightVisualPtr CreateLightVisualImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual DirectionalLightPtr CreateDirectionalLightImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual PointLightPtr CreatePointLightImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual SpotLightPtr CreateSpotLightImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual CameraPtr CreateCameraImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual DepthCameraPtr CreateDepthCameraImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual ThermalCameraPtr CreateThermalCameraImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual WideAngleCameraPtr CreateWideAngleCameraImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual BoundingBoxCameraPtr CreateBoundingBoxCameraImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual SegmentationCameraPtr CreateSegmentationCameraImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual GpuRaysPtr CreateGpuRaysImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual VisualPtr CreateVisualImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual ArrowVisualPtr CreateArrowVisualImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual AxisVisualPtr CreateAxisVisualImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual GizmoVisualPtr CreateGizmoVisualImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual GeometryPtr CreateBoxImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual GeometryPtr CreateConeImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual GeometryPtr CreateCylinderImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual GeometryPtr CreatePlaneImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual GeometryPtr CreateSphereImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual MeshPtr CreateMeshImpl(
                     unsigned int _id, const std::string &_name,
                     const MeshDescriptor &_desc) override;
      protected: virtual CapsulePtr CreateCapsuleImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual HeightmapPtr CreateHeightmapImpl(
                     unsigned int _id, const std::string &_name,
                     const HeightmapDescriptor &_desc) override;
      protected: virtual GridPtr CreateGridImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual MarkerPtr CreateMarkerImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual LidarVisualPtr CreateLidarVisualImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual FrustumVisualPtr CreateFrustumVisualImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual WireBoxPtr CreateWireBoxImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual TextPtr CreateTextImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual MaterialPtr CreateMaterialImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual RenderTexturePtr CreateRenderTextureImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual RenderWindowPtr CreateRenderWindowImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual RayQueryPtr CreateRayQueryImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual ParticleEmitterPtr CreateParticleEmitterImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual ProjectorPtr CreateProjectorImpl(
                     unsigned int _id, const std::string &_name) override;

      protected: virtual LightStorePtr Lights() const override;
      protected: virtual SensorStorePtr Sensors() const override;
      protected: virtual VisualStorePtr Visuals() const override;
      protected: virtual MaterialMapPtr Materials() const override;

      protected: bool InitObject(
                     RemoteObjectPtr _object,
                     unsigned int _id,
                     const std::string &_name);

      private: RemoteScenePtr SharedThis();
      private: size_t AssignSensorWorkerLocked(
                   uint64_t _sensorId,
                   const std::string &_name,
                   size_t _workerCount);
      private: GeometryPtr CreatePrimitiveGeometry(
                   unsigned int _id, const std::string &_name,
                   remote::GeometryKind _kind);
      private: void OnViewportNotify(const uint8_t *_data, size_t _len);

      private: std::unique_ptr<RemoteScenePrivate> dataPtr;

      private: friend class RemoteRenderEngine;
    };
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTESCENE_HH_
