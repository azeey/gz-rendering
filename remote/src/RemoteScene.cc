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
#include <algorithm>
#include <atomic>
#include <chrono>
#ifndef __EMSCRIPTEN__
  #include <condition_variable>
  #include <thread>
#endif
#include <deque>
#include <functional>
#include <mutex>
#include <string_view>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <gz/common/Console.hh>

#include "gz/rendering/remote/RemoteGeometry.hh"
#include "gz/rendering/remote/RemoteLight.hh"
#include "gz/rendering/remote/RemoteMaterial.hh"
#include "gz/rendering/remote/RemoteNode.hh"
#include "gz/rendering/remote/RemoteRayQuery.hh"
#include "gz/rendering/remote/RemoteRenderEngine.hh"
#include "gz/rendering/remote/RemoteRenderTarget.hh"
#include "gz/rendering/remote/RemoteScene.hh"
#include "gz/rendering/remote/RemoteSensor.hh"
#include "gz/rendering/remote/RemoteStorage.hh"
#include "gz/rendering/remote/RemoteTransport.hh"
#include "gz/rendering/remote/RemoteVisual.hh"

using namespace gz;
using namespace rendering;

namespace
{
  /// \brief Canonical grouping key so companion sub-sensors (e.g.
  /// SegmentationCameraSensor's "<sensor>_rgbCamera" or DVL's
  /// "<sensor>_depth_sensor" / "<sensor>_image_sensor") are always assigned
  /// to the exact same worker as their parent sensor.
  std::string CanonicalSensorGroupName(const std::string &_name)
  {
    static constexpr std::string_view kSuffixes[] = {
        "_rgbCamera",
        "_depth_sensor",
        "_image_sensor",
    };
    for (const std::string_view sfx : kSuffixes)
    {
      if (_name.size() > sfx.size() &&
          _name.compare(_name.size() - sfx.size(), sfx.size(), sfx) == 0)
      {
        return _name.substr(0, _name.size() - sfx.size());
      }
    }
    return _name;
  }

  /// \brief Persistent reusable thread pool for parallel per-worker
  /// CallSensorBatch() dispatch (zero per-frame thread creation overhead).
  /// Under single-threaded Emscripten, executes sequentially without threads.
  class SensorDispatchPool
  {
#ifdef __EMSCRIPTEN__
    public: void EnsureThreads(size_t) {}
    public: void RunParallel(std::vector<std::function<void()>> &_tasks)
    {
      for (auto &fn : _tasks)
      {
        if (fn)
          fn();
      }
    }
    public: void Shutdown() {}
#else
    public: ~SensorDispatchPool() { this->Shutdown(); }

    public: void EnsureThreads(size_t _count)
    {
      std::lock_guard<std::mutex> lk(this->mtx_);
      if (this->stopping_)
        return;
      while (this->threads_.size() < _count)
      {
        this->threads_.emplace_back([this]() { this->WorkerLoop(); });
      }
    }

    public: void RunParallel(std::vector<std::function<void()>> &_tasks)
    {
      if (_tasks.empty())
        return;
      if (_tasks.size() == 1u)
      {
        _tasks[0]();
        return;
      }

      const size_t bgCount = _tasks.size() - 1u;
      this->EnsureThreads(bgCount);

      size_t remaining = bgCount;
      std::mutex doneMtx;
      std::condition_variable doneCv;

      {
        std::lock_guard<std::mutex> lk(this->mtx_);
        if (this->stopping_)
        {
          for (auto &fn : _tasks)
            fn();
          return;
        }
        for (size_t i = 1u; i < _tasks.size(); ++i)
        {
          auto fn = std::move(_tasks[i]);
          this->queue_.push_back(
              [fn = std::move(fn), &remaining, &doneMtx, &doneCv]() mutable
              {
                fn();
                std::lock_guard<std::mutex> dlk(doneMtx);
                if (--remaining == 0u)
                  doneCv.notify_one();
              });
        }
      }
      this->cv_.notify_all();

      // Run task 0 concurrently on the calling thread.
      _tasks[0]();

      // Wait until all background tasks have completed and released doneMtx.
      std::unique_lock<std::mutex> dlk(doneMtx);
      doneCv.wait(dlk, [&remaining]() { return remaining == 0u; });
    }

    public: void Shutdown()
    {
      std::vector<std::thread> toJoin;
      {
        std::lock_guard<std::mutex> lk(this->mtx_);
        this->stopping_ = true;
        toJoin.swap(this->threads_);
      }
      this->cv_.notify_all();
      for (auto &t : toJoin)
      {
        if (t.joinable())
          t.join();
      }
    }

    private: void WorkerLoop()
    {
      for (;;)
      {
        std::function<void()> job;
        {
          std::unique_lock<std::mutex> lk(this->mtx_);
          this->cv_.wait(lk, [this]()
          {
            return this->stopping_ || !this->queue_.empty();
          });
          if (this->stopping_ && this->queue_.empty())
            return;
          job = std::move(this->queue_.front());
          this->queue_.pop_front();
        }
        job();
      }
    }

    private: std::mutex mtx_;
    private: std::condition_variable cv_;
    private: std::deque<std::function<void()>> queue_;
    private: std::vector<std::thread> threads_;
    private: bool stopping_ = false;
#endif  // __EMSCRIPTEN__
  };
}  // namespace

struct WorkerBatchScratch
{
  std::vector<std::pair<uint64_t, RemoteSensorPtr>> targets;
  remote::SensorBatchTrigger trig;
  remote::SensorBatchResult res;
  bool ok = false;
};

class gz::rendering::RemoteScenePrivate
{
  public: RemoteVisualPtr rootVisual;
  public: RemoteSensorStorePtr sensors;
  public: RemoteVisualStorePtr visuals;
  public: RemoteLightStorePtr lights;
  public: RemoteMaterialMapPtr materials;

  public: math::Color ambientLight{0.4f, 0.4f, 0.4f, 1.0f};
  public: bool skyEnabled = false;
  public: bool sceneConfigDirty = true;
  public: std::atomic<bool> anyDirty{true};
  public: std::vector<remote::PropertyKV> sceneExtProps;

  public: mutable std::mutex dirtyMtx;
  public: std::unordered_set<uint64_t> dirtyCreates;
  public: std::unordered_set<uint64_t> dirtyTransforms;
  public: std::unordered_set<uint64_t> dirtyReparents;
  public: std::unordered_set<uint64_t> dirtyMaterials;
  public: std::unordered_set<uint64_t> dirtyLights;
  public: std::unordered_set<uint64_t> dirtySensors;
  public: std::unordered_set<uint64_t> dirtyDynamicGeoms;
  public: std::vector<remote::VisualFlagsUpdate> dirtyVisualFlags;

  public: std::unordered_set<uint64_t> dirtyDestroyNodes;
  public: std::unordered_set<uint64_t> dirtyDestroyLights;
  public: std::unordered_set<uint64_t> dirtyDestroySensors;
  public: std::unordered_set<uint64_t> dirtyDestroyMaterials;
  public: std::unordered_set<uint64_t> dirtyDestroyDynamicGeoms;

  public: std::unordered_set<uint64_t> syncedNodes;
  public: std::unordered_map<uint64_t, std::weak_ptr<RemoteMaterial>>
              materialsById;
  public: std::unordered_map<uint64_t, std::weak_ptr<RemoteDynamicGeometry>>
              dynamicGeoms;
  public: std::unordered_map<uint64_t, RemoteVisualPtr> mirroredByRemoteVisualId;
  public: std::unordered_map<uint64_t, RemoteVisualPtr> mirroredByEntityId;
  public: std::atomic<uint32_t> mirroredVisualCount{0};
  public: std::atomic<uint32_t> mirroredLightCount{0};
  public: std::atomic<uint32_t> mirroredSensorCount{0};

  public: std::atomic<uint64_t> nextDynGeomId{1};
  public: std::atomic<uint64_t> deltaSeq{0};
  public: std::atomic<uint64_t> sensorBatchSeq{0};
  public: std::atomic<uint64_t> flushCount{0};
  public: remote::SceneDeltaBatch lastFlushedBatch;

  public: std::mutex pubMtx;
  public: std::shared_ptr<remote::RemoteTransport::Publisher> deltaPub;
  public: std::unordered_map<std::string,
              std::shared_ptr<remote::RemoteTransport::Publisher>>
              workerDeltaPubs;
  public: std::unordered_map<std::string, uint64_t> destDeltaSeq;
  public: uint64_t primaryDeltaSeq = 0;

  // Multi-worker sensor assignment state (protected by dirtyMtx)
  public: size_t nextSensorWorkerIdx = 0;
  public: std::unordered_map<uint64_t, size_t> sensorIdToWorker;
  public: std::unordered_map<std::string, size_t> sensorGroupToWorker;
  public: std::unordered_map<size_t, std::vector<uint64_t>>
              pendingWorkerSensorDestroys;

  public: std::shared_ptr<std::atomic<bool>> aliveToken =
              std::make_shared<std::atomic<bool>>(true);
  public: uint64_t viewportSubId = 0;
  public: mutable std::mutex cameraMapMtx;
  public: std::unordered_map<uint64_t, std::weak_ptr<RemoteCamera>>
              camerasById;

  // Sensor batching accumulation & reusable zero-copy buffers
  public: double activeBatchSimTime = 0.0;
  public: std::vector<RemoteSensorPtr> queuedBatchSensors;
  public: std::mutex sensorBatchMtx;
  public: std::vector<std::pair<uint64_t, RemoteSensorPtr>>
              reusableTargetSensors;
  public: remote::SensorBatchTrigger reusableSensorTrig;
  public: remote::SensorBatchResult reusableSensorResult;
  public: std::vector<WorkerBatchScratch> workerScratch;
  public: SensorDispatchPool sensorDispatchPool;

  // Rate limit for on-demand SyncSceneMeta refreshes inside VisualAt()
  public: std::chrono::steady_clock::time_point lastVisualAtMetaRefresh{};
};

//////////////////////////////////////////////////
RemoteScene::RemoteScene(unsigned int _id, const std::string &_name)
  : BaseScene(_id, _name),
    dataPtr(std::make_unique<RemoteScenePrivate>())
{
}

//////////////////////////////////////////////////
RemoteScene::~RemoteScene()
{
  if (this->dataPtr)
    this->dataPtr->sensorDispatchPool.Shutdown();
  if (this->dataPtr && this->dataPtr->aliveToken)
    this->dataPtr->aliveToken->store(false, std::memory_order_release);
  if (this->dataPtr && this->dataPtr->viewportSubId != 0u)
  {
    const uint64_t subId = this->dataPtr->viewportSubId;
    this->dataPtr->viewportSubId = 0u;
    if (auto *eng = RemoteRenderEngine::Instance())
    {
      if (auto transport = eng->Transport())
        transport->UndeclareSubscriber(subId);
    }
  }
  if (this->dataPtr)
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->pubMtx);
    this->dataPtr->deltaPub.reset();
    this->dataPtr->workerDeltaPubs.clear();
  }
  this->Fini();
}

//////////////////////////////////////////////////
RemoteScenePtr RemoteScene::SharedThis()
{
  return std::dynamic_pointer_cast<RemoteScene>(this->shared_from_this());
}

//////////////////////////////////////////////////
void RemoteScene::Fini()
{
  BaseScene::Fini();
}

//////////////////////////////////////////////////
RenderEngine *RemoteScene::Engine() const
{
  return RemoteRenderEngine::Instance();
}

//////////////////////////////////////////////////
VisualPtr RemoteScene::RootVisual() const
{
  return this->dataPtr->rootVisual;
}

//////////////////////////////////////////////////
math::Color RemoteScene::AmbientLight() const
{
  return this->dataPtr->ambientLight;
}

//////////////////////////////////////////////////
void RemoteScene::SetAmbientLight(const math::Color &_color)
{
  this->dataPtr->ambientLight = _color;
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  this->dataPtr->sceneConfigDirty = true;
  this->dataPtr->anyDirty.store(true, std::memory_order_release);
}

//////////////////////////////////////////////////
void RemoteScene::SetBackgroundColor(const math::Color &_color)
{
  BaseScene::SetBackgroundColor(_color);
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  this->dataPtr->sceneConfigDirty = true;
  this->dataPtr->anyDirty.store(true, std::memory_order_release);
}

//////////////////////////////////////////////////
void RemoteScene::SetSkyEnabled(bool _enabled)
{
  this->dataPtr->skyEnabled = _enabled;
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  this->dataPtr->sceneConfigDirty = true;
  this->dataPtr->anyDirty.store(true, std::memory_order_release);
}

//////////////////////////////////////////////////
bool RemoteScene::SkyEnabled() const
{
  return this->dataPtr->skyEnabled;
}

//////////////////////////////////////////////////
void RemoteScene::SetSceneExtensionProperty(const remote::PropertyKV &_prop)
{
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  for (auto &kv : this->dataPtr->sceneExtProps)
  {
    if (kv.key == _prop.key)
    {
      kv = _prop;
      this->dataPtr->sceneConfigDirty = true;
      this->dataPtr->anyDirty.store(true, std::memory_order_release);
      return;
    }
  }
  this->dataPtr->sceneExtProps.push_back(_prop);
  this->dataPtr->sceneConfigDirty = true;
  this->dataPtr->anyDirty.store(true, std::memory_order_release);
}

//////////////////////////////////////////////////
bool RemoteScene::LoadImpl()
{
  return true;
}

//////////////////////////////////////////////////
bool RemoteScene::InitImpl()
{
  this->dataPtr->sensors = std::make_shared<RemoteSensorStore>();
  this->dataPtr->visuals = std::make_shared<RemoteVisualStore>();
  this->dataPtr->lights = std::make_shared<RemoteLightStore>();
  this->dataPtr->materials = std::make_shared<RemoteMaterialMap>();

  auto root = RemoteVisualPtr(new RemoteVisual());
  this->InitObject(root, this->CreateObjectId(), "root");
  this->dataPtr->rootVisual = root;
  // Root visual is implicit (parent_id == 0 on wire), do not emit as create
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
    this->dataPtr->dirtyCreates.erase(static_cast<uint64_t>(root->Id()));
  }

  auto *eng = RemoteRenderEngine::Instance();
  if (auto transport = eng->Transport())
  {
    if (transport->IsOpen())
    {
      {
        std::lock_guard<std::mutex> lk(this->dataPtr->pubMtx);
        this->dataPtr->deltaPub = transport->DeclarePublisher(
            remote::topics::SceneDeltaPub(eng->SessionName()),
            /*_blockOnCongestion=*/true);
      }

      auto alive = this->dataPtr->aliveToken;
      std::weak_ptr<RemoteScene> weakSelf = this->SharedThis();
      this->dataPtr->viewportSubId = transport->DeclareSubscriberWithId(
          remote::topics::ViewportNotifyWildcard(eng->SessionName()),
          [alive, weakSelf](const uint8_t *_data, size_t _len, bool)
          {
            if (!alive->load(std::memory_order_acquire))
              return;
            auto self = weakSelf.lock();
            if (!self)
              return;
            self->OnViewportNotify(_data, _len);
          });
    }
  }

  // Eagerly declare blocking SceneDelta publishers on any non-primary sensor
  // workers so the first FlushSceneDeltas() incurs zero declaration latency.
  if (!this->IsOverlayClient())
  {
    const auto workers = eng->SensorWorkers();
    const std::string deltaTopic =
        remote::topics::SceneDeltaPub(eng->SessionName());
    std::lock_guard<std::mutex> lk(this->dataPtr->pubMtx);
    for (const auto &w : workers)
    {
      if (!w || w->is_primary || !w->transport || !w->transport->IsOpen())
        continue;
      if (auto pub = w->transport->DeclarePublisher(deltaTopic, true))
        this->dataPtr->workerDeltaPubs[w->endpoint] = std::move(pub);
    }
  }
  return true;
}

//////////////////////////////////////////////////
void RemoteScene::OnViewportNotify(const uint8_t *_data, size_t _len)
{
  if (!this->dataPtr->aliveToken->load(std::memory_order_acquire))
    return;

  remote::ViewportFrameNotify notify;
  if (!remote::Decode(_data, _len, notify))
    return;

  RemoteCameraPtr cam;
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->cameraMapMtx);
    auto it = this->dataPtr->camerasById.find(notify.camera_id);
    if (it != this->dataPtr->camerasById.end())
      cam = it->second.lock();
  }
  if (cam)
    cam->OnViewportFrameNotify(notify);
}

//////////////////////////////////////////////////
void RemoteScene::PreRender()
{
  // Let BaseScene run PreRender() on visuals, geometries, Grid/WireBox/Marker
  // so their RemoteDynamicGeometry buffers update before we serialize deltas.
  BaseScene::PreRender();
  this->FlushSceneDeltas();
}

//////////////////////////////////////////////////
void RemoteScene::PostRender()
{
  BaseScene::PostRender();
}

//////////////////////////////////////////////////
void RemoteScene::Clear()
{
  BaseScene::Clear();
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->cameraMapMtx);
    this->dataPtr->camerasById.clear();
  }
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  this->dataPtr->mirroredByRemoteVisualId.clear();
  this->dataPtr->mirroredByEntityId.clear();
  this->dataPtr->mirroredVisualCount.store(0u, std::memory_order_release);
  this->dataPtr->mirroredLightCount.store(0u, std::memory_order_release);
  this->dataPtr->mirroredSensorCount.store(0u, std::memory_order_release);
  this->dataPtr->syncedNodes.clear();
  this->dataPtr->sensorIdToWorker.clear();
  this->dataPtr->sensorGroupToWorker.clear();
  this->dataPtr->pendingWorkerSensorDestroys.clear();
  this->dataPtr->nextSensorWorkerIdx = 0u;
}

//////////////////////////////////////////////////
void RemoteScene::Destroy()
{
  this->dataPtr->sensorDispatchPool.Shutdown();
  this->dataPtr->aliveToken->store(false, std::memory_order_release);
  if (this->dataPtr->viewportSubId != 0u)
  {
    const uint64_t subId = this->dataPtr->viewportSubId;
    this->dataPtr->viewportSubId = 0u;
    if (auto *eng = RemoteRenderEngine::Instance())
    {
      if (auto transport = eng->Transport())
        transport->UndeclareSubscriber(subId);
    }
  }
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->cameraMapMtx);
    this->dataPtr->camerasById.clear();
  }
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->pubMtx);
    this->dataPtr->deltaPub.reset();
    this->dataPtr->workerDeltaPubs.clear();
    this->dataPtr->destDeltaSeq.clear();
    this->dataPtr->primaryDeltaSeq = 0u;
  }
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
    this->dataPtr->sensorIdToWorker.clear();
    this->dataPtr->sensorGroupToWorker.clear();
    this->dataPtr->pendingWorkerSensorDestroys.clear();
    this->dataPtr->nextSensorWorkerIdx = 0u;
  }
  BaseScene::Destroy();
}

//////////////////////////////////////////////////
// Dirty-set recording
//////////////////////////////////////////////////
void RemoteScene::MarkNodeCreated(uint64_t _nodeId)
{
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  this->dataPtr->dirtyDestroyNodes.erase(_nodeId);
  this->dataPtr->dirtyCreates.insert(_nodeId);
  this->dataPtr->anyDirty.store(true, std::memory_order_release);
}

void RemoteScene::MarkNodeTransformDirty(uint64_t _nodeId, bool _reparent)
{
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  this->dataPtr->dirtyTransforms.insert(_nodeId);
  if (_reparent)
    this->dataPtr->dirtyReparents.insert(_nodeId);
  this->dataPtr->anyDirty.store(true, std::memory_order_release);
}

void RemoteScene::MarkNodeDestroyed(uint64_t _nodeId)
{
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  this->dataPtr->dirtyCreates.erase(_nodeId);
  this->dataPtr->dirtyTransforms.erase(_nodeId);
  this->dataPtr->dirtyReparents.erase(_nodeId);
  if (this->dataPtr->syncedNodes.erase(_nodeId) > 0)
  {
    this->dataPtr->dirtyDestroyNodes.insert(_nodeId);
    this->dataPtr->anyDirty.store(true, std::memory_order_release);
  }
}

void RemoteScene::MarkMaterialDirty(uint64_t _matId)
{
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  this->dataPtr->dirtyDestroyMaterials.erase(_matId);
  this->dataPtr->dirtyMaterials.insert(_matId);
  this->dataPtr->anyDirty.store(true, std::memory_order_release);
}

void RemoteScene::MarkMaterialDestroyed(uint64_t _matId)
{
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  this->dataPtr->dirtyMaterials.erase(_matId);
  this->dataPtr->materialsById.erase(_matId);
  this->dataPtr->dirtyDestroyMaterials.insert(_matId);
  this->dataPtr->anyDirty.store(true, std::memory_order_release);
}

void RemoteScene::MarkLightDirty(uint64_t _lightId)
{
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  this->dataPtr->dirtyDestroyLights.erase(_lightId);
  this->dataPtr->dirtyLights.insert(_lightId);
  this->dataPtr->anyDirty.store(true, std::memory_order_release);
}

void RemoteScene::MarkLightDestroyed(uint64_t _lightId)
{
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  this->dataPtr->dirtyLights.erase(_lightId);
  this->dataPtr->dirtyDestroyLights.insert(_lightId);
  this->dataPtr->anyDirty.store(true, std::memory_order_release);
}

void RemoteScene::MarkSensorDirty(uint64_t _sensorId)
{
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  this->dataPtr->dirtyDestroySensors.erase(_sensorId);
  this->dataPtr->dirtySensors.insert(_sensorId);
  this->dataPtr->anyDirty.store(true, std::memory_order_release);
}

void RemoteScene::MarkSensorDestroyed(uint64_t _sensorId)
{
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->cameraMapMtx);
    this->dataPtr->camerasById.erase(_sensorId);
  }
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  this->dataPtr->dirtySensors.erase(_sensorId);
  this->dataPtr->dirtyDestroySensors.insert(_sensorId);
  this->dataPtr->anyDirty.store(true, std::memory_order_release);
}

void RemoteScene::RegisterDynamicGeometry(
    const std::shared_ptr<RemoteDynamicGeometry> &_geom)
{
  if (!_geom)
    return;
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  this->dataPtr->dynamicGeoms[_geom->Id()] = _geom;
}

void RemoteScene::MarkDynamicGeometryDirty(uint64_t _geomId)
{
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  this->dataPtr->dirtyDestroyDynamicGeoms.erase(_geomId);
  this->dataPtr->dirtyDynamicGeoms.insert(_geomId);
  this->dataPtr->anyDirty.store(true, std::memory_order_release);
}

void RemoteScene::MarkDynamicGeometryDestroyed(uint64_t _geomId)
{
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  this->dataPtr->dirtyDynamicGeoms.erase(_geomId);
  this->dataPtr->dynamicGeoms.erase(_geomId);
  this->dataPtr->dirtyDestroyDynamicGeoms.insert(_geomId);
  this->dataPtr->anyDirty.store(true, std::memory_order_release);
}

void RemoteScene::QueueVisualFlagsUpdate(
    const remote::VisualFlagsUpdate &_flags)
{
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  // Coalesce repeated identical-mask flag updates for the same visual (e.g.
  // BaseArrowVisual cascading SetVisible(true) then overriding Rotation back to
  // false), moving the latest update to the back to preserve apply order.
  for (auto it = this->dataPtr->dirtyVisualFlags.begin();
       it != this->dataPtr->dirtyVisualFlags.end(); ++it)
  {
    if (it->visual_id == _flags.visual_id &&
        it->entity_id == _flags.entity_id &&
        it->mask_bits == _flags.mask_bits)
    {
      this->dataPtr->dirtyVisualFlags.erase(it);
      break;
    }
  }
  this->dataPtr->dirtyVisualFlags.push_back(_flags);
  this->dataPtr->anyDirty.store(true, std::memory_order_release);
}

uint64_t RemoteScene::NextDynamicGeomId()
{
  return this->dataPtr->nextDynGeomId.fetch_add(1, std::memory_order_relaxed);
}

//////////////////////////////////////////////////
size_t RemoteScene::AssignSensorWorkerLocked(
    uint64_t _sensorId,
    const std::string &_name,
    size_t _workerCount)
{
  if (_workerCount == 0u)
    return 0u;

  auto idIt = this->dataPtr->sensorIdToWorker.find(_sensorId);
  if (idIt != this->dataPtr->sensorIdToWorker.end() &&
      idIt->second < _workerCount)
  {
    return idIt->second;
  }

  const std::string group = CanonicalSensorGroupName(_name);
  if (!group.empty())
  {
    auto grpIt = this->dataPtr->sensorGroupToWorker.find(group);
    if (grpIt != this->dataPtr->sensorGroupToWorker.end() &&
        grpIt->second < _workerCount)
    {
      this->dataPtr->sensorIdToWorker[_sensorId] = grpIt->second;
      return grpIt->second;
    }
  }

  const size_t idx = (this->dataPtr->nextSensorWorkerIdx++) % _workerCount;
  this->dataPtr->sensorIdToWorker[_sensorId] = idx;
  if (!group.empty())
    this->dataPtr->sensorGroupToWorker[group] = idx;
  return idx;
}

//////////////////////////////////////////////////
int RemoteScene::AssignedSensorWorkerIndex(uint64_t _sensorId) const
{
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  auto it = this->dataPtr->sensorIdToWorker.find(_sensorId);
  if (it == this->dataPtr->sensorIdToWorker.end())
    return -1;
  return static_cast<int>(it->second);
}

//////////////////////////////////////////////////
void RemoteScene::OnCameraViewportEnabledChanged(
    uint64_t _sensorId, bool _enabled)
{
  if (!_enabled)
    return;
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  auto it = this->dataPtr->sensorIdToWorker.find(_sensorId);
  if (it != this->dataPtr->sensorIdToWorker.end())
  {
    this->dataPtr->pendingWorkerSensorDestroys[it->second].push_back(_sensorId);
    this->dataPtr->sensorIdToWorker.erase(it);
    this->dataPtr->anyDirty.store(true, std::memory_order_release);
  }
  if (auto rs = std::dynamic_pointer_cast<RemoteSensor>(
          this->SensorById(static_cast<unsigned int>(_sensorId))))
  {
    rs->SetAssignedWorkerIndex(
        remote::SensorBufferPoolCache::kDefaultWorkerIndex);
  }
}

//////////////////////////////////////////////////
void RemoteScene::FlushSceneDeltas()
{
  // Lock-free fast-exit for no-op flushes (e.g. ExecuteSensorBatch immediately
  // after PreRender, or static frames): avoids mutexes and vector allocations.
  if (!this->dataPtr->anyDirty.load(std::memory_order_acquire))
    return;

  auto *eng = RemoteRenderEngine::Instance();
  const auto workers = eng->SensorWorkers();
  const bool multiWorker = !workers.empty() && !this->IsOverlayClient();
  const size_t workerCount = multiWorker ? workers.size() : 0u;

  remote::SceneDeltaBatch batch;
  std::vector<remote::TransformUpdate> sharedTransforms;
  std::vector<remote::TransformUpdate> primaryOnlyTransforms;
  std::vector<std::vector<remote::TransformUpdate>> perWorkerTransforms(
      workerCount);
  std::vector<remote::SensorUpsert> primaryOnlySensors;
  std::vector<std::vector<remote::SensorUpsert>> perWorkerSensors(workerCount);
  std::vector<uint64_t> primaryOnlyDestroySensors;
  std::vector<std::vector<uint64_t>> perWorkerDestroySensors(workerCount);
  bool hasPendingWorkerDestroys = false;

  const uint64_t rootId = this->dataPtr->rootVisual
      ? static_cast<uint64_t>(this->dataPtr->rootVisual->Id()) : 0ull;

  {
    std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);

    batch.client_id = eng->ClientId();
    batch.namespace_prefix = eng->NamespacePrefix();
    batch.world_epoch = eng->WorldEpoch();
    batch.sim_time =
        std::chrono::duration<double>(this->Time()).count();

    if (this->dataPtr->sceneConfigDirty)
    {
      // Overlay clients must never overwrite the authoritative world's
      // background color, ambient light, or sky settings.
      if (!this->IsOverlayClient())
      {
        batch.has_scene_config = true;
        batch.scene_config.has_ambient = true;
        batch.scene_config.ambient[0] = this->dataPtr->ambientLight.R();
        batch.scene_config.ambient[1] = this->dataPtr->ambientLight.G();
        batch.scene_config.ambient[2] = this->dataPtr->ambientLight.B();
        batch.scene_config.ambient[3] = this->dataPtr->ambientLight.A();
        batch.scene_config.has_background = true;
        const auto bg = this->BackgroundColor();
        batch.scene_config.background[0] = bg.R();
        batch.scene_config.background[1] = bg.G();
        batch.scene_config.background[2] = bg.B();
        batch.scene_config.background[3] = bg.A();
        batch.scene_config.has_sky = true;
        batch.scene_config.sky_enabled = this->dataPtr->skyEnabled ? 1u : 0u;
        batch.scene_config.properties = this->dataPtr->sceneExtProps;
      }
      this->dataPtr->sceneConfigDirty = false;
    }

    // 1. Materials first so referencing visuals/dynamic geoms resolve cleanly
    if (!this->dataPtr->dirtyMaterials.empty())
    {
      for (uint64_t matId : this->dataPtr->dirtyMaterials)
      {
        auto it = this->dataPtr->materialsById.find(matId);
        if (it != this->dataPtr->materialsById.end())
        {
          if (auto mat = it->second.lock())
            batch.materials.push_back(mat->ToWire());
        }
      }
      this->dataPtr->dirtyMaterials.clear();
    }

    // 2. Created/updated visuals & nodes, ordered parents before children
    if (!this->dataPtr->dirtyCreates.empty())
    {
      std::vector<std::pair<int, RemoteVisualPtr>> ordered;
      ordered.reserve(this->dataPtr->dirtyCreates.size());
      for (uint64_t nid : this->dataPtr->dirtyCreates)
      {
        if (nid == rootId)
          continue;
        auto vis = std::dynamic_pointer_cast<RemoteVisual>(
            this->VisualById(static_cast<unsigned int>(nid)));
        if (!vis || vis->IsMirrored())
          continue;
        int depth = 0;
        NodePtr cur = vis->Parent();
        while (cur && depth < 64)
        {
          ++depth;
          cur = cur->Parent();
        }
        ordered.emplace_back(depth, vis);
      }
      std::sort(ordered.begin(), ordered.end(),
          [](const auto &_a, const auto &_b)
          {
            if (_a.first != _b.first)
              return _a.first < _b.first;
            return _a.second->Id() < _b.second->Id();
          });
      for (const auto &entry : ordered)
      {
        remote::NodeUpsert nu = entry.second->ToNodeUpsert();
        if (nu.parent_id == rootId)
          nu.parent_id = 0;
        batch.nodes.push_back(std::move(nu));
        this->dataPtr->syncedNodes.insert(
            static_cast<uint64_t>(entry.second->Id()));
      }
    }

    // 3. Transform updates (skip nodes already emitted in batch.nodes).
    // Sort descending because BaseScene::CreateObjectId() allocates IDs
    // downwards from MAX_UI16, so descending order matches creation order.
    std::vector<uint64_t> transformIds(
        this->dataPtr->dirtyTransforms.begin(),
        this->dataPtr->dirtyTransforms.end());
    if (multiWorker)
      std::sort(transformIds.begin(), transformIds.end(), std::greater<uint64_t>());
    for (uint64_t nid : transformIds)
    {
      if (nid == rootId || this->dataPtr->dirtyCreates.count(nid) > 0)
        continue;
      auto node = std::dynamic_pointer_cast<RemoteNode>(
          this->NodeById(static_cast<unsigned int>(nid)));
      if (!node || node->IsMirrored())
        continue;
      remote::TransformUpdate tu;
      tu.node_id = nid;
      math::Pose3d wirePose;
      math::Vector3d wireScale;
      node->ComputeWireTransform(rootId, tu.parent_id, wirePose, wireScale);
      tu.reparent = (this->dataPtr->dirtyReparents.count(nid) > 0);
      tu.local_pose.px = wirePose.Pos().X();
      tu.local_pose.py = wirePose.Pos().Y();
      tu.local_pose.pz = wirePose.Pos().Z();
      tu.local_pose.qx = wirePose.Rot().X();
      tu.local_pose.qy = wirePose.Rot().Y();
      tu.local_pose.qz = wirePose.Rot().Z();
      tu.local_pose.qw = wirePose.Rot().W();
      tu.local_scale = {wireScale.X(), wireScale.Y(), wireScale.Z()};

      if (multiWorker)
      {
        if (auto rs = std::dynamic_pointer_cast<RemoteSensor>(node))
        {
          if (rs->IsRemoteViewportCamera())
          {
            primaryOnlyTransforms.push_back(tu);
          }
          else
          {
            const size_t w = this->AssignSensorWorkerLocked(
                nid, rs->Name(), workerCount);
            rs->SetAssignedWorkerIndex(static_cast<uint32_t>(w));
            perWorkerTransforms[w].push_back(tu);
          }
        }
        else
        {
          sharedTransforms.push_back(tu);
        }
      }
      batch.transforms.push_back(std::move(tu));
    }
    this->dataPtr->dirtyCreates.clear();
    this->dataPtr->dirtyTransforms.clear();
    this->dataPtr->dirtyReparents.clear();

    // 4. Lights
    for (uint64_t lid : this->dataPtr->dirtyLights)
    {
      auto light = std::dynamic_pointer_cast<RemoteLight>(
          this->LightById(static_cast<unsigned int>(lid)));
      if (!light || light->IsMirrored())
        continue;
      remote::LightUpsert lu = light->ToWire();
      if (lu.parent_id == rootId)
        lu.parent_id = 0;
      batch.lights.push_back(std::move(lu));
    }
    this->dataPtr->dirtyLights.clear();

    // 5. Sensors (sorted descending by sensor_id to match creation order for
    // deterministic round-robin assignment; BaseScene::CreateObjectId() counts
    // down from MAX_UI16).
    if (!this->dataPtr->dirtySensors.empty())
    {
      std::vector<uint64_t> sortedSensors(
          this->dataPtr->dirtySensors.begin(),
          this->dataPtr->dirtySensors.end());
      std::sort(sortedSensors.begin(), sortedSensors.end(), std::greater<uint64_t>());
      for (uint64_t sid : sortedSensors)
      {
        auto sensor = std::dynamic_pointer_cast<RemoteSensor>(
            this->SensorById(static_cast<unsigned int>(sid)));
        if (!sensor || sensor->IsMirrored())
          continue;
        remote::SensorUpsert su = sensor->ToSensorUpsert();
        if (su.parent_id == rootId)
          su.parent_id = 0;
        if (multiWorker)
        {
          if (sensor->IsRemoteViewportCamera())
          {
            primaryOnlySensors.push_back(su);
          }
          else
          {
            const size_t w = this->AssignSensorWorkerLocked(
                sid, sensor->Name(), workerCount);
            sensor->SetAssignedWorkerIndex(static_cast<uint32_t>(w));
            perWorkerSensors[w].push_back(su);
          }
        }
        batch.sensors.push_back(std::move(su));
      }
      this->dataPtr->dirtySensors.clear();
    }

    // 6. Dynamic geometries
    for (uint64_t gid : this->dataPtr->dirtyDynamicGeoms)
    {
      auto it = this->dataPtr->dynamicGeoms.find(gid);
      if (it == this->dataPtr->dynamicGeoms.end())
        continue;
      if (auto dg = it->second.lock())
        batch.dynamic_geoms.push_back(dg->ToWire());
    }
    this->dataPtr->dirtyDynamicGeoms.clear();

    // 7. Visual flag updates
    batch.visual_flags.swap(this->dataPtr->dirtyVisualFlags);

    // 8. Destroys
    batch.destroy_nodes.assign(
        this->dataPtr->dirtyDestroyNodes.begin(),
        this->dataPtr->dirtyDestroyNodes.end());
    batch.destroy_lights.assign(
        this->dataPtr->dirtyDestroyLights.begin(),
        this->dataPtr->dirtyDestroyLights.end());
    if (multiWorker)
    {
      for (uint64_t sid : this->dataPtr->dirtyDestroySensors)
      {
        batch.destroy_sensors.push_back(sid);
        auto it = this->dataPtr->sensorIdToWorker.find(sid);
        if (it != this->dataPtr->sensorIdToWorker.end() &&
            it->second < workerCount)
        {
          perWorkerDestroySensors[it->second].push_back(sid);
          this->dataPtr->sensorIdToWorker.erase(it);
        }
        else
        {
          primaryOnlyDestroySensors.push_back(sid);
        }
      }
      for (auto &[wIdx, sids] : this->dataPtr->pendingWorkerSensorDestroys)
      {
        if (wIdx < workerCount && !sids.empty())
        {
          perWorkerDestroySensors[wIdx].insert(
              perWorkerDestroySensors[wIdx].end(), sids.begin(), sids.end());
          hasPendingWorkerDestroys = true;
        }
      }
      this->dataPtr->pendingWorkerSensorDestroys.clear();
    }
    else
    {
      batch.destroy_sensors.assign(
          this->dataPtr->dirtyDestroySensors.begin(),
          this->dataPtr->dirtyDestroySensors.end());
    }
    batch.destroy_materials.assign(
        this->dataPtr->dirtyDestroyMaterials.begin(),
        this->dataPtr->dirtyDestroyMaterials.end());
    batch.destroy_dynamic_geoms.assign(
        this->dataPtr->dirtyDestroyDynamicGeoms.begin(),
        this->dataPtr->dirtyDestroyDynamicGeoms.end());

    this->dataPtr->dirtyDestroyNodes.clear();
    this->dataPtr->dirtyDestroyLights.clear();
    this->dataPtr->dirtyDestroySensors.clear();
    this->dataPtr->dirtyDestroyMaterials.clear();
    this->dataPtr->dirtyDestroyDynamicGeoms.clear();
    this->dataPtr->anyDirty.store(false, std::memory_order_release);

    if (batch.Empty() && !hasPendingWorkerDestroys)
      return;

    batch.seq = this->dataPtr->deltaSeq.fetch_add(1, std::memory_order_relaxed) + 1;
    this->dataPtr->lastFlushedBatch = batch;
    this->dataPtr->flushCount.fetch_add(1, std::memory_order_relaxed);
  }

  const std::string deltaTopic =
      remote::topics::SceneDeltaPub(eng->SessionName());

  auto ensurePrimaryPub =
      [this, eng, &deltaTopic]()
          -> std::shared_ptr<remote::RemoteTransport::Publisher>
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->pubMtx);
    if (!this->dataPtr->deltaPub)
    {
      if (auto transport = eng->Transport())
      {
        if (transport->IsOpen())
        {
          this->dataPtr->deltaPub =
              transport->DeclarePublisher(deltaTopic, true);
        }
      }
    }
    return this->dataPtr->deltaPub;
  };

  // Single-worker fast path (100% unchanged behavior)
  if (!multiWorker)
  {
    if (auto pub = ensurePrimaryPub())
    {
      const auto encoded = remote::Encode(batch);
      pub->Publish(encoded);
    }
    return;
  }

  // Multi-worker fanout: broadcast shared world/* deltas to primary + every
  // sensor worker, while scoping each sensor's SensorUpsert / sensor transform /
  // destroy_sensors strictly to its assigned worker (and viewport cameras to
  // primary only).
  int primaryWorkerIdx = -1;
  for (size_t w = 0; w < workerCount; ++w)
  {
    if (workers[w] && workers[w]->is_primary)
    {
      primaryWorkerIdx = static_cast<int>(w);
      break;
    }
  }

  batch.transforms = std::move(sharedTransforms);
  batch.sensors.clear();
  batch.destroy_sensors.clear();
  const size_t baseTransformCount = batch.transforms.size();

  const bool hasSharedWorld =
      batch.has_scene_config || !batch.materials.empty() ||
      !batch.nodes.empty() || baseTransformCount > 0u ||
      !batch.lights.empty() || !batch.dynamic_geoms.empty() ||
      !batch.visual_flags.empty() || !batch.destroy_nodes.empty() ||
      !batch.destroy_lights.empty() || !batch.destroy_materials.empty() ||
      !batch.destroy_dynamic_geoms.empty();

  // Cached encoded bytes for the common world-only fast path (0 sensors).
  std::vector<uint8_t> sharedWorldEncoded;
  bool hasSharedEncoded = false;
  uint64_t sharedEncodedCid = 0;
  uint64_t sharedEncodedEpoch = 0;
  uint64_t sharedEncodedSeq = 0;
  std::string sharedEncodedNs;

  auto publishToDest =
      [&](const std::shared_ptr<remote::RemoteTransport::Publisher> &_pub,
          uint64_t _cid,
          uint64_t _epoch,
          const std::string &_ns,
          uint64_t _seq,
          const std::vector<remote::TransformUpdate> &_extraTransforms,
          std::vector<remote::SensorUpsert> &_destSensors,
          std::vector<uint64_t> &_destDestroySensors)
  {
    if (!_pub)
      return;
    const bool hasDestExtras = !_extraTransforms.empty() ||
        !_destSensors.empty() || !_destDestroySensors.empty();
    if (!hasSharedWorld && !hasDestExtras)
      return;

    if (!hasDestExtras)
    {
      if (hasSharedEncoded &&
          _cid == sharedEncodedCid &&
          _epoch == sharedEncodedEpoch &&
          _seq == sharedEncodedSeq &&
          _ns == sharedEncodedNs)
      {
        _pub->Publish(sharedWorldEncoded);
        return;
      }
      batch.client_id = _cid;
      batch.world_epoch = _epoch;
      batch.namespace_prefix = _ns;
      batch.seq = _seq;
      if (!hasSharedEncoded)
      {
        sharedWorldEncoded = remote::Encode(batch);
        hasSharedEncoded = true;
        sharedEncodedCid = _cid;
        sharedEncodedEpoch = _epoch;
        sharedEncodedSeq = _seq;
        sharedEncodedNs = _ns;
        _pub->Publish(sharedWorldEncoded);
      }
      else
      {
        const auto encoded = remote::Encode(batch);
        _pub->Publish(encoded);
      }
      return;
    }

    batch.client_id = _cid;
    batch.world_epoch = _epoch;
    batch.namespace_prefix = _ns;
    batch.seq = _seq;
    if (!_extraTransforms.empty())
    {
      batch.transforms.insert(
          batch.transforms.end(),
          _extraTransforms.begin(), _extraTransforms.end());
    }
    batch.sensors.swap(_destSensors);
    batch.destroy_sensors.swap(_destDestroySensors);

    const auto encoded = remote::Encode(batch);
    _pub->Publish(encoded);

    batch.sensors.swap(_destSensors);
    batch.destroy_sensors.swap(_destDestroySensors);
    batch.transforms.resize(baseTransformCount);
  };

  auto nextPrimarySeq = [this]() -> uint64_t
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->pubMtx);
    return ++this->dataPtr->primaryDeltaSeq;
  };

  auto ensureWorkerPubAndSeq =
      [this, &deltaTopic](
          const std::shared_ptr<remote::SensorWorkerConnection> &_w,
          bool _willPublish,
          uint64_t &_outSeq)
          -> std::shared_ptr<remote::RemoteTransport::Publisher>
  {
    if (!_w || !_w->transport || !_w->transport->IsOpen() || !_willPublish)
      return nullptr;
    std::lock_guard<std::mutex> lk(this->dataPtr->pubMtx);
    auto &pub = this->dataPtr->workerDeltaPubs[_w->endpoint];
    if (!pub)
      pub = _w->transport->DeclarePublisher(deltaTopic, true);
    if (!pub)
      return nullptr;
    _outSeq = ++this->dataPtr->destDeltaSeq[_w->endpoint];
    return pub;
  };

  // 1. Primary endpoint (GUI renderer in hybrid mode, or worker[primaryWorkerIdx]
  //    in headless mode where primary is part of sensor_endpoints).
  {
    std::vector<remote::TransformUpdate> pTransforms =
        std::move(primaryOnlyTransforms);
    std::vector<remote::SensorUpsert> pSensors = std::move(primaryOnlySensors);
    std::vector<uint64_t> pDestroys = std::move(primaryOnlyDestroySensors);

    if (primaryWorkerIdx >= 0)
    {
      const size_t pw = static_cast<size_t>(primaryWorkerIdx);
      pTransforms.insert(
          pTransforms.end(),
          perWorkerTransforms[pw].begin(), perWorkerTransforms[pw].end());
      pSensors.insert(
          pSensors.end(),
          std::make_move_iterator(perWorkerSensors[pw].begin()),
          std::make_move_iterator(perWorkerSensors[pw].end()));
      pDestroys.insert(
          pDestroys.end(),
          perWorkerDestroySensors[pw].begin(),
          perWorkerDestroySensors[pw].end());
    }

    const bool willPubPrimary = hasSharedWorld || !pTransforms.empty() ||
        !pSensors.empty() || !pDestroys.empty();
    if (willPubPrimary)
    {
      if (auto pub = ensurePrimaryPub())
      {
        publishToDest(
            pub,
            eng->ClientId(),
            eng->WorldEpoch(),
            eng->NamespacePrefix(),
            nextPrimarySeq(),
            pTransforms,
            pSensors,
            pDestroys);
      }
    }
  }

  // 2. Non-primary sensor workers
  for (size_t w = 0; w < workerCount; ++w)
  {
    if (static_cast<int>(w) == primaryWorkerIdx)
      continue;
    const auto &worker = workers[w];
    if (!worker)
      continue;
    const bool willPubWorker = hasSharedWorld ||
        !perWorkerTransforms[w].empty() ||
        !perWorkerSensors[w].empty() ||
        !perWorkerDestroySensors[w].empty();
    if (!willPubWorker)
      continue;

    uint64_t wSeq = 0;
    auto pub = ensureWorkerPubAndSeq(worker, true, wSeq);
    if (!pub)
      continue;
    publishToDest(
        pub,
        worker->client_id.load(std::memory_order_acquire),
        worker->world_epoch.load(std::memory_order_acquire),
        "world",
        wSeq,
        perWorkerTransforms[w],
        perWorkerSensors[w],
        perWorkerDestroySensors[w]);
  }
}

//////////////////////////////////////////////////
remote::SceneDeltaBatch RemoteScene::LastFlushedBatch() const
{
  std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
  return this->dataPtr->lastFlushedBatch;
}

uint64_t RemoteScene::FlushCount() const
{
  return this->dataPtr->flushCount.load(std::memory_order_acquire);
}

//////////////////////////////////////////////////
// RemoteSceneInterface implementation
//////////////////////////////////////////////////
std::string RemoteScene::Role() const
{
  return RemoteRenderEngine::Instance()->RoleString();
}

bool RemoteScene::IsOverlayClient() const
{
  return RemoteRenderEngine::Instance()->Role() ==
      remote::ClientRole::OverlayClient;
}

bool RemoteScene::AuthoritativePresent() const
{
  return RemoteRenderEngine::Instance()->AuthoritativePresent();
}

bool RemoteScene::IsRemoteConnected() const
{
  return RemoteRenderEngine::Instance()->IsConnected();
}

uint64_t RemoteScene::RemoteClientId() const
{
  return RemoteRenderEngine::Instance()->ClientId();
}

uint64_t RemoteScene::RemoteWorldEpoch() const
{
  return RemoteRenderEngine::Instance()->WorldEpoch();
}

std::string RemoteScene::NamespacePrefix() const
{
  return RemoteRenderEngine::Instance()->NamespacePrefix();
}

//////////////////////////////////////////////////
bool RemoteScene::GetRendererSettings(remote::RendererSettings &_out)
{
  remote::RendererSettingsRequest req;
  req.op = static_cast<uint8_t>(remote::RendererSettingsOp::Get);
  return this->SetRendererSettings(req, _out);
}

//////////////////////////////////////////////////
bool RemoteScene::SetRendererSettings(
    const remote::RendererSettingsRequest &_req,
    remote::RendererSettings &_out)
{
  auto *eng = RemoteRenderEngine::Instance();
  eng->EnsureConnected(500);
  auto transport = eng->Transport();
  if (!transport || !transport->IsOpen())
    return false;

  remote::RendererSettingsReply rep;
  if (!transport->CallRendererSettings(eng->SessionName(), _req, rep, 5000))
    return false;

  if (rep.ok || !rep.current.backend_name.empty())
    _out = std::move(rep.current);

  if (!rep.ok)
  {
    if (!rep.error.empty())
    {
      gzwarn << "[gz-rendering-remote] RendererSettings rejected: "
             << rep.error << std::endl;
    }
    return false;
  }
  return true;
}

//////////////////////////////////////////////////
bool RemoteScene::GetViewportStats(remote::RemoteViewportStats &_out) const
{
  _out = remote::RemoteViewportStats{};
  _out.role = this->Role();
  _out.transport = "shm";

  const uint32_t localVis = this->VisualCount();
  const uint32_t localLights = this->LightCount();
  const uint32_t localSensors = this->SensorCount();
  const uint32_t mirrorVis =
      this->dataPtr->mirroredVisualCount.load(std::memory_order_acquire);
  const uint32_t mirrorLights =
      this->dataPtr->mirroredLightCount.load(std::memory_order_acquire);
  const uint32_t mirrorSensors =
      this->dataPtr->mirroredSensorCount.load(std::memory_order_acquire);

  _out.visual_count = std::max(localVis, mirrorVis);
  _out.light_count = std::max(localLights, mirrorLights);
  _out.sensor_count = std::max(localSensors, mirrorSensors);

  RemoteCameraPtr activeCam;
  RemoteCameraPtr fallbackCam;
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->cameraMapMtx);
    for (const auto &[cid, wcam] : this->dataPtr->camerasById)
    {
      (void)cid;
      if (auto cam = wcam.lock())
      {
        if (cam->IsViewportEnabled())
        {
          activeCam = cam;
          break;
        }
        if (!fallbackCam)
          fallbackCam = cam;
      }
    }
  }

  RemoteCameraPtr cam = activeCam ? activeCam : fallbackCam;
  bool hasViewport = false;
  if (cam)
    hasViewport = cam->ReadViewportStats(_out);

  return hasViewport || this->IsRemoteConnected();
}

//////////////////////////////////////////////////
bool RemoteScene::SyncSceneMeta(std::vector<remote::RemoteEntityMeta> &_outMeta)
{
  _outMeta.clear();
  auto *eng = RemoteRenderEngine::Instance();
  eng->EnsureConnected(500);
  auto transport = eng->Transport();
  if (!transport || !transport->IsOpen())
    return false;

  remote::SceneMetaRequest req;
  req.client_id = eng->ClientId();
  req.known_epoch = eng->WorldEpoch();
  req.since_seq = 0;

  remote::SceneMetaReply rep;
  if (!transport->CallSceneMeta(eng->SessionName(), req, rep, 3000))
    return false;

  auto isValidAabb = [](const math::Vector3d &_mn, const math::Vector3d &_mx)
  {
    if (!_mn.IsFinite() || !_mx.IsFinite())
      return false;
    if (_mn.X() > _mx.X() || _mn.Y() > _mx.Y() || _mn.Z() > _mx.Z())
      return false;
    return !(_mn == math::Vector3d::Zero && _mx == math::Vector3d::Zero);
  };

  struct MirroredSyncItem
  {
    RemoteVisualPtr vis;
    uint64_t remoteVisualId = 0;
    uint64_t remoteParentId = 0;
    math::Pose3d worldPose;
    bool hasValidWorldAabb = false;
    math::AxisAlignedBox worldAabb;
    bool hasValidLocalAabb = false;
    math::AxisAlignedBox localAabb;
  };

  _outMeta.reserve(rep.entries.size());
  std::vector<MirroredSyncItem> syncItems;
  syncItems.reserve(rep.entries.size());
  std::unordered_map<uint64_t, math::Pose3d> worldPoseByRemoteId;
  worldPoseByRemoteId.reserve(rep.entries.size());

  uint32_t metaVisuals = 0;
  uint32_t metaLights = 0;
  uint32_t metaSensors = 0;

  // Pass 1: Build output metadata and ensure every mirrored visual exists.
  for (const auto &e : rep.entries)
  {
    if (e.is_visual)
      ++metaVisuals;
    else if (e.is_light)
      ++metaLights;
    else
      ++metaSensors;

    remote::RemoteEntityMeta meta;
    meta.entity_id = e.entity_id;
    meta.visual_id = e.visual_id;
    meta.parent_id = e.parent_id;
    meta.name = e.name;
    meta.world_pose = math::Pose3d(
        e.world_pose.px, e.world_pose.py, e.world_pose.pz,
        e.world_pose.qw, e.world_pose.qx, e.world_pose.qy, e.world_pose.qz);
    meta.aabb_min.Set(e.aabb_min.x, e.aabb_min.y, e.aabb_min.z);
    meta.aabb_max.Set(e.aabb_max.x, e.aabb_max.y, e.aabb_max.z);
    meta.aabb = math::AxisAlignedBox(meta.aabb_min, meta.aabb_max);
    meta.is_visual = e.is_visual;
    meta.is_light = e.is_light;
    meta.local_aabb_min.Set(
        e.local_aabb_min.x, e.local_aabb_min.y, e.local_aabb_min.z);
    meta.local_aabb_max.Set(
        e.local_aabb_max.x, e.local_aabb_max.y, e.local_aabb_max.z);
    const bool validWorldAabb = isValidAabb(meta.aabb_min, meta.aabb_max);
    const bool validLocalAabb =
        e.has_local_aabb && isValidAabb(meta.local_aabb_min, meta.local_aabb_max);
    meta.has_local_aabb = validLocalAabb;
    if (validLocalAabb)
    {
      meta.local_aabb = math::AxisAlignedBox(
          meta.local_aabb_min, meta.local_aabb_max);
    }
    _outMeta.push_back(meta);

    if (!e.is_visual)
      continue;

    worldPoseByRemoteId[e.visual_id] = meta.world_pose;

    // Create or update lightweight local mirror visual (zero mesh/texture IPC)
    RemoteVisualPtr vis;
    {
      std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
      auto it = this->dataPtr->mirroredByRemoteVisualId.find(e.visual_id);
      if (it != this->dataPtr->mirroredByRemoteVisualId.end())
        vis = it->second;
    }

    if (!vis)
    {
      vis = RemoteVisualPtr(new RemoteVisual());
      vis->SetMirrored(true);
      vis->SetRemoteVisualId(e.visual_id);
      vis->SetRemoteEntityId(e.entity_id);
      const unsigned int localId = this->CreateObjectId();
      std::string localName =
          e.name.empty() ? ("mirror_" + std::to_string(e.visual_id)) : e.name;
      if (this->HasVisualName(localName))
      {
        const std::string base = localName + "_" + std::to_string(e.visual_id);
        localName = base;
        unsigned int suffix = 1u;
        while (this->HasVisualName(localName))
          localName = base + "_" + std::to_string(suffix++);
      }
      this->InitObject(vis, localId, localName);
      if (e.entity_id != 0)
        vis->SetUserData("gazebo-entity", e.entity_id);
      this->RegisterVisual(vis);

      std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
      this->dataPtr->mirroredByRemoteVisualId[e.visual_id] = vis;
      if (e.entity_id != 0)
        this->dataPtr->mirroredByEntityId[e.entity_id] = vis;
    }
    else if (e.entity_id != 0 && vis->RemoteEntityId() != e.entity_id)
    {
      vis->SetRemoteEntityId(e.entity_id);
      vis->SetUserData("gazebo-entity", e.entity_id);
      std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
      this->dataPtr->mirroredByEntityId[e.entity_id] = vis;
    }

    MirroredSyncItem item;
    item.vis = vis;
    item.remoteVisualId = e.visual_id;
    item.remoteParentId = e.parent_id;
    item.worldPose = meta.world_pose;
    item.hasValidWorldAabb = validWorldAabb;
    item.worldAabb = meta.aabb;
    item.hasValidLocalAabb = validLocalAabb;
    item.localAabb = meta.local_aabb;
    syncItems.push_back(std::move(item));
  }

  // Snapshot mirror map so Pass 2 can wire hierarchy without holding dirtyMtx
  // across AddChild() / MarkNonMirroredDescendantsDirty().
  std::unordered_map<uint64_t, RemoteVisualPtr> mirrorLookup;
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
    mirrorLookup = this->dataPtr->mirroredByRemoteVisualId;
  }

  // Pass 2: Reconstruct model -> link -> visual parent-child hierarchy, compute
  // exact relative local poses, and apply separate world & local AABBs.
  for (const auto &item : syncItems)
  {
    RemoteVisualPtr desiredParent = this->dataPtr->rootVisual;
    bool hasMirroredParent = false;
    if (item.remoteParentId != 0 && item.remoteParentId != item.remoteVisualId)
    {
      auto pit = mirrorLookup.find(item.remoteParentId);
      if (pit != mirrorLookup.end() && pit->second)
      {
        // Guard against cycles in malformed metadata
        bool createsCycle = false;
        NodePtr anc = pit->second;
        for (int depth = 0; anc && depth < 64; ++depth)
        {
          if (anc == item.vis)
          {
            createsCycle = true;
            break;
          }
          anc = anc->Parent();
        }
        if (!createsCycle)
        {
          desiredParent = pit->second;
          hasMirroredParent = true;
        }
      }
    }

    if (item.vis->Parent() != desiredParent)
    {
      if (item.vis->Parent())
        item.vis->RemoveParent();
      if (desiredParent)
        desiredParent->AddChild(item.vis);
    }

    if (hasMirroredParent)
    {
      math::Pose3d parentWorld = desiredParent->WorldPose();
      auto wpIt = worldPoseByRemoteId.find(item.remoteParentId);
      if (wpIt != worldPoseByRemoteId.end())
        parentWorld = wpIt->second;
      item.vis->SetMirroredLocalPose(parentWorld.Inverse() * item.worldPose);
    }
    else
    {
      item.vis->SetMirroredLocalPose(item.worldPose);
    }

    if (item.hasValidWorldAabb)
      item.vis->SetCachedWorldBoundingBox(item.worldAabb);
    else
      item.vis->ClearCachedWorldBoundingBox();

    if (item.hasValidLocalAabb)
      item.vis->SetCachedLocalBoundingBox(item.localAabb);
    else
      item.vis->ClearCachedLocalBoundingBox();
  }

  this->dataPtr->mirroredVisualCount.store(
      metaVisuals, std::memory_order_release);
  this->dataPtr->mirroredLightCount.store(
      metaLights, std::memory_order_release);
  this->dataPtr->mirroredSensorCount.store(
      metaSensors, std::memory_order_release);
  return true;
}

//////////////////////////////////////////////////
void RemoteScene::SetRemoteVisualFlags(
    uint64_t _id,
    bool _byEntityId,
    bool _setVisibilityMask, uint32_t _visibilityMask,
    bool _setDepthCheck, bool _depthCheck,
    bool _setWireframe, bool _wireframe,
    bool _setTransparency, float _transparency,
    bool _setVisible, bool _visible)
{
  remote::VisualFlagsUpdate f;
  if (_byEntityId)
    f.entity_id = _id;
  else
    f.visual_id = _id;

  if (_setVisibilityMask)
  {
    f.mask_bits |= remote::kVisualFlagVisibilityMask;
    f.visibility_mask = _visibilityMask;
  }
  if (_setDepthCheck)
  {
    f.mask_bits |= remote::kVisualFlagDepthCheck;
    f.depth_check_enabled = _depthCheck;
  }
  if (_setWireframe)
  {
    f.mask_bits |= remote::kVisualFlagWireframe;
    f.wireframe = _wireframe;
  }
  if (_setTransparency)
  {
    f.mask_bits |= remote::kVisualFlagTransparency;
    f.transparency_override = _transparency;
  }
  if (_setVisible)
  {
    f.mask_bits |= remote::kVisualFlagVisible;
    f.visible = _visible;
  }
  if (f.mask_bits != 0)
    this->QueueVisualFlagsUpdate(f);
}

//////////////////////////////////////////////////
// Batched & Single Sensor Execution
//////////////////////////////////////////////////
void RemoteScene::BeginSensorBatch(double _simTimeSec)
{
  this->dataPtr->activeBatchSimTime = _simTimeSec;
  this->dataPtr->queuedBatchSensors.clear();
}

void RemoteScene::QueueSensorForBatch(const SensorPtr &_sensor)
{
  if (auto rs = std::dynamic_pointer_cast<RemoteSensor>(_sensor))
  {
    if (!rs->IsRemoteViewportCamera())
      this->dataPtr->queuedBatchSensors.push_back(rs);
  }
}

bool RemoteScene::FlushSensorBatch()
{
  if (this->dataPtr->queuedBatchSensors.empty())
    return true;

  std::vector<std::string> names;
  names.reserve(this->dataPtr->queuedBatchSensors.size());
  for (const auto &s : this->dataPtr->queuedBatchSensors)
    if (s) names.push_back(s->Name());
  this->dataPtr->queuedBatchSensors.clear();

  const auto dur = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(this->dataPtr->activeBatchSimTime));
  return this->ExecuteSensorBatch(dur, names);
}

bool RemoteScene::ExecuteSensorBatch(
    std::chrono::steady_clock::duration _simTime,
    const std::vector<std::string> &_sensorNames)
{
  this->SetTime(_simTime);
  this->FlushSceneDeltas();

  auto *eng = RemoteRenderEngine::Instance();
  const auto workers = eng->SensorWorkers();
  const bool multiWorker = !workers.empty() && !this->IsOverlayClient();

  std::lock_guard<std::mutex> batchLk(this->dataPtr->sensorBatchMtx);
  auto &targets = this->dataPtr->reusableTargetSensors;
  targets.clear();

  auto addTarget = [&targets](const RemoteSensorPtr &_rs)
  {
    if (!_rs || _rs->IsRemoteViewportCamera())
      return;
    const uint64_t sid = static_cast<uint64_t>(_rs->Id());
    for (const auto &kv : targets)
    {
      if (kv.first == sid)
        return;
    }
    targets.emplace_back(sid, _rs);
  };

  if (_sensorNames.empty())
  {
    if (this->dataPtr->sensors)
    {
      for (unsigned int i = 0; i < this->dataPtr->sensors->Size(); ++i)
      {
        addTarget(std::dynamic_pointer_cast<RemoteSensor>(
            this->dataPtr->sensors->GetByIndex(i)));
      }
    }
  }
  else
  {
    for (const auto &sname : _sensorNames)
    {
      addTarget(std::dynamic_pointer_cast<RemoteSensor>(
          this->SensorByName(sname)));
    }
  }

  if (targets.empty())
    return true;

  const uint64_t batchSeq =
      this->dataPtr->sensorBatchSeq.fetch_add(1, std::memory_order_relaxed) + 1;
  const double simTimeSec = std::chrono::duration<double>(_simTime).count();
  const std::string session = eng->SessionName();

  // Single-worker fast path (100% unchanged behavior)
  if (!multiWorker)
  {
    auto transport = eng->Transport();
    if (!transport || !transport->IsOpen())
      return false;

    auto &trig = this->dataPtr->reusableSensorTrig;
    trig.client_id = eng->ClientId();
    trig.world_epoch = eng->WorldEpoch();
    trig.batch_seq = batchSeq;
    trig.sim_time = simTimeSec;
    trig.items.clear();
    trig.items.reserve(targets.size());
    for (const auto &[sid, rs] : targets)
    {
      (void)sid;
      trig.items.push_back(rs->ToTriggerItem());
    }

    auto &res = this->dataPtr->reusableSensorResult;
    if (!transport->CallSensorBatch(session, trig, res, 10000))
      return false;

    for (auto &item : res.results)
    {
      for (const auto &[sid, rs] : targets)
      {
        if (sid == item.sensor_id && rs)
        {
          rs->ApplyBatchResultMutable(item);
          break;
        }
      }
    }
    return true;
  }

  // Multi-worker parallel sensor batch execution:
  // Partition due sensors by assigned worker, dispatch CallSensorBatch in
  // parallel across the persistent thread pool (direct on calling thread if
  // only 1 worker has due sensors), then apply results on calling thread.
  const size_t workerCount = workers.size();
  if (this->dataPtr->workerScratch.size() < workerCount)
    this->dataPtr->workerScratch.resize(workerCount);
  for (size_t w = 0; w < workerCount; ++w)
    this->dataPtr->workerScratch[w].targets.clear();

  {
    std::lock_guard<std::mutex> dlk(this->dataPtr->dirtyMtx);
    for (const auto &[sid, rs] : targets)
    {
      const size_t w =
          this->AssignSensorWorkerLocked(sid, rs->Name(), workerCount);
      rs->SetAssignedWorkerIndex(static_cast<uint32_t>(w));
      this->dataPtr->workerScratch[w].targets.emplace_back(sid, rs);
    }
  }

  std::vector<size_t> activeWorkers;
  activeWorkers.reserve(workerCount);
  bool anyDisconnected = false;
  for (size_t w = 0; w < workerCount; ++w)
  {
    if (!this->dataPtr->workerScratch[w].targets.empty())
    {
      activeWorkers.push_back(w);
      if (workers[w] && !workers[w]->connected.load(std::memory_order_acquire))
        anyDisconnected = true;
    }
  }
  if (activeWorkers.empty())
    return true;

  if (anyDisconnected)
    eng->EnsureSensorWorkersConnected(500);

  // Build SensorBatchTrigger for each active worker on the calling thread
  // before dispatching so ToTriggerItem()/WorldPose() never races.
  for (size_t w : activeWorkers)
  {
    auto &scratch = this->dataPtr->workerScratch[w];
    const auto &worker = workers[w];
    scratch.ok = false;
    scratch.trig.client_id = (worker && !worker->is_primary)
        ? worker->client_id.load(std::memory_order_acquire)
        : eng->ClientId();
    scratch.trig.world_epoch = (worker && !worker->is_primary)
        ? worker->world_epoch.load(std::memory_order_acquire)
        : eng->WorldEpoch();
    scratch.trig.batch_seq = batchSeq;
    scratch.trig.sim_time = simTimeSec;
    scratch.trig.items.clear();
    scratch.trig.items.reserve(scratch.targets.size());
    for (const auto &[sid, rs] : scratch.targets)
    {
      (void)sid;
      scratch.trig.items.push_back(rs->ToTriggerItem());
    }
  }

  auto runWorkerCall = [this, &workers, &session](size_t _w)
  {
    auto &scratch = this->dataPtr->workerScratch[_w];
    const auto &worker = workers[_w];
    auto transport = worker ? worker->transport : nullptr;
    if (!transport || !transport->IsOpen())
    {
      scratch.ok = false;
      return;
    }
    scratch.ok = transport->CallSensorBatch(
        session, scratch.trig, scratch.res, 10000);
  };

  if (activeWorkers.size() == 1u)
  {
    runWorkerCall(activeWorkers[0]);
  }
  else
  {
    std::vector<std::function<void()>> tasks;
    tasks.reserve(activeWorkers.size());
    for (size_t w : activeWorkers)
    {
      tasks.emplace_back([runWorkerCall, w]() { runWorkerCall(w); });
    }
    this->dataPtr->sensorDispatchPool.RunParallel(tasks);
  }

  bool allOk = true;
  for (size_t w : activeWorkers)
  {
    auto &scratch = this->dataPtr->workerScratch[w];
    if (!scratch.ok)
    {
      allOk = false;
      continue;
    }
    for (auto &item : scratch.res.results)
    {
      for (const auto &[sid, rs] : scratch.targets)
      {
        if (sid == item.sensor_id && rs)
        {
          rs->ApplyBatchResultMutable(item);
          break;
        }
      }
    }
  }
  return allOk;
}

bool RemoteScene::ExecuteSingleSensor(RemoteSensor *_sensor)
{
  if (!_sensor)
    return false;
  this->FlushSceneDeltas();

  auto *eng = RemoteRenderEngine::Instance();
  std::shared_ptr<remote::RemoteTransport> transport;
  uint64_t clientId = eng->ClientId();
  uint64_t worldEpoch = eng->WorldEpoch();

  const auto workers = eng->SensorWorkers();
  if (!workers.empty() && !this->IsOverlayClient() &&
      !_sensor->IsRemoteViewportCamera())
  {
    size_t wIdx = 0u;
    {
      std::lock_guard<std::mutex> dlk(this->dataPtr->dirtyMtx);
      wIdx = this->AssignSensorWorkerLocked(
          static_cast<uint64_t>(_sensor->Id()), _sensor->Name(),
          workers.size());
    }
    _sensor->SetAssignedWorkerIndex(static_cast<uint32_t>(wIdx));
    const auto &worker = workers[wIdx];
    if (worker)
    {
      if (!worker->connected.load(std::memory_order_acquire))
        eng->EnsureSensorWorkersConnected(500);
      transport = worker->transport;
      if (!worker->is_primary)
      {
        clientId = worker->client_id.load(std::memory_order_acquire);
        worldEpoch = worker->world_epoch.load(std::memory_order_acquire);
      }
    }
  }
  else
  {
    transport = eng->Transport();
  }

  if (!transport || !transport->IsOpen())
    return false;

  std::lock_guard<std::mutex> batchLk(this->dataPtr->sensorBatchMtx);
  auto &trig = this->dataPtr->reusableSensorTrig;
  trig.client_id = clientId;
  trig.world_epoch = worldEpoch;
  trig.batch_seq =
      this->dataPtr->sensorBatchSeq.fetch_add(1, std::memory_order_relaxed) + 1;
  trig.sim_time = std::chrono::duration<double>(this->Time()).count();
  trig.items.clear();
  trig.items.push_back(_sensor->ToTriggerItem());

  auto &res = this->dataPtr->reusableSensorResult;
  if (!transport->CallSensorBatch(eng->SessionName(), trig, res, 10000))
    return false;

  const uint64_t targetId = static_cast<uint64_t>(_sensor->Id());
  for (auto &item : res.results)
  {
    if (item.sensor_id == targetId)
    {
      _sensor->ApplyBatchResultMutable(item);
      return true;
    }
  }
  return false;
}

//////////////////////////////////////////////////
// RayPick & ViewportConfig RPCs
//////////////////////////////////////////////////
bool RemoteScene::PerformRayPick(
    const remote::RayPickRequest &_req, remote::RayPickReply &_rep)
{
  auto *eng = RemoteRenderEngine::Instance();
  auto transport = eng->Transport();
  if (!transport || !transport->IsOpen())
    return false;
  return transport->CallRayPick(eng->SessionName(), _req, _rep, 3000);
}

bool RemoteScene::ConfigureRemoteViewport(
    const remote::ViewportConfig &_cfg, remote::ViewportConfigReply &_rep)
{
  auto *eng = RemoteRenderEngine::Instance();
  eng->EnsureConnected(500);
  auto transport = eng->Transport();
  if (!transport || !transport->IsOpen())
    return false;
  return transport->CallViewportConfig(eng->SessionName(), _cfg, _rep, 3000);
}

VisualPtr RemoteScene::FindVisualByRemoteIdOrEntity(
    uint64_t _visualId, uint64_t _entityId, const std::string &_name) const
{
  if (_visualId != 0)
  {
    {
      std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
      auto it = this->dataPtr->mirroredByRemoteVisualId.find(_visualId);
      if (it != this->dataPtr->mirroredByRemoteVisualId.end())
        return it->second;
    }
    if (auto v = this->VisualById(static_cast<unsigned int>(_visualId)))
      return v;
  }
  if (_entityId != 0)
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
    auto it = this->dataPtr->mirroredByEntityId.find(_entityId);
    if (it != this->dataPtr->mirroredByEntityId.end())
      return it->second;
  }
  if (!_name.empty())
  {
    if (auto v = this->VisualByName(_name))
      return v;
  }
  return nullptr;
}

VisualPtr RemoteScene::VisualAt(
    const CameraPtr &_camera, const math::Vector2i &_mousePos)
{
  if (!_camera)
    return nullptr;
  this->FlushSceneDeltas();

  const unsigned int w = _camera->ImageWidth();
  const unsigned int h = _camera->ImageHeight();
  if (w == 0 || h == 0)
    return nullptr;

  remote::RayPickRequest req;
  req.client_id = this->RemoteClientId();
  req.camera_id = static_cast<uint64_t>(_camera->Id());
  req.u = static_cast<float>(_mousePos.X()) / static_cast<float>(w);
  req.v = static_cast<float>(_mousePos.Y()) / static_cast<float>(h);
  req.visibility_mask = _camera->VisibilityMask();
  req.use_explicit_ray = false;

  remote::RayPickReply rep;
  if (!this->PerformRayPick(req, rep) || !rep.hit)
    return nullptr;

  auto maybeRefreshMeta = [this]() -> bool
  {
    const auto now = std::chrono::steady_clock::now();
    if (this->dataPtr->lastVisualAtMetaRefresh.time_since_epoch().count() > 0 &&
        (now - this->dataPtr->lastVisualAtMetaRefresh) <
            std::chrono::milliseconds(250))
    {
      return false;
    }
    this->dataPtr->lastVisualAtMetaRefresh = now;
    std::vector<remote::RemoteEntityMeta> tmp;
    return this->SyncSceneMeta(tmp);
  };

  VisualPtr vis = this->FindVisualByRemoteIdOrEntity(
      rep.visual_id, rep.entity_id, rep.visual_name);
  if (!vis && this->IsOverlayClient() && maybeRefreshMeta())
  {
    vis = this->FindVisualByRemoteIdOrEntity(
        rep.visual_id, rep.entity_id, rep.visual_name);
  }
  if (!vis)
    return nullptr;

  auto rvis = std::dynamic_pointer_cast<RemoteVisual>(vis);
  if (rvis && rvis->IsMirrored())
  {
    // If ray-pick landed on an entity-less sub-visual (e.g. SceneManager's
    // "<name>_geom" child created for offset geometries/planes), walk up to
    // the nearest mirrored ancestor visual with "gazebo-entity" user data so
    // MouseDrag (visual->Parent() == link) and SelectEntities work cleanly.
    // Non-mirrored GUI visuals (e.g. GizmoVisual axes) are never altered.
    if (!rvis->HasUserData("gazebo-entity"))
    {
      NodePtr cur = rvis->Parent();
      while (cur && cur != this->dataPtr->rootVisual)
      {
        auto pv = std::dynamic_pointer_cast<RemoteVisual>(cur);
        if (pv && pv->IsMirrored() && pv->HasUserData("gazebo-entity"))
        {
          vis = pv;
          rvis = pv;
          break;
        }
        cur = cur->Parent();
      }
    }

    // If async mesh loading meant local_aabb wasn't ready at initial sync,
    // refresh SceneMeta once on click so LocalBoundingBox() is immediately exact.
    if (this->IsOverlayClient())
    {
      RemoteVisualPtr topVis = rvis;
      NodePtr cur = rvis;
      while (cur && cur->Parent() && cur->Parent() != this->dataPtr->rootVisual)
        cur = cur->Parent();
      if (auto tv = std::dynamic_pointer_cast<RemoteVisual>(cur))
        topVis = tv;

      if (!rvis->HasCachedLocalBoundingBox() ||
          (topVis && !topVis->HasCachedLocalBoundingBox()))
      {
        maybeRefreshMeta();
      }
    }
  }

  return vis;
}

//////////////////////////////////////////////////
// Stores & Factory Methods
//////////////////////////////////////////////////
LightStorePtr RemoteScene::Lights() const { return this->dataPtr->lights; }
SensorStorePtr RemoteScene::Sensors() const { return this->dataPtr->sensors; }
VisualStorePtr RemoteScene::Visuals() const { return this->dataPtr->visuals; }
MaterialMapPtr RemoteScene::Materials() const { return this->dataPtr->materials; }

bool RemoteScene::InitObject(
    RemoteObjectPtr _object, unsigned int _id, const std::string &_name)
{
  _object->id = _id;
  _object->name = _name;
  _object->scene = this->SharedThis();
  _object->Load();
  _object->Init();
  return true;
}

VisualPtr RemoteScene::CreateVisualImpl(
    unsigned int _id, const std::string &_name)
{
  auto vis = RemoteVisualPtr(new RemoteVisual());
  this->InitObject(vis, _id, _name);
  this->MarkNodeCreated(static_cast<uint64_t>(_id));
  return vis;
}

ArrowVisualPtr RemoteScene::CreateArrowVisualImpl(
    unsigned int _id, const std::string &_name)
{
  auto vis = RemoteArrowVisualPtr(new RemoteArrowVisual());
  this->InitObject(vis, _id, _name);
  this->MarkNodeCreated(static_cast<uint64_t>(_id));
  return vis;
}

AxisVisualPtr RemoteScene::CreateAxisVisualImpl(
    unsigned int _id, const std::string &_name)
{
  auto vis = RemoteAxisVisualPtr(new RemoteAxisVisual());
  this->InitObject(vis, _id, _name);
  this->MarkNodeCreated(static_cast<uint64_t>(_id));
  return vis;
}

GizmoVisualPtr RemoteScene::CreateGizmoVisualImpl(
    unsigned int _id, const std::string &_name)
{
  auto vis = RemoteGizmoVisualPtr(new RemoteGizmoVisual());
  this->InitObject(vis, _id, _name);
  this->MarkNodeCreated(static_cast<uint64_t>(_id));
  return vis;
}

COMVisualPtr RemoteScene::CreateCOMVisualImpl(
    unsigned int _id, const std::string &_name)
{
  auto vis = RemoteCOMVisualPtr(new RemoteCOMVisual());
  this->InitObject(vis, _id, _name);
  this->MarkNodeCreated(static_cast<uint64_t>(_id));
  return vis;
}

InertiaVisualPtr RemoteScene::CreateInertiaVisualImpl(
    unsigned int _id, const std::string &_name)
{
  auto vis = RemoteInertiaVisualPtr(new RemoteInertiaVisual());
  this->InitObject(vis, _id, _name);
  this->MarkNodeCreated(static_cast<uint64_t>(_id));
  return vis;
}

JointVisualPtr RemoteScene::CreateJointVisualImpl(
    unsigned int _id, const std::string &_name)
{
  auto vis = RemoteJointVisualPtr(new RemoteJointVisual());
  this->InitObject(vis, _id, _name);
  this->MarkNodeCreated(static_cast<uint64_t>(_id));
  return vis;
}

LightVisualPtr RemoteScene::CreateLightVisualImpl(
    unsigned int _id, const std::string &_name)
{
  auto vis = RemoteLightVisualPtr(new RemoteLightVisual());
  this->InitObject(vis, _id, _name);
  this->MarkNodeCreated(static_cast<uint64_t>(_id));
  return vis;
}

LidarVisualPtr RemoteScene::CreateLidarVisualImpl(
    unsigned int _id, const std::string &_name)
{
  auto vis = RemoteLidarVisualPtr(new RemoteLidarVisual());
  this->InitObject(vis, _id, _name);
  this->MarkNodeCreated(static_cast<uint64_t>(_id));
  return vis;
}

FrustumVisualPtr RemoteScene::CreateFrustumVisualImpl(
    unsigned int _id, const std::string &_name)
{
  auto vis = RemoteFrustumVisualPtr(new RemoteFrustumVisual());
  this->InitObject(vis, _id, _name);
  this->MarkNodeCreated(static_cast<uint64_t>(_id));
  return vis;
}

DirectionalLightPtr RemoteScene::CreateDirectionalLightImpl(
    unsigned int _id, const std::string &_name)
{
  auto l = RemoteDirectionalLightPtr(new RemoteDirectionalLight());
  this->InitObject(l, _id, _name);
  return l;
}

PointLightPtr RemoteScene::CreatePointLightImpl(
    unsigned int _id, const std::string &_name)
{
  auto l = RemotePointLightPtr(new RemotePointLight());
  this->InitObject(l, _id, _name);
  return l;
}

SpotLightPtr RemoteScene::CreateSpotLightImpl(
    unsigned int _id, const std::string &_name)
{
  auto l = RemoteSpotLightPtr(new RemoteSpotLight());
  this->InitObject(l, _id, _name);
  return l;
}

CameraPtr RemoteScene::CreateCameraImpl(
    unsigned int _id, const std::string &_name)
{
  auto cam = RemoteCameraPtr(new RemoteCamera());
  this->InitObject(cam, _id, _name);
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->cameraMapMtx);
    this->dataPtr->camerasById[static_cast<uint64_t>(_id)] = cam;
  }
  return cam;
}

DepthCameraPtr RemoteScene::CreateDepthCameraImpl(
    unsigned int _id, const std::string &_name)
{
  auto cam = RemoteDepthCameraPtr(new RemoteDepthCamera());
  this->InitObject(cam, _id, _name);
  return cam;
}

ThermalCameraPtr RemoteScene::CreateThermalCameraImpl(
    unsigned int _id, const std::string &_name)
{
  auto cam = RemoteThermalCameraPtr(new RemoteThermalCamera());
  this->InitObject(cam, _id, _name);
  return cam;
}

WideAngleCameraPtr RemoteScene::CreateWideAngleCameraImpl(
    unsigned int _id, const std::string &_name)
{
  auto cam = RemoteWideAngleCameraPtr(new RemoteWideAngleCamera());
  this->InitObject(cam, _id, _name);
  return cam;
}

BoundingBoxCameraPtr RemoteScene::CreateBoundingBoxCameraImpl(
    unsigned int _id, const std::string &_name)
{
  auto cam = RemoteBoundingBoxCameraPtr(new RemoteBoundingBoxCamera());
  this->InitObject(cam, _id, _name);
  return cam;
}

SegmentationCameraPtr RemoteScene::CreateSegmentationCameraImpl(
    unsigned int _id, const std::string &_name)
{
  auto cam = RemoteSegmentationCameraPtr(new RemoteSegmentationCamera());
  this->InitObject(cam, _id, _name);
  return cam;
}

GpuRaysPtr RemoteScene::CreateGpuRaysImpl(
    unsigned int _id, const std::string &_name)
{
  auto rays = RemoteGpuRaysPtr(new RemoteGpuRays());
  this->InitObject(rays, _id, _name);
  return rays;
}

GeometryPtr RemoteScene::CreatePrimitiveGeometry(
    unsigned int _id, const std::string &_name, remote::GeometryKind _kind)
{
  auto geom = RemoteGeometryPtr(new RemoteGeometry());
  geom->SetWireGeometryKind(_kind);
  this->InitObject(geom, _id, _name);
  return geom;
}

GeometryPtr RemoteScene::CreateBoxImpl(
    unsigned int _id, const std::string &_name)
{
  return this->CreatePrimitiveGeometry(_id, _name, remote::GeometryKind::Box);
}

GeometryPtr RemoteScene::CreateConeImpl(
    unsigned int _id, const std::string &_name)
{
  return this->CreatePrimitiveGeometry(_id, _name, remote::GeometryKind::Cone);
}

GeometryPtr RemoteScene::CreateCylinderImpl(
    unsigned int _id, const std::string &_name)
{
  return this->CreatePrimitiveGeometry(
      _id, _name, remote::GeometryKind::Cylinder);
}

GeometryPtr RemoteScene::CreatePlaneImpl(
    unsigned int _id, const std::string &_name)
{
  return this->CreatePrimitiveGeometry(_id, _name, remote::GeometryKind::Plane);
}

GeometryPtr RemoteScene::CreateSphereImpl(
    unsigned int _id, const std::string &_name)
{
  return this->CreatePrimitiveGeometry(_id, _name, remote::GeometryKind::Sphere);
}

MeshPtr RemoteScene::CreateMeshImpl(
    unsigned int _id, const std::string &_name, const MeshDescriptor &_desc)
{
  auto mesh = RemoteMeshPtr(new RemoteMesh());
  this->InitObject(mesh, _id, _name);
  mesh->LoadFromDescriptor(_desc);
  return mesh;
}

CapsulePtr RemoteScene::CreateCapsuleImpl(
    unsigned int _id, const std::string &_name)
{
  auto cap = RemoteCapsulePtr(new RemoteCapsule());
  this->InitObject(cap, _id, _name);
  return cap;
}

HeightmapPtr RemoteScene::CreateHeightmapImpl(
    unsigned int _id, const std::string &_name,
    const HeightmapDescriptor &_desc)
{
  auto hm = RemoteHeightmapPtr(new RemoteHeightmap(_desc));
  this->InitObject(hm, _id, _name);
  return hm;
}

GridPtr RemoteScene::CreateGridImpl(unsigned int _id, const std::string &_name)
{
  auto g = RemoteGridPtr(new RemoteGrid());
  this->InitObject(g, _id, _name);
  return g;
}

MarkerPtr RemoteScene::CreateMarkerImpl(
    unsigned int _id, const std::string &_name)
{
  auto m = RemoteMarkerPtr(new RemoteMarker());
  this->InitObject(m, _id, _name);
  return m;
}

WireBoxPtr RemoteScene::CreateWireBoxImpl(
    unsigned int _id, const std::string &_name)
{
  auto wb = RemoteWireBoxPtr(new RemoteWireBox());
  this->InitObject(wb, _id, _name);
  return wb;
}

TextPtr RemoteScene::CreateTextImpl(unsigned int _id, const std::string &_name)
{
  auto t = RemoteTextPtr(new RemoteText());
  this->InitObject(t, _id, _name);
  return t;
}

MaterialPtr RemoteScene::CreateMaterialImpl(
    unsigned int _id, const std::string &_name)
{
  auto mat = RemoteMaterialPtr(new RemoteMaterial());
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->dirtyMtx);
    this->dataPtr->materialsById[static_cast<uint64_t>(_id)] = mat;
  }
  this->InitObject(mat, _id, _name);
  return mat;
}

RenderTexturePtr RemoteScene::CreateRenderTextureImpl(
    unsigned int _id, const std::string &_name)
{
  auto rt = RemoteRenderTexturePtr(new RemoteRenderTexture());
  this->InitObject(rt, _id, _name);
  return rt;
}

RenderWindowPtr RemoteScene::CreateRenderWindowImpl(
    unsigned int _id, const std::string &_name)
{
  auto rw = RemoteRenderWindowPtr(new RemoteRenderWindow());
  this->InitObject(rw, _id, _name);
  return rw;
}

RayQueryPtr RemoteScene::CreateRayQueryImpl(
    unsigned int _id, const std::string &_name)
{
  auto rq = RemoteRayQueryPtr(new RemoteRayQuery());
  this->InitObject(rq, _id, _name);
  return rq;
}

ParticleEmitterPtr RemoteScene::CreateParticleEmitterImpl(
    unsigned int _id, const std::string &_name)
{
  auto pe = RemoteParticleEmitterPtr(new RemoteParticleEmitter());
  this->InitObject(pe, _id, _name);
  return pe;
}

ProjectorPtr RemoteScene::CreateProjectorImpl(
    unsigned int _id, const std::string &_name)
{
  auto p = RemoteProjectorPtr(new RemoteProjector());
  this->InitObject(p, _id, _name);
  return p;
}
