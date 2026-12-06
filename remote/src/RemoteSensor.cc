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
#include <cmath>
#include <cstring>

#include <gz/common/Console.hh>

#include "gz/rendering/remote/RemoteRenderEngine.hh"
#include "gz/rendering/remote/RemoteScene.hh"
#include "gz/rendering/remote/RemoteSensor.hh"

using namespace gz;
using namespace rendering;

namespace
{
  remote::Pose3d ToWirePose(const math::Pose3d &_p)
  {
    remote::Pose3d out;
    out.px = _p.Pos().X();
    out.py = _p.Pos().Y();
    out.pz = _p.Pos().Z();
    out.qx = _p.Rot().X();
    out.qy = _p.Rot().Y();
    out.qz = _p.Rot().Z();
    out.qw = _p.Rot().W();
    return out;
  }

  float PackRgbaToFloat(uint8_t _r, uint8_t _g, uint8_t _b, uint8_t _a)
  {
    uint32_t u = (static_cast<uint32_t>(_r) << 24) |
                 (static_cast<uint32_t>(_g) << 16) |
                 (static_cast<uint32_t>(_b) << 8) |
                 static_cast<uint32_t>(_a);
    float f = 0.0f;
    std::memcpy(&f, &u, sizeof(f));
    return f;
  }
}  // namespace

//////////////////////////////////////////////////
// RemoteSensor
//////////////////////////////////////////////////
RemoteSensor::RemoteSensor() = default;
RemoteSensor::~RemoteSensor() = default;

void RemoteSensor::SetVisibilityMask(uint32_t _mask)
{
  BaseSensor<RemoteNode>::SetVisibilityMask(_mask);
  this->MarkSensorDirty();
}

void RemoteSensor::Destroy()
{
  if (this->scene)
    this->scene->MarkSensorDestroyed(static_cast<uint64_t>(this->id));
  BaseSensor<RemoteNode>::Destroy();
}

void RemoteSensor::SetExtensionProperty(const remote::PropertyKV &_prop)
{
  for (auto &kv : this->extProps)
  {
    if (kv.key == _prop.key)
    {
      kv = _prop;
      this->MarkSensorDirty();
      return;
    }
  }
  this->extProps.push_back(_prop);
  this->MarkSensorDirty();
}

void RemoteSensor::MarkSensorDirty()
{
  if (this->scene && !this->mirrored)
    this->scene->MarkSensorDirty(static_cast<uint64_t>(this->id));
}

remote::SensorUpsert RemoteSensor::ToSensorUpsert() const
{
  remote::SensorUpsert out;
  out.sensor_id = static_cast<uint64_t>(this->id);
  const uint64_t rootId = (this->scene && this->scene->RootVisual())
      ? static_cast<uint64_t>(this->scene->RootVisual()->Id()) : 0ull;
  math::Pose3d wirePose;
  math::Vector3d wireScale;
  this->ComputeWireTransform(rootId, out.parent_id, wirePose, wireScale);
  out.name = this->name;
  out.local_pose = ToWirePose(wirePose);
  out.visibility_mask = this->visibilityMask;
  out.properties = this->extProps;
  return out;
}

remote::SensorTriggerItem RemoteSensor::ToTriggerItem() const
{
  remote::SensorTriggerItem item;
  item.sensor_id = static_cast<uint64_t>(this->id);
  item.world_pose = ToWirePose(this->WorldPose());
  return item;
}

void RemoteSensor::ApplyBatchResult(const remote::SensorResultItem &)
{
  this->hasPendingBatchResult = true;
}

void RemoteSensor::ApplyBatchResultMutable(remote::SensorResultItem &_result)
{
  this->ApplyBatchResult(_result);
}

//////////////////////////////////////////////////
// RemoteCamera
//////////////////////////////////////////////////
RemoteCamera::RemoteCamera() = default;

RemoteCamera::~RemoteCamera()
{
  this->Destroy();
}

void RemoteCamera::Init()
{
  BaseCamera<RemoteSensor>::Init();
  auto baseRt = this->scene->CreateRenderTexture();
  this->renderTexture = std::dynamic_pointer_cast<RemoteRenderTexture>(baseRt);
  this->Reset();
  this->MarkSensorDirty();
}

RenderTargetPtr RemoteCamera::RenderTarget() const
{
  return this->renderTexture;
}

void RemoteCamera::SetImageWidth(const unsigned int _width)
{
  const unsigned int prev = this->ImageWidth();
  BaseCamera<RemoteSensor>::SetImageWidth(_width);
  if (prev != _width)
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    this->viewportResizeDirty = true;
  }
  this->MarkSensorDirty();
}

void RemoteCamera::SetImageHeight(const unsigned int _height)
{
  const unsigned int prev = this->ImageHeight();
  BaseCamera<RemoteSensor>::SetImageHeight(_height);
  if (prev != _height)
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    this->viewportResizeDirty = true;
  }
  this->MarkSensorDirty();
}

void RemoteCamera::SetImageFormat(PixelFormat _format, bool _reinterpretable)
{
  BaseCamera<RemoteSensor>::SetImageFormat(_format, _reinterpretable);
  this->MarkSensorDirty();
}

void RemoteCamera::SetHFOV(const math::Angle &_hfov)
{
  BaseCamera<RemoteSensor>::SetHFOV(_hfov);
  this->MarkSensorDirty();
}

void RemoteCamera::SetNearClipPlane(const double _near)
{
  BaseCamera<RemoteSensor>::SetNearClipPlane(_near);
  this->MarkSensorDirty();
}

void RemoteCamera::SetFarClipPlane(const double _far)
{
  BaseCamera<RemoteSensor>::SetFarClipPlane(_far);
  this->MarkSensorDirty();
}

void RemoteCamera::SetProjectionType(CameraProjectionType _type)
{
  BaseCamera<RemoteSensor>::SetProjectionType(_type);
  this->MarkSensorDirty();
}

void RemoteCamera::PreRender()
{
  BaseCamera<RemoteSensor>::PreRender();
  bool needResize = false;
  uint32_t w = this->ImageWidth();
  uint32_t h = this->ImageHeight();
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    if (this->viewportEnabled && w > 0 && h > 0 &&
        (this->viewportResizeDirty || this->shmName.empty() ||
         w != this->lastConfiguredWidth || h != this->lastConfiguredHeight))
    {
      needResize = true;
    }
  }
  if (needResize)
  {
    this->RequestResize(w, h);
  }
}

void RemoteCamera::Render()
{
  if (this->viewportEnabled)
  {
    // GUI viewport camera pulls asynchronously from SHM ring; do not stall on
    // a synchronous sensor RPC. Just push any pending camera/scene deltas.
    this->SyncViewportCamera();
    return;
  }
  if (!this->hasPendingBatchResult && this->scene)
  {
    this->scene->ExecuteSingleSensor(this);
  }
}

void RemoteCamera::PostRender()
{
  BaseCamera<RemoteSensor>::PostRender();
  this->hasPendingBatchResult = false;
  if (!this->viewportEnabled && this->newFrameEvent.ConnectionCount() > 0u)
  {
    Image img = this->CreateImage();
    this->Copy(img);
    this->newFrameEvent(
        img.Data(), img.Width(), img.Height(), img.Depth(),
        PixelUtil::Name(img.Format()));
  }
}

void RemoteCamera::Capture(Image &_image)
{
  this->PreRender();
  this->Render();
  this->PostRender();
  this->Copy(_image);
}

void RemoteCamera::Copy(Image &_image) const
{
  if (this->viewportEnabled)
  {
    // Pull directly from SHM viewport ring if open
    std::shared_ptr<remote::ShmViewportReader> reader;
    {
      std::lock_guard<std::mutex> lk(this->viewportMtx);
      reader = this->shmReader;
    }
    if (reader && reader->IsOpen())
    {
      remote::ShmFrameView view;
      if (reader->AcquireLatest(view, 0))
      {
        const unsigned int dstW = _image.Width();
        const unsigned int dstH = _image.Height();
        unsigned char *dst = _image.Data<unsigned char>();
        if (dst && dstW == view.width && dstH == view.height && view.data)
        {
          const PixelFormat dstFmt = _image.Format();
          const bool isBgra =
              (view.pixel_format == remote::ShmPixelFormat::BGRA8_SRGB);
          for (uint32_t y = 0; y < view.height; ++y)
          {
            const uint8_t *srcRow =
                view.data + static_cast<size_t>(y) * view.stride_bytes;
            if (dstFmt == PF_R8G8B8A8)
            {
              uint8_t *dstRow = dst + static_cast<size_t>(y) * dstW * 4u;
              if (!isBgra)
              {
                std::memcpy(dstRow, srcRow, static_cast<size_t>(dstW) * 4u);
              }
              else
              {
                for (uint32_t x = 0; x < dstW; ++x)
                {
                  dstRow[x * 4 + 0] = srcRow[x * 4 + 2];
                  dstRow[x * 4 + 1] = srcRow[x * 4 + 1];
                  dstRow[x * 4 + 2] = srcRow[x * 4 + 0];
                  dstRow[x * 4 + 3] = srcRow[x * 4 + 3];
                }
              }
            }
            else if (dstFmt == PF_R8G8B8)
            {
              uint8_t *dstRow = dst + static_cast<size_t>(y) * dstW * 3u;
              for (uint32_t x = 0; x < dstW; ++x)
              {
                dstRow[x * 3 + 0] = srcRow[x * 4 + (isBgra ? 2 : 0)];
                dstRow[x * 3 + 1] = srcRow[x * 4 + 1];
                dstRow[x * 3 + 2] = srcRow[x * 4 + (isBgra ? 0 : 2)];
              }
            }
          }
        }
        reader->Release();
        return;
      }
    }
  }

  if (this->renderTexture)
    this->renderTexture->Copy(_image);
}

VisualPtr RemoteCamera::VisualAt(const math::Vector2i &_mousePos)
{
  if (!this->scene)
    return nullptr;
  auto self = std::dynamic_pointer_cast<Camera>(this->shared_from_this());
  return this->scene->VisualAt(self, _mousePos);
}

void RemoteCamera::Destroy()
{
  std::shared_ptr<remote::ShmViewportReader> toRelease;
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    toRelease = std::move(this->acquiredReader);
    this->shmReader.reset();
    this->frameCallback = nullptr;
  }
  if (toRelease)
    toRelease->Release();
  if (this->renderTexture)
  {
    this->renderTexture->Destroy();
    this->renderTexture.reset();
  }
  BaseCamera<RemoteSensor>::Destroy();
}

remote::SensorUpsert RemoteCamera::ToSensorUpsert() const
{
  remote::SensorUpsert out = RemoteSensor::ToSensorUpsert();
  out.kind = remote::SensorKind::Camera;
  out.is_viewport = this->viewportEnabled;
  out.width = this->ImageWidth();
  out.height = this->ImageHeight();
  out.pixel_format = static_cast<uint32_t>(this->ImageFormat());
  out.hfov = this->HFOV().Radian();
  out.near_clip = this->NearClipPlane();
  out.far_clip = this->FarClipPlane();
  out.output_mask = (this->ImageFormat() == PF_R8G8B8A8)
      ? remote::kSensorOutRgba : remote::kSensorOutRgb;
  out.is_orthographic =
      (this->ProjectionType() == CameraProjectionType::CPT_ORTHOGRAPHIC);
  return out;
}

remote::SensorTriggerItem RemoteCamera::ToTriggerItem() const
{
  remote::SensorTriggerItem item = RemoteSensor::ToTriggerItem();
  item.width = this->ImageWidth();
  item.height = this->ImageHeight();
  item.output_mask = (this->ImageFormat() == PF_R8G8B8A8)
      ? remote::kSensorOutRgba : remote::kSensorOutRgb;
  return item;
}

void RemoteCamera::ApplyBatchResult(const remote::SensorResultItem &_result)
{
  if (this->renderTexture && !_result.rgb_data.empty())
  {
    PixelFormat fmt = (_result.pixel_format != 0)
        ? static_cast<PixelFormat>(_result.pixel_format)
        : ((_result.output_mask & remote::kSensorOutRgba)
               ? PF_R8G8B8A8 : PF_R8G8B8);
    this->renderTexture->SetPixelData(
        _result.rgb_data.data(), _result.rgb_data.size(),
        _result.width, _result.height, fmt);
  }
  this->hasPendingBatchResult = true;
}

void RemoteCamera::ApplyBatchResultMutable(remote::SensorResultItem &_result)
{
  if (this->renderTexture && !_result.rgb_data.empty())
  {
    PixelFormat fmt = (_result.pixel_format != 0)
        ? static_cast<PixelFormat>(_result.pixel_format)
        : ((_result.output_mask & remote::kSensorOutRgba)
               ? PF_R8G8B8A8 : PF_R8G8B8);
    this->renderTexture->SwapPixelData(
        _result.rgb_data, _result.width, _result.height, fmt);
  }
  this->hasPendingBatchResult = true;
}

// RemoteViewportInterface methods
uint64_t RemoteCamera::RemoteCameraId() const
{
  return static_cast<uint64_t>(this->id);
}

void RemoteCamera::SetViewportEnabled(bool _enabled)
{
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    if (this->viewportEnabled == _enabled)
      return;
    this->viewportEnabled = _enabled;
    this->viewportResizeDirty = _enabled;
  }
  this->MarkSensorDirty();
}

bool RemoteCamera::IsViewportEnabled() const
{
  std::lock_guard<std::mutex> lk(this->viewportMtx);
  return this->viewportEnabled;
}

std::string RemoteCamera::ShmName() const
{
  std::lock_guard<std::mutex> lk(this->viewportMtx);
  return this->shmName;
}

uint32_t RemoteCamera::ShmGeneration() const
{
  std::lock_guard<std::mutex> lk(this->viewportMtx);
  return this->shmGeneration;
}

remote::ShmPixelFormat RemoteCamera::ViewportPixelFormat() const
{
  std::lock_guard<std::mutex> lk(this->viewportMtx);
  return this->shmFormat;
}

uint32_t RemoteCamera::FrameTransport() const
{
  std::lock_guard<std::mutex> lk(this->viewportMtx);
  return this->activeTransport;
}

bool RemoteCamera::RequestResize(uint32_t _width, uint32_t _height)
{
  if (_width == 0 || _height == 0 || !this->scene)
    return false;

  if (this->ImageWidth() != _width)
    BaseCamera<RemoteSensor>::SetImageWidth(_width);
  if (this->ImageHeight() != _height)
    BaseCamera<RemoteSensor>::SetImageHeight(_height);

  this->scene->FlushSceneDeltas();

  remote::ViewportConfig cfg;
  cfg.client_id = this->scene->RemoteClientId();
  cfg.camera_id = static_cast<uint64_t>(this->id);
  cfg.width = _width;
  cfg.height = _height;
  cfg.pixel_format = static_cast<uint32_t>(remote::ShmPixelFormat::RGBA8_SRGB);
  cfg.requested_transport =
      RemoteRenderEngine::Instance()->PreferredTransportMask();
  cfg.visibility_mask = this->visibilityMask;
  cfg.camera_pose = ToWirePose(this->WorldPose());
  cfg.hfov = this->HFOV().Radian();
  cfg.near_clip = this->NearClipPlane();
  cfg.far_clip = this->FarClipPlane();
  cfg.is_orthographic =
      (this->ProjectionType() == CameraProjectionType::CPT_ORTHOGRAPHIC);
  cfg.active = true;
  cfg.properties = this->extProps;

  remote::ViewportConfigReply rep;
  if (!this->scene->ConfigureRemoteViewport(cfg, rep) || !rep.ok)
    return false;

  std::lock_guard<std::mutex> lk(this->viewportMtx);
  this->viewportEnabled = true;
  this->viewportResizeDirty = false;
  this->lastConfiguredWidth = rep.width > 0 ? rep.width : _width;
  this->lastConfiguredHeight = rep.height > 0 ? rep.height : _height;
  this->shmName = rep.shm_name;
  this->shmGeneration = rep.generation;
  this->shmFormat = static_cast<remote::ShmPixelFormat>(rep.pixel_format);
  this->activeTransport = rep.active_transport;
  this->EnsureShmReaderOpenLocked();
  return true;
}

void RemoteCamera::SyncViewportCamera()
{
  if (!this->scene)
    return;

  bool needConfig = false;
  uint32_t w = this->ImageWidth();
  uint32_t h = this->ImageHeight();
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    if (this->viewportEnabled && w > 0 && h > 0 &&
        (this->viewportResizeDirty || this->shmName.empty() ||
         w != this->lastConfiguredWidth || h != this->lastConfiguredHeight))
    {
      needConfig = true;
    }
  }
  if (needConfig)
  {
    this->RequestResize(w, h);
    return;
  }

  this->MarkSensorDirty();
  this->scene->FlushSceneDeltas();
}

bool RemoteCamera::EnsureShmReaderOpenLocked()
{
  if (this->shmName.empty())
    return false;
  if (this->shmReader && this->shmReader->IsOpen() &&
      this->shmReader->ShmName() == this->shmName &&
      this->shmReader->Generation() == this->shmGeneration)
  {
    return true;
  }
  // Allocate a fresh reader instance when switching SHM name/generation so any
  // thread holding a previous shared_ptr<ShmViewportReader> does not experience
  // an in-place munmap while reading frame pixels.
  auto nextReader = std::make_shared<remote::ShmViewportReader>();
  if (!nextReader->Open(this->shmName))
    return false;
  this->shmReader = std::move(nextReader);
  return true;
}

std::shared_ptr<remote::ShmViewportReader> RemoteCamera::ViewportReader()
{
  std::lock_guard<std::mutex> lk(this->viewportMtx);
  this->EnsureShmReaderOpenLocked();
  return this->shmReader;
}

bool RemoteCamera::HasNewViewportFrame(uint64_t _lastFrameId) const
{
  if (this->latestNotifiedFrameId.load(std::memory_order_acquire) > _lastFrameId)
    return true;
  std::lock_guard<std::mutex> lk(this->viewportMtx);
  if (this->shmReader && this->shmReader->IsOpen())
    return this->shmReader->LatestFrameId() > _lastFrameId;
  return false;
}

bool RemoteCamera::AcquireViewportFrame(
    remote::ShmFrameView &_outFrame, uint64_t _minFrameId)
{
  std::shared_ptr<remote::ShmViewportReader> reader;
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    if (!this->EnsureShmReaderOpenLocked())
      return false;
    reader = this->shmReader;
  }
  if (!reader || !reader->AcquireLatest(_outFrame, _minFrameId))
    return false;
  std::shared_ptr<remote::ShmViewportReader> prev;
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    if (this->acquiredReader && this->acquiredReader != reader)
      prev = std::move(this->acquiredReader);
    this->acquiredReader = reader;
    if (_outFrame.render_ms > 0.0f)
      this->lastRenderMs = _outFrame.render_ms;
    if (_outFrame.fps > 0.0f)
      this->lastFps = _outFrame.fps;
    if (_outFrame.width > 0)
      this->lastConfiguredWidth = _outFrame.width;
    if (_outFrame.height > 0)
      this->lastConfiguredHeight = _outFrame.height;
  }
  if (prev)
    prev->Release();
  return true;
}

void RemoteCamera::ReleaseViewportFrame()
{
  std::shared_ptr<remote::ShmViewportReader> reader;
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    if (this->acquiredReader)
      reader = std::move(this->acquiredReader);
    else
      reader = this->shmReader;
  }
  if (reader)
    reader->Release();
}

void RemoteCamera::SetViewportFrameCallback(FrameReadyCallback _cb)
{
  std::lock_guard<std::mutex> lk(this->viewportMtx);
  this->frameCallback = std::move(_cb);
}

void RemoteCamera::OnViewportFrameNotify(
    const remote::ViewportFrameNotify &_notify)
{
  FrameReadyCallback cb;
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    if (!this->viewportEnabled)
      return;
    if (!this->shmName.empty() && !_notify.shm_name.empty() &&
        _notify.shm_name != this->shmName)
    {
      // Multi-GUI safety: two overlay clients may share the same local
      // camera_id while owning distinct per-client SHM ring families
      // ("/gzvp_<hash>_<camId>_<gen>"). Ignore notifications whose ring
      // family prefix does not match our negotiated SHM ring.
      const auto myPos = this->shmName.rfind('_');
      const auto otherPos = _notify.shm_name.rfind('_');
      const bool sameRingFamily =
          (myPos != std::string::npos && otherPos != std::string::npos &&
           this->shmName.compare(0, myPos, _notify.shm_name, 0, otherPos) == 0);
      if (!sameRingFamily)
        return;
    }
    if (!_notify.shm_name.empty() &&
        (_notify.shm_name != this->shmName ||
         _notify.generation != this->shmGeneration))
    {
      this->shmName = _notify.shm_name;
      this->shmGeneration = _notify.generation;
      this->shmFormat = static_cast<remote::ShmPixelFormat>(_notify.pixel_format);
      this->lastConfiguredWidth = _notify.width;
      this->lastConfiguredHeight = _notify.height;
      this->EnsureShmReaderOpenLocked();
    }
    if (_notify.render_ms > 0.0f)
      this->lastRenderMs = _notify.render_ms;
    if (_notify.fps > 0.0f)
      this->lastFps = _notify.fps;
    cb = this->frameCallback;
  }
  this->latestNotifiedFrameId.store(_notify.frame_id, std::memory_order_release);
  if (cb)
    cb(_notify.frame_id, _notify.generation, _notify.width, _notify.height);
}

bool RemoteCamera::ReadViewportStats(remote::RemoteViewportStats &_out) const
{
  std::shared_ptr<remote::ShmViewportReader> reader;
  uint32_t cfgW = 0;
  uint32_t cfgH = 0;
  uint32_t gen = 0;
  uint32_t transMask = remote::kTransportShm;
  float cachedFps = 0.0f;
  float cachedRenderMs = 0.0f;
  uint64_t notifiedFid =
      this->latestNotifiedFrameId.load(std::memory_order_acquire);
  bool enabled = false;

  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    reader = this->shmReader;
    cfgW = this->lastConfiguredWidth;
    cfgH = this->lastConfiguredHeight;
    gen = this->shmGeneration;
    transMask = this->activeTransport;
    cachedFps = this->lastFps;
    cachedRenderMs = this->lastRenderMs;
    enabled = this->viewportEnabled;
  }

  uint64_t fid = notifiedFid;
  float fps = cachedFps;
  float renderMs = cachedRenderMs;
  uint32_t w = cfgW;
  uint32_t h = cfgH;

  if (reader && reader->IsOpen())
  {
    const uint64_t shmFid = reader->LatestFrameId();
    const float shmRenderMs = reader->LatestRenderMs();
    const float shmFps = reader->LatestFps();
    const uint32_t shmW = reader->Width();
    const uint32_t shmH = reader->Height();
    const uint32_t shmGen = reader->Generation();
    if (shmGen > 0)
      gen = shmGen;
    if (shmW > 0)
      w = shmW;
    if (shmH > 0)
      h = shmH;
    if (shmFid >= fid)
    {
      fid = shmFid;
      if (shmFps > 0.0f)
        fps = shmFps;
      if (shmRenderMs > 0.0f)
        renderMs = shmRenderMs;
    }
  }

  if (w == 0)
    w = this->ImageWidth();
  if (h == 0)
    h = this->ImageHeight();

  // Compute moving-average FPS from frame_id deltas whenever renderer reports 0
  // (or keep the estimator updated across polls).
  {
    std::lock_guard<std::mutex> lk(this->viewportMtx);
    const auto now = std::chrono::steady_clock::now();
    if (fid > 0)
    {
      if (this->lastStatsFrameId == 0 || fid < this->lastStatsFrameId)
      {
        this->lastStatsFrameId = fid;
        this->lastStatsTime = now;
      }
      else if (fid > this->lastStatsFrameId)
      {
        const double dtSec =
            std::chrono::duration<double>(now - this->lastStatsTime).count();
        if (dtSec >= 0.05)
        {
          const float instFps =
              static_cast<float>(fid - this->lastStatsFrameId) /
              static_cast<float>(dtSec);
          this->computedFps = (this->computedFps > 0.0f)
              ? (this->computedFps * 0.7f + instFps * 0.3f)
              : instFps;
          this->lastStatsFrameId = fid;
          this->lastStatsTime = now;
        }
      }
    }
    if (fps <= 0.0f && this->computedFps > 0.0f)
      fps = this->computedFps;
  }

  _out.fps = fps;
  _out.render_ms = renderMs;
  _out.width = w;
  _out.height = h;
  _out.frame_id = fid;
  _out.generation = gen;
  if (transMask & remote::kTransportGpuZeroCopy)
    _out.transport = "gpu_zerocopy";
  else if (transMask & remote::kTransportVideo)
    _out.transport = "video";
  else
    _out.transport = "shm";

  return enabled || (reader && reader->IsOpen()) || fid > 0;
}

//////////////////////////////////////////////////
// RemoteDepthCamera
//////////////////////////////////////////////////
RemoteDepthCamera::RemoteDepthCamera() = default;
RemoteDepthCamera::~RemoteDepthCamera() { this->Destroy(); }

void RemoteDepthCamera::Init()
{
  BaseDepthCamera<RemoteSensor>::Init();
  auto baseRt = this->scene->CreateRenderTexture();
  this->depthTexture = std::dynamic_pointer_cast<RemoteRenderTexture>(baseRt);
  this->Reset();
  this->MarkSensorDirty();
}

RenderTargetPtr RemoteDepthCamera::RenderTarget() const
{
  return this->depthTexture;
}

void RemoteDepthCamera::CreateDepthTexture()
{
  this->MarkSensorDirty();
}

void RemoteDepthCamera::SetImageWidth(const unsigned int _width)
{
  BaseDepthCamera<RemoteSensor>::SetImageWidth(_width);
  this->MarkSensorDirty();
}

void RemoteDepthCamera::SetImageHeight(const unsigned int _height)
{
  BaseDepthCamera<RemoteSensor>::SetImageHeight(_height);
  this->MarkSensorDirty();
}

void RemoteDepthCamera::SetHFOV(const math::Angle &_hfov)
{
  BaseDepthCamera<RemoteSensor>::SetHFOV(_hfov);
  this->MarkSensorDirty();
}

void RemoteDepthCamera::SetNearClipPlane(const double _near)
{
  BaseDepthCamera<RemoteSensor>::SetNearClipPlane(_near);
  this->MarkSensorDirty();
}

void RemoteDepthCamera::SetFarClipPlane(const double _far)
{
  BaseDepthCamera<RemoteSensor>::SetFarClipPlane(_far);
  this->MarkSensorDirty();
}

void RemoteDepthCamera::PreRender()
{
  BaseDepthCamera<RemoteSensor>::PreRender();
}

void RemoteDepthCamera::Render()
{
  const bool needsRgb = (this->newRgbPointCloud.ConnectionCount() > 0u ||
                         this->newFrameEvent.ConnectionCount() > 0u);
  if ((!this->hasPendingBatchResult ||
       (needsRgb && !this->pendingBatchHasRgb)) &&
      this->scene)
  {
    this->scene->ExecuteSingleSensor(this);
  }
}

void RemoteDepthCamera::PostRender()
{
  BaseDepthCamera<RemoteSensor>::PostRender();
  this->hasPendingBatchResult = false;
  this->pendingBatchHasRgb = false;
  const unsigned int w = this->ImageWidth();
  const unsigned int h = this->ImageHeight();
  if (w == 0 || h == 0)
    return;

  if (this->depthImage.size() < static_cast<size_t>(w) * h)
    this->depthImage.assign(static_cast<size_t>(w) * h, math::INF_F);

  if (this->newDepthFrame.ConnectionCount() > 0u)
  {
    this->newDepthFrame(this->depthImage.data(), w, h, 1u, "FLOAT32");
  }

  if (this->newRgbPointCloud.ConnectionCount() > 0u)
  {
    if (this->rgbPointCloud.size() < static_cast<size_t>(w) * h * 4u)
      this->rgbPointCloud.assign(static_cast<size_t>(w) * h * 4u, 0.0f);
    this->newRgbPointCloud(
        this->rgbPointCloud.data(), w, h, 4u, "PF_FLOAT32_RGBA");
  }
}

void RemoteDepthCamera::Destroy()
{
  if (this->depthTexture)
  {
    this->depthTexture->Destroy();
    this->depthTexture.reset();
  }
  BaseDepthCamera<RemoteSensor>::Destroy();
}

const float *RemoteDepthCamera::DepthData() const
{
  return this->rgbPointCloud.empty()
      ? (this->depthImage.empty() ? nullptr : this->depthImage.data())
      : this->rgbPointCloud.data();
}

common::ConnectionPtr RemoteDepthCamera::ConnectNewDepthFrame(
    std::function<void(const float *, unsigned int, unsigned int,
    unsigned int, const std::string &)> _subscriber)
{
  return this->newDepthFrame.Connect(_subscriber);
}

common::ConnectionPtr RemoteDepthCamera::ConnectNewRgbPointCloud(
    std::function<void(const float *, unsigned int, unsigned int,
    unsigned int, const std::string &)> _subscriber)
{
  this->MarkSensorDirty();
  if (!this->pendingBatchHasRgb)
    this->hasPendingBatchResult = false;
  return this->newRgbPointCloud.Connect(_subscriber);
}

remote::SensorUpsert RemoteDepthCamera::ToSensorUpsert() const
{
  remote::SensorUpsert out = RemoteSensor::ToSensorUpsert();
  out.kind = remote::SensorKind::RgbdCamera;
  out.width = this->ImageWidth();
  out.height = this->ImageHeight();
  out.pixel_format = static_cast<uint32_t>(PF_FLOAT32_R);
  out.hfov = this->HFOV().Radian();
  out.near_clip = this->NearClipPlane();
  out.far_clip = this->FarClipPlane();
  out.depth_near = this->NearClipPlane();
  out.depth_far = this->FarClipPlane();
  out.output_mask = remote::kSensorOutDepth | remote::kSensorOutRgb;
  return out;
}

remote::SensorTriggerItem RemoteDepthCamera::ToTriggerItem() const
{
  remote::SensorTriggerItem item = RemoteSensor::ToTriggerItem();
  item.width = this->ImageWidth();
  item.height = this->ImageHeight();
  item.output_mask = remote::kSensorOutDepth;
  if (this->newRgbPointCloud.ConnectionCount() > 0u ||
      this->newFrameEvent.ConnectionCount() > 0u)
  {
    item.output_mask |= remote::kSensorOutRgb;
  }
  return item;
}

void RemoteDepthCamera::SynthesizeRgbPointCloud(uint32_t _w, uint32_t _h)
{
  const size_t n = static_cast<size_t>(_w) * _h;
  this->rgbPointCloud.resize(n * 4u);
  if (n == 0)
    return;

  const double hfovRad = this->HFOV().Radian();
  if (_w != this->lutWidth || _h != this->lutHeight || hfovRad != this->lutHfov)
  {
    const double halfFov = std::max(1e-4, hfovRad * 0.5);
    const double fl = static_cast<double>(_w) / (2.0 * std::tan(halfFov));
    const double invFl = (fl > 0.0) ? (1.0 / fl) : 0.0;
    const double cx = 0.5 * static_cast<double>(_w > 0 ? _w - 1 : 0);
    const double cy = 0.5 * static_cast<double>(_h > 0 ? _h - 1 : 0);

    this->tanYawLut.resize(_w);
    for (uint32_t i = 0; i < _w; ++i)
      this->tanYawLut[i] = static_cast<float>((cx - static_cast<double>(i)) * invFl);

    this->tanPitchLut.resize(_h);
    for (uint32_t j = 0; j < _h; ++j)
    {
      this->tanPitchLut[j] =
          static_cast<float>((static_cast<double>(_h - j - 1) - cy) * invFl);
    }

    this->lutWidth = _w;
    this->lutHeight = _h;
    this->lutHfov = hfovRad;
  }

  static const std::vector<uint8_t> kEmptyRgb;
  const auto &rgbVec =
      this->depthTexture ? this->depthTexture->PixelData() : kEmptyRgb;
  const bool hasRgb = (rgbVec.size() >= n * 3u);

  const float *depth = this->depthImage.data();
  float *dst = this->rgbPointCloud.data();
  const float *tanYaw = this->tanYawLut.data();

  if (hasRgb)
  {
    const uint8_t *rgb = rgbVec.data();
    for (uint32_t j = 0; j < _h; ++j)
    {
      const float ty = this->tanPitchLut[j];
      for (uint32_t i = 0; i < _w; ++i)
      {
        const float d = *depth++;
        const bool fin = std::isfinite(d);
        dst[0] = d;
        dst[1] = fin ? (d * tanYaw[i]) : d;
        dst[2] = fin ? (d * ty) : d;
        const uint32_t packed =
            (static_cast<uint32_t>(rgb[0]) << 24) |
            (static_cast<uint32_t>(rgb[1]) << 16) |
            (static_cast<uint32_t>(rgb[2]) << 8) | 0xFFu;
        std::memcpy(dst + 3, &packed, sizeof(float));
        dst += 4;
        rgb += 3;
      }
    }
  }
  else
  {
    const float whitePacked = PackRgbaToFloat(255u, 255u, 255u, 255u);
    for (uint32_t j = 0; j < _h; ++j)
    {
      const float ty = this->tanPitchLut[j];
      for (uint32_t i = 0; i < _w; ++i)
      {
        const float d = *depth++;
        const bool fin = std::isfinite(d);
        dst[0] = d;
        dst[1] = fin ? (d * tanYaw[i]) : d;
        dst[2] = fin ? (d * ty) : d;
        dst[3] = whitePacked;
        dst += 4;
      }
    }
  }
}

void RemoteDepthCamera::ApplyBatchResult(
    const remote::SensorResultItem &_result)
{
  const uint32_t w = _result.width > 0 ? _result.width : this->ImageWidth();
  const uint32_t h = _result.height > 0 ? _result.height : this->ImageHeight();
  const size_t n = static_cast<size_t>(w) * h;

  if (_result.depth_data.size() >= n)
  {
    this->depthImage.resize(n);
    if (n > 0)
      std::memcpy(this->depthImage.data(), _result.depth_data.data(), n * sizeof(float));
  }
  else
  {
    this->depthImage.assign(n, math::INF_F);
  }

  const bool hasRgb = (_result.rgb_data.size() >= n * 3u);
  if (this->depthTexture && hasRgb)
  {
    this->depthTexture->SetPixelData(
        _result.rgb_data.data(), _result.rgb_data.size(), w, h, PF_R8G8B8);
  }
  else if (this->depthTexture && !hasRgb)
  {
    this->depthTexture->ClearPixelData();
  }

  if (this->newRgbPointCloud.ConnectionCount() > 0u)
    this->SynthesizeRgbPointCloud(w, h);
  else
    this->rgbPointCloud.clear();

  this->pendingBatchHasRgb = hasRgb;
  this->hasPendingBatchResult = true;
}

void RemoteDepthCamera::ApplyBatchResultMutable(
    remote::SensorResultItem &_result)
{
  const uint32_t w = _result.width > 0 ? _result.width : this->ImageWidth();
  const uint32_t h = _result.height > 0 ? _result.height : this->ImageHeight();
  const size_t n = static_cast<size_t>(w) * h;

  if (_result.depth_data.size() >= n)
  {
    this->depthImage.swap(_result.depth_data);
    if (this->depthImage.size() > n)
      this->depthImage.resize(n);
  }
  else
  {
    this->depthImage.assign(n, math::INF_F);
  }

  const bool hasRgb = (_result.rgb_data.size() >= n * 3u);
  if (this->depthTexture && hasRgb)
  {
    this->depthTexture->SwapPixelData(_result.rgb_data, w, h, PF_R8G8B8);
  }
  else if (this->depthTexture && !hasRgb)
  {
    this->depthTexture->ClearPixelData();
  }

  if (this->newRgbPointCloud.ConnectionCount() > 0u)
    this->SynthesizeRgbPointCloud(w, h);
  else
    this->rgbPointCloud.clear();

  this->pendingBatchHasRgb = hasRgb;
  this->hasPendingBatchResult = true;
}

//////////////////////////////////////////////////
// RemoteGpuRays
//////////////////////////////////////////////////
RemoteGpuRays::RemoteGpuRays()
{
  this->channels = 3u;
}

RemoteGpuRays::~RemoteGpuRays()
{
  this->Destroy();
}

void RemoteGpuRays::Init()
{
  BaseGpuRays<RemoteSensor>::Init();
  auto baseRt = this->scene->CreateRenderTexture();
  this->renderTexture = std::dynamic_pointer_cast<RemoteRenderTexture>(baseRt);
  this->channels = 3u;
  this->MarkSensorDirty();
}

RenderTargetPtr RemoteGpuRays::RenderTarget() const
{
  return this->renderTexture;
}

void RemoteGpuRays::SetRayCount(int _samples)
{
  BaseGpuRays<RemoteSensor>::SetRayCount(_samples);
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetVerticalRayCount(int _samples)
{
  BaseGpuRays<RemoteSensor>::SetVerticalRayCount(_samples);
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetAngleMin(double _angle)
{
  BaseGpuRays<RemoteSensor>::SetAngleMin(_angle);
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetAngleMax(double _angle)
{
  BaseGpuRays<RemoteSensor>::SetAngleMax(_angle);
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetVerticalAngleMin(const double _angle)
{
  BaseGpuRays<RemoteSensor>::SetVerticalAngleMin(_angle);
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetVerticalAngleMax(const double _angle)
{
  BaseGpuRays<RemoteSensor>::SetVerticalAngleMax(_angle);
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetNearClipPlane(const double _near)
{
  BaseGpuRays<RemoteSensor>::SetNearClipPlane(_near);
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetFarClipPlane(const double _far)
{
  BaseGpuRays<RemoteSensor>::SetFarClipPlane(_far);
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetRayTable(const remote::RayTableSpec &_rayTable)
{
  this->rayTable = _rayTable;
  this->hasRayTable = (_rayTable.ray_count > 0);
  this->MarkSensorDirty();
}

void RemoteGpuRays::ClearRayTable()
{
  this->rayTable = remote::RayTableSpec{};
  this->hasRayTable = false;
  this->MarkSensorDirty();
}

void RemoteGpuRays::SetRequestSemanticIds(bool _enable)
{
  this->requestSemanticIds = _enable;
  this->MarkSensorDirty();
}

void RemoteGpuRays::PreRender()
{
  BaseGpuRays<RemoteSensor>::PreRender();
}

void RemoteGpuRays::Render()
{
  if (!this->hasPendingBatchResult && this->scene)
    this->scene->ExecuteSingleSensor(this);
}

void RemoteGpuRays::PostRender()
{
  BaseGpuRays<RemoteSensor>::PostRender();
  this->hasPendingBatchResult = false;
  const unsigned int hCount = static_cast<unsigned int>(std::max(1, this->RangeCount()));
  const unsigned int vCount = static_cast<unsigned int>(std::max(1, this->VerticalRangeCount()));
  const size_t expected = static_cast<size_t>(hCount) * vCount * this->channels;
  if (this->scanBuffer.size() < expected)
    this->scanBuffer.assign(expected, math::INF_F);

  if (this->newGpuRaysFrame.ConnectionCount() > 0u)
  {
    this->newGpuRaysFrame(
        this->scanBuffer.data(), hCount, vCount,
        this->channels, "PF_FLOAT32_RGB");
  }
}

void RemoteGpuRays::Destroy()
{
  if (this->renderTexture)
  {
    this->renderTexture->Destroy();
    this->renderTexture.reset();
  }
  BaseGpuRays<RemoteSensor>::Destroy();
}

const float *RemoteGpuRays::Data() const
{
  return this->scanBuffer.empty() ? nullptr : this->scanBuffer.data();
}

void RemoteGpuRays::Copy(float *_dataDest)
{
  if (!_dataDest || this->scanBuffer.empty())
    return;
  std::memcpy(
      _dataDest, this->scanBuffer.data(),
      this->scanBuffer.size() * sizeof(float));
}

common::ConnectionPtr RemoteGpuRays::ConnectNewGpuRaysFrame(
    std::function<void(const float *_frame, unsigned int _width,
    unsigned int _height, unsigned int _depth,
    const std::string &_format)> _subscriber)
{
  return this->newGpuRaysFrame.Connect(_subscriber);
}

remote::SensorUpsert RemoteGpuRays::ToSensorUpsert() const
{
  remote::SensorUpsert out = RemoteSensor::ToSensorUpsert();
  out.kind = remote::SensorKind::GpuRays;
  out.h_count = static_cast<uint32_t>(std::max(1, this->RangeCount()));
  out.v_count = static_cast<uint32_t>(std::max(1, this->VerticalRangeCount()));
  out.width = out.h_count;
  out.height = out.v_count;
  out.h_angle_min = this->AngleMin().Radian();
  out.h_angle_max = this->AngleMax().Radian();
  out.v_angle_min = this->VerticalAngleMin().Radian();
  out.v_angle_max = this->VerticalAngleMax().Radian();
  out.range_min = this->NearClipPlane();
  out.range_max = this->FarClipPlane();
  out.near_clip = this->NearClipPlane();
  out.far_clip = this->FarClipPlane();
  out.output_mask = remote::kSensorOutDepth | remote::kSensorOutIntensity;
  if (this->requestSemanticIds)
    out.output_mask |= remote::kSensorOutSemanticId;
  out.has_ray_table = this->hasRayTable;
  if (this->hasRayTable)
  {
    out.ray_table = this->rayTable;
    if (this->rayTable.ray_count > 0u &&
        static_cast<uint64_t>(out.h_count) * out.v_count !=
            this->rayTable.ray_count)
    {
      out.width = this->rayTable.ray_count;
      out.height = 1u;
    }
    if (this->rayTable.max_returns > 1u)
      out.output_mask |= remote::kSensorOutReturnIndex;
  }
  return out;
}

remote::SensorTriggerItem RemoteGpuRays::ToTriggerItem() const
{
  remote::SensorTriggerItem item = RemoteSensor::ToTriggerItem();
  item.width = static_cast<uint32_t>(std::max(1, this->RangeCount()));
  item.height = static_cast<uint32_t>(std::max(1, this->VerticalRangeCount()));
  item.output_mask = remote::kSensorOutDepth | remote::kSensorOutIntensity;
  if (this->requestSemanticIds)
    item.output_mask |= remote::kSensorOutSemanticId;
  if (this->hasRayTable)
  {
    if (this->rayTable.ray_count > 0u &&
        static_cast<uint64_t>(item.width) * item.height !=
            this->rayTable.ray_count)
    {
      item.width = this->rayTable.ray_count;
      item.height = 1u;
    }
    if (this->rayTable.max_returns > 1u)
      item.output_mask |= remote::kSensorOutReturnIndex;
  }
  return item;
}

void RemoteGpuRays::ApplyBatchResult(const remote::SensorResultItem &_result)
{
  const uint32_t hCount = _result.width > 0
      ? _result.width : static_cast<uint32_t>(std::max(1, this->RangeCount()));
  const uint32_t vCount = _result.height > 0
      ? _result.height : static_cast<uint32_t>(std::max(1, this->VerticalRangeCount()));
  const size_t n = static_cast<size_t>(hCount) * vCount;
  this->scanBuffer.resize(n * 3u);

  const size_t depthN = _result.depth_data.size();
  const size_t intN = _result.intensity_data.size();
  const float *depthPtr = _result.depth_data.data();
  const float *intPtr = _result.intensity_data.data();
  float *dst = this->scanBuffer.data();
  const bool doClamp = this->clamping;
  const float minV = this->dataMinVal;
  const float maxV = this->dataMaxVal;

  for (size_t i = 0; i < n; ++i)
  {
    float range = (i < depthN) ? depthPtr[i] : math::INF_F;
    if (doClamp)
    {
      if (range < minV) range = minV;
      if (range > maxV) range = maxV;
    }
    dst[0] = range;
    dst[1] = (i < intN) ? intPtr[i] : 0.0f;
    dst[2] = 0.0f;
    dst += 3;
  }
  this->lastSemanticIds = _result.semantic_id_data;
  this->lastReturnIndices = _result.return_index_data;
  this->hasPendingBatchResult = true;
}

void RemoteGpuRays::ApplyBatchResultMutable(remote::SensorResultItem &_result)
{
  const uint32_t hCount = _result.width > 0
      ? _result.width : static_cast<uint32_t>(std::max(1, this->RangeCount()));
  const uint32_t vCount = _result.height > 0
      ? _result.height : static_cast<uint32_t>(std::max(1, this->VerticalRangeCount()));
  const size_t n = static_cast<size_t>(hCount) * vCount;
  this->scanBuffer.resize(n * 3u);

  const size_t depthN = _result.depth_data.size();
  const size_t intN = _result.intensity_data.size();
  const float *depthPtr = _result.depth_data.data();
  const float *intPtr = _result.intensity_data.data();
  float *dst = this->scanBuffer.data();
  const bool doClamp = this->clamping;
  const float minV = this->dataMinVal;
  const float maxV = this->dataMaxVal;

  for (size_t i = 0; i < n; ++i)
  {
    float range = (i < depthN) ? depthPtr[i] : math::INF_F;
    if (doClamp)
    {
      if (range < minV) range = minV;
      if (range > maxV) range = maxV;
    }
    dst[0] = range;
    dst[1] = (i < intN) ? intPtr[i] : 0.0f;
    dst[2] = 0.0f;
    dst += 3;
  }
  this->lastSemanticIds.swap(_result.semantic_id_data);
  this->lastReturnIndices.swap(_result.return_index_data);
  this->hasPendingBatchResult = true;
}

//////////////////////////////////////////////////
// RemoteThermalCamera
//////////////////////////////////////////////////
RemoteThermalCamera::RemoteThermalCamera() = default;
RemoteThermalCamera::~RemoteThermalCamera() { this->Destroy(); }

void RemoteThermalCamera::Init()
{
  BaseThermalCamera<RemoteSensor>::Init();
  auto baseRt = this->scene->CreateRenderTexture();
  this->thermalTexture = std::dynamic_pointer_cast<RemoteRenderTexture>(baseRt);
  this->Reset();
  this->SetImageFormat(PF_L16);
  this->MarkSensorDirty();
}

RenderTargetPtr RemoteThermalCamera::RenderTarget() const
{
  return this->thermalTexture;
}

void RemoteThermalCamera::PreRender()
{
  BaseThermalCamera<RemoteSensor>::PreRender();
}

void RemoteThermalCamera::Render()
{
  if (!this->hasPendingBatchResult && this->scene)
    this->scene->ExecuteSingleSensor(this);
}

void RemoteThermalCamera::PostRender()
{
  BaseThermalCamera<RemoteSensor>::PostRender();
  this->hasPendingBatchResult = false;
  if (this->newThermalFrame.ConnectionCount() == 0u)
    return;
  const unsigned int w = this->ImageWidth();
  const unsigned int h = this->ImageHeight();
  if (this->thermalBuffer.size() < static_cast<size_t>(w) * h)
    this->thermalBuffer.assign(static_cast<size_t>(w) * h, 0u);
  this->newThermalFrame(
      this->thermalBuffer.data(), w, h, 1u, PixelUtil::Name(this->ImageFormat()));
}

void RemoteThermalCamera::Destroy()
{
  if (this->thermalTexture)
  {
    this->thermalTexture->Destroy();
    this->thermalTexture.reset();
  }
  BaseThermalCamera<RemoteSensor>::Destroy();
}

common::ConnectionPtr RemoteThermalCamera::ConnectNewThermalFrame(
    std::function<void(const uint16_t *, unsigned int, unsigned int,
    unsigned int, const std::string &)> _subscriber)
{
  return this->newThermalFrame.Connect(_subscriber);
}

remote::SensorUpsert RemoteThermalCamera::ToSensorUpsert() const
{
  remote::SensorUpsert out = RemoteSensor::ToSensorUpsert();
  out.kind = remote::SensorKind::ThermalCamera;
  out.width = this->ImageWidth();
  out.height = this->ImageHeight();
  out.pixel_format = static_cast<uint32_t>(this->ImageFormat());
  out.hfov = this->HFOV().Radian();
  out.near_clip = this->NearClipPlane();
  out.far_clip = this->FarClipPlane();
  out.thermal_min_temp = this->minTemp;
  out.thermal_max_temp = this->maxTemp;
  out.thermal_resolution = this->resolution;
  out.ambient_temp = this->ambient;
  out.output_mask = remote::kSensorOutThermal;
  return out;
}

remote::SensorTriggerItem RemoteThermalCamera::ToTriggerItem() const
{
  remote::SensorTriggerItem item = RemoteSensor::ToTriggerItem();
  item.width = this->ImageWidth();
  item.height = this->ImageHeight();
  item.output_mask = remote::kSensorOutThermal;
  return item;
}

void RemoteThermalCamera::ApplyBatchResult(
    const remote::SensorResultItem &_result)
{
  this->thermalBuffer = _result.thermal_data;
  this->hasPendingBatchResult = true;
}

void RemoteThermalCamera::ApplyBatchResultMutable(
    remote::SensorResultItem &_result)
{
  this->thermalBuffer.swap(_result.thermal_data);
  this->hasPendingBatchResult = true;
}

//////////////////////////////////////////////////
// RemoteSegmentationCamera
//////////////////////////////////////////////////
RemoteSegmentationCamera::RemoteSegmentationCamera() = default;
RemoteSegmentationCamera::~RemoteSegmentationCamera() { this->Destroy(); }

void RemoteSegmentationCamera::Init()
{
  BaseSegmentationCamera<RemoteSensor>::Init();
  auto baseRt = this->scene->CreateRenderTexture();
  this->segTexture = std::dynamic_pointer_cast<RemoteRenderTexture>(baseRt);
  this->Reset();
  this->SetImageFormat(PF_R8G8B8);
  this->MarkSensorDirty();
}

RenderTargetPtr RemoteSegmentationCamera::RenderTarget() const
{
  return this->segTexture;
}

void RemoteSegmentationCamera::CreateSegmentationTexture()
{
  this->MarkSensorDirty();
}

void RemoteSegmentationCamera::LabelMapFromColoredBuffer(
    uint8_t *_labelBuffer) const
{
  if (!_labelBuffer || this->segBuffer.empty())
    return;
  std::memcpy(_labelBuffer, this->segBuffer.data(), this->segBuffer.size());
}

void RemoteSegmentationCamera::PreRender()
{
  BaseSegmentationCamera<RemoteSensor>::PreRender();
}

void RemoteSegmentationCamera::Render()
{
  if (!this->hasPendingBatchResult && this->scene)
    this->scene->ExecuteSingleSensor(this);
}

void RemoteSegmentationCamera::PostRender()
{
  BaseSegmentationCamera<RemoteSensor>::PostRender();
  this->hasPendingBatchResult = false;
  if (this->newSegmentationFrame.ConnectionCount() == 0u)
    return;
  const unsigned int w = this->ImageWidth();
  const unsigned int h = this->ImageHeight();
  const unsigned int ch = PixelUtil::ChannelCount(this->ImageFormat());
  const size_t expected = static_cast<size_t>(w) * h * ch;
  if (this->segBuffer.size() < expected)
    this->segBuffer.assign(expected, 0u);
  this->newSegmentationFrame(
      this->segBuffer.data(), w, h, ch, PixelUtil::Name(this->ImageFormat()));
}

void RemoteSegmentationCamera::Destroy()
{
  if (this->segTexture)
  {
    this->segTexture->Destroy();
    this->segTexture.reset();
  }
  BaseSegmentationCamera<RemoteSensor>::Destroy();
}

common::ConnectionPtr RemoteSegmentationCamera::ConnectNewSegmentationFrame(
    std::function<void(const uint8_t *, unsigned int, unsigned int,
    unsigned int, const std::string &)> _subscriber)
{
  return this->newSegmentationFrame.Connect(_subscriber);
}

remote::SensorUpsert RemoteSegmentationCamera::ToSensorUpsert() const
{
  remote::SensorUpsert out = RemoteSensor::ToSensorUpsert();
  out.kind = remote::SensorKind::SegmentationCamera;
  out.width = this->ImageWidth();
  out.height = this->ImageHeight();
  out.pixel_format = static_cast<uint32_t>(this->ImageFormat());
  out.hfov = this->HFOV().Radian();
  out.near_clip = this->NearClipPlane();
  out.far_clip = this->FarClipPlane();
  out.segmentation_type = static_cast<uint8_t>(this->type);
  out.output_mask = remote::kSensorOutSemanticId |
      (this->isColoredMap ? remote::kSensorOutRgb : 0u);
  return out;
}

remote::SensorTriggerItem RemoteSegmentationCamera::ToTriggerItem() const
{
  remote::SensorTriggerItem item = RemoteSensor::ToTriggerItem();
  item.width = this->ImageWidth();
  item.height = this->ImageHeight();
  item.output_mask = remote::kSensorOutSemanticId |
      (this->isColoredMap ? remote::kSensorOutRgb : 0u);
  return item;
}

void RemoteSegmentationCamera::ApplyBatchResult(
    const remote::SensorResultItem &_result)
{
  const uint32_t w = _result.width > 0 ? _result.width : this->ImageWidth();
  const uint32_t h = _result.height > 0 ? _result.height : this->ImageHeight();
  const size_t n = static_cast<size_t>(w) * h;

  if (!_result.rgb_data.empty())
  {
    this->segBuffer = _result.rgb_data;
  }
  else if (!_result.semantic_id_data.empty())
  {
    this->segBuffer.resize(n * 3u);
    for (size_t i = 0; i < n && i < _result.semantic_id_data.size(); ++i)
    {
      const uint32_t id = _result.semantic_id_data[i];
      this->segBuffer[i * 3 + 0] = static_cast<uint8_t>(id & 0xFFu);
      this->segBuffer[i * 3 + 1] = static_cast<uint8_t>((id >> 8) & 0xFFu);
      this->segBuffer[i * 3 + 2] = static_cast<uint8_t>((id >> 16) & 0xFFu);
    }
  }
  this->hasPendingBatchResult = true;
}

void RemoteSegmentationCamera::ApplyBatchResultMutable(
    remote::SensorResultItem &_result)
{
  if (!_result.rgb_data.empty())
  {
    this->segBuffer.swap(_result.rgb_data);
    this->hasPendingBatchResult = true;
    return;
  }
  this->ApplyBatchResult(_result);
}

//////////////////////////////////////////////////
// RemoteWideAngleCamera
//////////////////////////////////////////////////
RemoteWideAngleCamera::RemoteWideAngleCamera() = default;
RemoteWideAngleCamera::~RemoteWideAngleCamera() = default;

void RemoteWideAngleCamera::Init()
{
  BaseWideAngleCamera<RemoteSensor>::Init();
  auto baseRt = this->scene->CreateRenderTexture();
  this->wideTexture = std::dynamic_pointer_cast<RemoteRenderTexture>(baseRt);
  this->Reset();
  this->MarkSensorDirty();
}

RenderTargetPtr RemoteWideAngleCamera::RenderTarget() const
{
  return this->wideTexture;
}

void RemoteWideAngleCamera::Render()
{
  if (!this->hasPendingBatchResult && this->scene)
    this->scene->ExecuteSingleSensor(this);
}

void RemoteWideAngleCamera::PostRender()
{
  BaseWideAngleCamera<RemoteSensor>::PostRender();
  this->hasPendingBatchResult = false;
  if (this->newWideAngleFrame.ConnectionCount() == 0u)
    return;
  const unsigned int w = this->ImageWidth();
  const unsigned int h = this->ImageHeight();
  const unsigned int ch = PixelUtil::ChannelCount(this->ImageFormat());
  if (this->wideBuffer.size() < static_cast<size_t>(w) * h * ch)
    this->wideBuffer.assign(static_cast<size_t>(w) * h * ch, 0u);
  this->newWideAngleFrame(
      this->wideBuffer.data(), w, h, ch, PixelUtil::Name(this->ImageFormat()));
}

common::ConnectionPtr RemoteWideAngleCamera::ConnectNewWideAngleFrame(
    std::function<void(const unsigned char *, unsigned int, unsigned int,
    unsigned int, const std::string &)> _subscriber)
{
  return this->newWideAngleFrame.Connect(_subscriber);
}

remote::SensorUpsert RemoteWideAngleCamera::ToSensorUpsert() const
{
  remote::SensorUpsert out = RemoteSensor::ToSensorUpsert();
  out.kind = remote::SensorKind::WideAngleCamera;
  out.width = this->ImageWidth();
  out.height = this->ImageHeight();
  out.pixel_format = static_cast<uint32_t>(this->ImageFormat());
  out.hfov = this->HFOV().Radian();
  out.near_clip = this->NearClipPlane();
  out.far_clip = this->FarClipPlane();
  out.output_mask = remote::kSensorOutRgb;
  return out;
}

remote::SensorTriggerItem RemoteWideAngleCamera::ToTriggerItem() const
{
  remote::SensorTriggerItem item = RemoteSensor::ToTriggerItem();
  item.width = this->ImageWidth();
  item.height = this->ImageHeight();
  item.output_mask = remote::kSensorOutRgb;
  return item;
}

void RemoteWideAngleCamera::ApplyBatchResult(
    const remote::SensorResultItem &_result)
{
  this->wideBuffer = _result.rgb_data;
  if (this->wideTexture && !this->wideBuffer.empty())
  {
    this->wideTexture->SetPixelData(
        this->wideBuffer.data(), this->wideBuffer.size(),
        _result.width, _result.height, PF_R8G8B8);
  }
  this->hasPendingBatchResult = true;
}

void RemoteWideAngleCamera::ApplyBatchResultMutable(
    remote::SensorResultItem &_result)
{
  this->wideBuffer.swap(_result.rgb_data);
  if (this->wideTexture && !this->wideBuffer.empty())
  {
    this->wideTexture->SetPixelData(
        this->wideBuffer.data(), this->wideBuffer.size(),
        _result.width, _result.height, PF_R8G8B8);
  }
  this->hasPendingBatchResult = true;
}

//////////////////////////////////////////////////
// RemoteBoundingBoxCamera
//////////////////////////////////////////////////
RemoteBoundingBoxCamera::RemoteBoundingBoxCamera() = default;
RemoteBoundingBoxCamera::~RemoteBoundingBoxCamera() = default;

void RemoteBoundingBoxCamera::Init()
{
  BaseBoundingBoxCamera<RemoteSensor>::Init();
  auto baseRt = this->scene->CreateRenderTexture();
  this->bboxTexture = std::dynamic_pointer_cast<RemoteRenderTexture>(baseRt);
  this->Reset();
  this->MarkSensorDirty();
}

RenderTargetPtr RemoteBoundingBoxCamera::RenderTarget() const
{
  return this->bboxTexture;
}

void RemoteBoundingBoxCamera::Render()
{
}

void RemoteBoundingBoxCamera::PostRender()
{
  BaseBoundingBoxCamera<RemoteSensor>::PostRender();
  if (this->newBoundingBoxes.ConnectionCount() > 0u)
    this->newBoundingBoxes(this->boundingBoxes);
}

common::ConnectionPtr RemoteBoundingBoxCamera::ConnectNewBoundingBoxes(
    std::function<void(const std::vector<BoundingBox> &)> _subscriber)
{
  return this->newBoundingBoxes.Connect(_subscriber);
}

void RemoteBoundingBoxCamera::DrawBoundingBox(
    unsigned char *, const math::Color &, const BoundingBox &) const
{
}
