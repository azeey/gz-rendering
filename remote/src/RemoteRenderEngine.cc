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
#include <atomic>
#include <cctype>
#include <chrono>
#include <cstdlib>
#include <mutex>
#include <string>
#ifndef __EMSCRIPTEN__
  #include <thread>
#endif
#include <unordered_set>
#include <vector>

#if !defined(_WIN32) && !defined(__EMSCRIPTEN__)
  #include <csignal>
  #include <spawn.h>
  #include <sys/wait.h>
  #include <unistd.h>
  extern char **environ;
#endif

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>

#include "gz/rendering/GraphicsAPI.hh"
#include "gz/rendering/remote/RemoteRenderEngine.hh"
#include "gz/rendering/remote/RemoteScene.hh"
#include "gz/rendering/remote/RemoteStorage.hh"
#include "gz/rendering/remote/RemoteTransport.hh"

using namespace gz;
using namespace rendering;

class gz::rendering::RemoteRenderEnginePrivate
{
  public: RemoteSceneStorePtr scenes;
  public: std::shared_ptr<remote::RemoteTransport> transport;
  public: mutable std::mutex mtx;

  public: std::string endpoint;
  public: std::string session;
  public: std::string rolePref = "auto";
  public: remote::ClientRole role = remote::ClientRole::Standalone;
  public: std::string frameTransportPref = "auto";
  public: bool autoSpawn = false;
  public: std::string rendererBin = "gz_remote_ogre2_server";
  public: bool offline = false;
  public: uint64_t connectTimeoutMs = 500;

  public: std::atomic<bool> connected{false};
  public: std::atomic<bool> authoritativePresent{false};
  public: std::atomic<uint64_t> clientId{1};
  public: std::atomic<uint64_t> worldEpoch{1};
  public: std::atomic<uint64_t> capabilitiesMask{0};
  public: uint32_t negotiatedTransports = remote::kTransportShm;

  // Multi-worker sensor sharding connections (empty in single-worker or
  // OverlayClient mode).
  public: std::vector<std::string> sensorEndpoints;
  public: std::vector<std::shared_ptr<remote::SensorWorkerConnection>>
              sensorWorkers;

#if !defined(_WIN32) && !defined(__EMSCRIPTEN__)
  public: pid_t spawnedPid = -1;
#endif
};

namespace
{
  std::string TrimAscii(const std::string &_s)
  {
    size_t start = 0;
    while (start < _s.size() &&
           std::isspace(static_cast<unsigned char>(_s[start])))
    {
      ++start;
    }
    size_t end = _s.size();
    while (end > start &&
           std::isspace(static_cast<unsigned char>(_s[end - 1])))
    {
      --end;
    }
    return _s.substr(start, end - start);
  }

  std::vector<std::string> ParseEndpointList(const std::string &_csv)
  {
    std::vector<std::string> out;
    if (_csv.empty())
      return out;
    std::unordered_set<std::string> seen;
    size_t pos = 0;
    while (pos <= _csv.size())
    {
      const size_t comma = _csv.find(',', pos);
      const std::string tok = TrimAscii(
          comma == std::string::npos ? _csv.substr(pos)
                                     : _csv.substr(pos, comma - pos));
      if (!tok.empty() && seen.insert(tok).second)
        out.push_back(tok);
      if (comma == std::string::npos)
        break;
      pos = comma + 1;
    }
    return out;
  }

  std::string GetParamOrEnv(
      const std::map<std::string, std::string> &_params,
      const std::string &_key,
      const char *_envKey,
      const std::string &_defaultVal)
  {
    auto it = _params.find(_key);
    if (it != _params.end() && !it->second.empty())
      return it->second;
    if (_envKey)
    {
      if (const char *env = std::getenv(_envKey))
        if (env[0] != '\0')
          return std::string(env);
    }
    return _defaultVal;
  }

  bool ParseBool(const std::string &_v)
  {
    return _v == "1" || _v == "true" || _v == "TRUE" || _v == "yes";
  }

  remote::ClientRole ParseRole(const std::string &_role)
  {
    if (_role == "authoritative")
      return remote::ClientRole::Authoritative;
    if (_role == "overlay_client")
      return remote::ClientRole::OverlayClient;
    return remote::ClientRole::Standalone;
  }
}  // namespace

//////////////////////////////////////////////////
// RemoteRenderEnginePlugin
//////////////////////////////////////////////////
RemoteRenderEnginePlugin::RemoteRenderEnginePlugin() = default;
RemoteRenderEnginePlugin::~RemoteRenderEnginePlugin() = default;

std::string RemoteRenderEnginePlugin::Name() const
{
  return RemoteRenderEngine::Instance()->Name();
}

RenderEngine *RemoteRenderEnginePlugin::Engine() const
{
  return RemoteRenderEngine::Instance();
}

//////////////////////////////////////////////////
// RemoteRenderEngine
//////////////////////////////////////////////////
RemoteRenderEngine::RemoteRenderEngine()
  : dataPtr(std::make_unique<RemoteRenderEnginePrivate>())
{
}

RemoteRenderEngine::~RemoteRenderEngine()
{
  this->Destroy();
}

RemoteRenderEngine *RemoteRenderEngine::Instance()
{
  return common::SingletonT<RemoteRenderEngine>::Instance();
}

std::string RemoteRenderEngine::Name() const
{
  return "remote";
}

bool RemoteRenderEngine::IsEnabled() const
{
  return true;
}

rendering::GraphicsAPI RemoteRenderEngine::GraphicsAPI() const
{
  return GraphicsAPI::REMOTE;
}

std::string RemoteRenderEngine::Endpoint() const
{
  std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
  return this->dataPtr->endpoint;
}

std::string RemoteRenderEngine::SessionName() const
{
  std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
  return this->dataPtr->session;
}

std::string RemoteRenderEngine::RoleString() const
{
  std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
  switch (this->dataPtr->role)
  {
    case remote::ClientRole::Authoritative: return "authoritative";
    case remote::ClientRole::OverlayClient: return "overlay_client";
    case remote::ClientRole::Standalone:
    default:
      return "standalone";
  }
}

remote::ClientRole RemoteRenderEngine::Role() const
{
  std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
  return this->dataPtr->role;
}

std::string RemoteRenderEngine::FrameTransportPref() const
{
  std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
  return this->dataPtr->frameTransportPref;
}

uint32_t RemoteRenderEngine::PreferredTransportMask() const
{
  std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
  if (this->dataPtr->frameTransportPref == "video")
    return remote::kTransportVideo;
  if (this->dataPtr->frameTransportPref == "gpu_zerocopy")
    return remote::kTransportGpuZeroCopy | remote::kTransportShm;
  return remote::kTransportShm;
}

bool RemoteRenderEngine::IsConnected() const
{
  return this->dataPtr->connected.load(std::memory_order_acquire);
}

bool RemoteRenderEngine::AuthoritativePresent() const
{
  return this->dataPtr->authoritativePresent.load(std::memory_order_acquire);
}

uint64_t RemoteRenderEngine::ClientId() const
{
  return this->dataPtr->clientId.load(std::memory_order_acquire);
}

uint64_t RemoteRenderEngine::WorldEpoch() const
{
  return this->dataPtr->worldEpoch.load(std::memory_order_acquire);
}

uint64_t RemoteRenderEngine::CapabilitiesMask() const
{
  return this->dataPtr->capabilitiesMask.load(std::memory_order_acquire);
}

std::string RemoteRenderEngine::NamespacePrefix() const
{
  if (this->Role() == remote::ClientRole::Authoritative)
    return "world";
  return "gui/" + std::to_string(this->ClientId());
}

std::shared_ptr<remote::RemoteTransport> RemoteRenderEngine::Transport() const
{
  std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
  return this->dataPtr->transport;
}

std::vector<std::string> RemoteRenderEngine::SensorEndpoints() const
{
  std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
  return this->dataPtr->sensorEndpoints;
}

bool RemoteRenderEngine::HasSensorWorkers() const
{
  std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
  return !this->dataPtr->sensorWorkers.empty();
}

size_t RemoteRenderEngine::SensorWorkerCount() const
{
  std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
  return this->dataPtr->sensorWorkers.size();
}

std::vector<std::shared_ptr<remote::SensorWorkerConnection>>
RemoteRenderEngine::SensorWorkers() const
{
  std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
  return this->dataPtr->sensorWorkers;
}

//////////////////////////////////////////////////
bool RemoteRenderEngine::LoadImpl(
    const std::map<std::string, std::string> &_params)
{
  this->CloseSensorWorkers();

  {
    std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
    this->dataPtr->endpoint = GetParamOrEnv(
        _params, "endpoint", "GZ_RENDERING_REMOTE_ENDPOINT",
        remote::DefaultEndpoint());
    this->dataPtr->session = GetParamOrEnv(
        _params, "session", "GZ_RENDERING_REMOTE_SESSION",
        remote::DefaultSessionName());
    this->dataPtr->rolePref = GetParamOrEnv(
        _params, "role", "GZ_RENDERING_REMOTE_ROLE", "auto");
    this->dataPtr->role = ParseRole(this->dataPtr->rolePref);
    this->dataPtr->frameTransportPref = GetParamOrEnv(
        _params, "frame_transport", "GZ_RENDERING_REMOTE_TRANSPORT", "auto");
    this->dataPtr->autoSpawn = ParseBool(GetParamOrEnv(
        _params, "auto_spawn", "GZ_RENDERING_REMOTE_AUTO_SPAWN", "false"));
    this->dataPtr->rendererBin = GetParamOrEnv(
        _params, "renderer_bin", "GZ_RENDERING_REMOTE_RENDERER_BIN",
        "gz_remote_ogre2_server");
    this->dataPtr->offline = ParseBool(GetParamOrEnv(
        _params, "offline", "GZ_RENDERING_REMOTE_OFFLINE", "false"));

    // Parse sensor_endpoints from explicit param, or from env var fallback
    // ONLY when not launched as a GUI MinimalScene window ("winID" param) so
    // GUI processes inheriting GZ_RENDERING_REMOTE_SENSOR_ENDPOINTS never
    // connect to sensor workers.
    std::string sensorEndpointsCsv;
    auto seIt = _params.find("sensor_endpoints");
    if (seIt != _params.end() && !seIt->second.empty())
    {
      sensorEndpointsCsv = seIt->second;
    }
    else if (_params.find("winID") == _params.end())
    {
      if (const char *env = std::getenv("GZ_RENDERING_REMOTE_SENSOR_ENDPOINTS"))
      {
        if (env[0] != '\0')
          sensorEndpointsCsv = env;
      }
    }
    this->dataPtr->sensorEndpoints = ParseEndpointList(sensorEndpointsCsv);
    if (this->dataPtr->role == remote::ClientRole::OverlayClient)
      this->dataPtr->sensorEndpoints.clear();

    const std::string toStr = GetParamOrEnv(
        _params, "connect_timeout_ms", "GZ_RENDERING_REMOTE_TIMEOUT_MS", "500");
    try
    {
      this->dataPtr->connectTimeoutMs = std::stoull(toStr);
    }
    catch (...)
    {
      this->dataPtr->connectTimeoutMs = 500;
    }

    this->dataPtr->connected.store(false, std::memory_order_release);
    this->dataPtr->authoritativePresent.store(false, std::memory_order_release);
    this->dataPtr->clientId.store(1, std::memory_order_release);
    this->dataPtr->worldEpoch.store(1, std::memory_order_release);
  }

  if (!this->dataPtr->offline)
  {
    auto transport = std::make_shared<remote::RemoteTransport>();
    if (transport->Open(this->dataPtr->endpoint, /*_listenMode=*/false))
    {
      {
        std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
        this->dataPtr->transport = transport;
      }
      if (!this->EnsureConnected(this->dataPtr->connectTimeoutMs) &&
          this->dataPtr->autoSpawn)
      {
#ifndef __EMSCRIPTEN__
        if (this->SpawnRendererProcess())
        {
          for (int attempt = 0; attempt < 25; ++attempt)
          {
            if (this->EnsureConnected(250))
              break;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
          }
        }
#endif
      }
    }
    else
    {
      gzwarn << "[gz-rendering-remote] Could not open Zenoh transport to ["
             << this->dataPtr->endpoint
             << "]; continuing in offline shadow-graph mode." << std::endl;
    }

    // Initialize sensor workers if configured and NOT an OverlayClient.
    // If rolePref == "auto" and primary wasn't reachable yet, wait until
    // EnsureConnected() resolves whether we're OverlayClient or Standalone.
    bool shouldInitWorkers = false;
    {
      std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
      if (this->dataPtr->role == remote::ClientRole::OverlayClient)
      {
        if (!this->dataPtr->sensorEndpoints.empty())
        {
          gzdbg << "[gz-rendering-remote] Ignoring sensor_endpoints in "
                << "overlay_client role; staying attached to primary GUI "
                << "renderer [" << this->dataPtr->endpoint << "]." << std::endl;
          this->dataPtr->sensorEndpoints.clear();
        }
      }
      else if (!this->dataPtr->sensorEndpoints.empty() &&
               this->dataPtr->sensorWorkers.empty() &&
               (this->dataPtr->rolePref != "auto" ||
                this->dataPtr->connected.load(std::memory_order_acquire)))
      {
        shouldInitWorkers = true;
      }
    }
    if (shouldInitWorkers)
      this->InitSensorWorkers();
  }
  return true;
}

//////////////////////////////////////////////////
void RemoteRenderEngine::InitSensorWorkers()
{
  std::vector<std::string> endpoints;
  std::string primaryEp;
  std::shared_ptr<remote::RemoteTransport> primaryTransport;
  uint64_t timeoutMs = 500;
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
    if (this->dataPtr->offline ||
        this->dataPtr->role == remote::ClientRole::OverlayClient ||
        this->dataPtr->sensorEndpoints.empty() ||
        !this->dataPtr->sensorWorkers.empty())
    {
      return;
    }
    endpoints = this->dataPtr->sensorEndpoints;
    primaryEp = this->dataPtr->endpoint;
    primaryTransport = this->dataPtr->transport;
    timeoutMs = this->dataPtr->connectTimeoutMs;
  }

  std::vector<std::shared_ptr<remote::SensorWorkerConnection>> workers;
  workers.reserve(endpoints.size());
  for (size_t i = 0; i < endpoints.size(); ++i)
  {
    auto w = std::make_shared<remote::SensorWorkerConnection>();
    w->worker_index = i;
    w->endpoint = endpoints[i];
    if (endpoints[i] == primaryEp)
    {
      w->is_primary = true;
      w->transport = primaryTransport;
      w->connected.store(
          this->dataPtr->connected.load(std::memory_order_acquire),
          std::memory_order_release);
      w->client_id.store(this->ClientId(), std::memory_order_release);
      w->world_epoch.store(this->WorldEpoch(), std::memory_order_release);
      w->capabilities_mask.store(
          this->CapabilitiesMask(), std::memory_order_release);
    }
    else
    {
      w->is_primary = false;
      auto wt = std::make_shared<remote::RemoteTransport>();
      if (wt->Open(endpoints[i], /*_listenMode=*/false))
      {
        w->transport = std::move(wt);
      }
      else
      {
        gzwarn << "[gz-rendering-remote] Could not open sensor worker[" << i
               << "] Zenoh transport to [" << endpoints[i] << "]."
               << std::endl;
      }
    }
    workers.push_back(std::move(w));
  }

  {
    std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
    if (this->dataPtr->role == remote::ClientRole::OverlayClient ||
        !this->dataPtr->sensorWorkers.empty())
    {
      // Close any transports we opened if role changed concurrently
      for (auto &w : workers)
      {
        if (w && !w->is_primary && w->transport)
          w->transport->Close();
      }
      return;
    }
    this->dataPtr->sensorWorkers = std::move(workers);
  }

  this->EnsureSensorWorkersConnected(timeoutMs);
}

//////////////////////////////////////////////////
void RemoteRenderEngine::CloseSensorWorkers()
{
  std::vector<std::shared_ptr<remote::SensorWorkerConnection>> workers;
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
    workers.swap(this->dataPtr->sensorWorkers);
  }
  for (auto &w : workers)
  {
    if (!w)
      continue;
    if (!w->is_primary && w->transport)
    {
      w->transport->Close();
      w->transport.reset();
    }
    w->connected.store(false, std::memory_order_release);
  }
}

//////////////////////////////////////////////////
bool RemoteRenderEngine::EnsureSensorWorkersConnected(uint64_t _timeoutMs)
{
  if (this->dataPtr->offline)
    return false;

  std::vector<std::shared_ptr<remote::SensorWorkerConnection>> workers;
  std::string sess;
  const uint32_t prefMask = this->PreferredTransportMask();
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
    workers = this->dataPtr->sensorWorkers;
    sess = this->dataPtr->session;
  }
  if (workers.empty())
    return true;

  std::vector<std::shared_ptr<remote::SensorWorkerConnection>> pendingExtra;
  bool allConnected = true;

  for (auto &w : workers)
  {
    if (!w)
      continue;
    if (w->is_primary)
    {
      const bool ok = this->EnsureConnected(_timeoutMs);
      w->connected.store(ok, std::memory_order_release);
      if (ok)
      {
        w->client_id.store(this->ClientId(), std::memory_order_release);
        w->world_epoch.store(this->WorldEpoch(), std::memory_order_release);
        w->capabilities_mask.store(
            this->CapabilitiesMask(), std::memory_order_release);
        if (!w->transport)
          w->transport = this->Transport();
      }
      else
      {
        allConnected = false;
      }
    }
    else if (!w->connected.load(std::memory_order_acquire))
    {
      pendingExtra.push_back(w);
    }
  }

  auto handshakeOne =
      [&sess, prefMask, _timeoutMs](
          const std::shared_ptr<remote::SensorWorkerConnection> &_w) -> bool
  {
    if (!_w)
      return false;
    if (!_w->transport || !_w->transport->IsOpen())
    {
      auto wt = std::make_shared<remote::RemoteTransport>();
      if (!wt->Open(_w->endpoint, /*_listenMode=*/false))
        return false;
      _w->transport = std::move(wt);
    }

    remote::HandshakeRequest req;
    req.protocol_version = remote::kProtocolVersion;
    req.role = remote::ClientRole::Authoritative;
    req.supported_transports = prefMask;
    req.client_name =
        "gz-rendering-remote-worker-" + std::to_string(_w->worker_index);

    remote::HandshakeReply rep;
    if (!_w->transport->CallHandshake(sess, req, rep, _timeoutMs) ||
        !rep.accepted)
    {
      gzwarn << "[gz-rendering-remote] Handshake failed for sensor worker["
             << _w->worker_index << "] endpoint=" << _w->endpoint << std::endl;
      return false;
    }

    _w->client_id.store(
        rep.client_id != 0 ? rep.client_id : 1, std::memory_order_release);
    _w->world_epoch.store(
        rep.world_epoch != 0 ? rep.world_epoch : 1, std::memory_order_release);
    _w->capabilities_mask.store(
        rep.capabilities_mask, std::memory_order_release);
    _w->connected.store(true, std::memory_order_release);
    gzmsg << "[gz-rendering-remote] Connected sensor worker["
          << _w->worker_index << "] to [" << rep.backend_name
          << "] endpoint=" << _w->endpoint
          << " session=" << sess
          << " client_id=" << _w->client_id.load(std::memory_order_acquire)
          << std::endl;
    return true;
  };

  if (pendingExtra.size() == 1u)
  {
    if (!handshakeOne(pendingExtra[0]))
      allConnected = false;
  }
  else if (pendingExtra.size() > 1u)
  {
#ifdef __EMSCRIPTEN__
    for (const auto &w : pendingExtra)
    {
      if (!handshakeOne(w))
        allConnected = false;
    }
#else
    std::vector<std::atomic<bool>> results(pendingExtra.size());
    std::vector<std::thread> threads;
    threads.reserve(pendingExtra.size());
    for (size_t i = 0; i < pendingExtra.size(); ++i)
    {
      results[i].store(false, std::memory_order_relaxed);
      threads.emplace_back([&, i]()
      {
        results[i].store(handshakeOne(pendingExtra[i]), std::memory_order_release);
      });
    }
    for (auto &t : threads)
    {
      if (t.joinable())
        t.join();
    }
    for (size_t i = 0; i < results.size(); ++i)
    {
      if (!results[i].load(std::memory_order_acquire))
        allConnected = false;
    }
#endif
  }

  return allConnected;
}

//////////////////////////////////////////////////
bool RemoteRenderEngine::EnsureConnected(uint64_t _timeoutMs)
{
  if (this->dataPtr->connected.load(std::memory_order_acquire))
    return true;
  if (this->dataPtr->offline)
    return false;

  std::shared_ptr<remote::RemoteTransport> transport;
  std::string sess;
  remote::HandshakeRequest req;
  const uint32_t prefMask = this->PreferredTransportMask();
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
    transport = this->dataPtr->transport;
    sess = this->dataPtr->session;
    req.protocol_version = remote::kProtocolVersion;
    req.role = this->dataPtr->role;
    req.supported_transports = prefMask;
    req.client_name = "gz-rendering-remote";
  }
  if (!transport || !transport->IsOpen())
    return false;

  remote::HandshakeReply rep;
  if (!transport->CallHandshake(sess, req, rep, _timeoutMs) || !rep.accepted)
    return false;

  bool shouldInitWorkers = false;
  bool resolvedOverlay = false;
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
    this->dataPtr->clientId.store(
        rep.client_id != 0 ? rep.client_id : 1, std::memory_order_release);
    this->dataPtr->worldEpoch.store(
        rep.world_epoch != 0 ? rep.world_epoch : 1, std::memory_order_release);
    this->dataPtr->capabilitiesMask.store(
        rep.capabilities_mask, std::memory_order_release);
    this->dataPtr->authoritativePresent.store(
        rep.authoritative_present != 0, std::memory_order_release);
    this->dataPtr->negotiatedTransports = rep.supported_transports;
    if (this->dataPtr->rolePref == "auto")
    {
      this->dataPtr->role = (rep.authoritative_present != 0)
          ? remote::ClientRole::OverlayClient
          : remote::ClientRole::Standalone;
    }
    this->dataPtr->connected.store(true, std::memory_order_release);

    if (this->dataPtr->role == remote::ClientRole::OverlayClient)
    {
      this->dataPtr->sensorEndpoints.clear();
      resolvedOverlay = !this->dataPtr->sensorWorkers.empty();
    }
    else
    {
      // Sync primary worker metadata if already constructed
      for (auto &w : this->dataPtr->sensorWorkers)
      {
        if (w && w->is_primary)
        {
          w->connected.store(true, std::memory_order_release);
          w->client_id.store(
              this->dataPtr->clientId.load(std::memory_order_acquire),
              std::memory_order_release);
          w->world_epoch.store(
              this->dataPtr->worldEpoch.load(std::memory_order_acquire),
              std::memory_order_release);
          w->capabilities_mask.store(
              this->dataPtr->capabilitiesMask.load(std::memory_order_acquire),
              std::memory_order_release);
          if (!w->transport)
            w->transport = this->dataPtr->transport;
        }
      }
      if (!this->dataPtr->sensorEndpoints.empty() &&
          this->dataPtr->sensorWorkers.empty())
      {
        shouldInitWorkers = true;
      }
    }
  }
  gzmsg << "[gz-rendering-remote] Connected to [" << rep.backend_name
        << "] session=" << sess
        << " client_id=" << this->ClientId()
        << " role=" << this->RoleString()
        << " authoritative_present=" << (this->AuthoritativePresent() ? 1 : 0)
        << std::endl;
  if (resolvedOverlay)
    this->CloseSensorWorkers();
  else if (shouldInitWorkers)
    this->InitSensorWorkers();
  return true;
}

//////////////////////////////////////////////////
bool RemoteRenderEngine::InitImpl()
{
  this->dataPtr->scenes = std::make_shared<RemoteSceneStore>();
  return true;
}

//////////////////////////////////////////////////
ScenePtr RemoteRenderEngine::CreateSceneImpl(
    unsigned int _id, const std::string &_name)
{
  auto scene = RemoteScenePtr(new RemoteScene(_id, _name));
  if (this->dataPtr->scenes)
    this->dataPtr->scenes->Add(scene);
  return scene;
}

//////////////////////////////////////////////////
SceneStorePtr RemoteRenderEngine::Scenes() const
{
  return this->dataPtr->scenes;
}

//////////////////////////////////////////////////
void RemoteRenderEngine::Destroy()
{
  // Notify external renderer(s) so they garbage-collect client state cleanly
  std::shared_ptr<remote::RemoteTransport> transport;
  std::vector<std::shared_ptr<remote::SensorWorkerConnection>> workers;
  std::string sess;
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
    transport = this->dataPtr->transport;
    workers = this->dataPtr->sensorWorkers;
    sess = this->dataPtr->session;
  }

  if (this->dataPtr->connected.load(std::memory_order_acquire) &&
      transport && transport->IsOpen())
  {
    auto pub = transport->DeclarePublisher(
        remote::topics::ClientDisconnectPub(sess), true);
    if (pub)
    {
      remote::ClientDisconnect msg;
      msg.client_id = this->ClientId();
      msg.namespace_prefix = this->NamespacePrefix();
      pub->Publish(remote::Encode(msg), false);
    }
  }

  for (const auto &w : workers)
  {
    if (!w || w->is_primary || !w->connected.load(std::memory_order_acquire) ||
        !w->transport || !w->transport->IsOpen())
    {
      continue;
    }
    auto pub = w->transport->DeclarePublisher(
        remote::topics::ClientDisconnectPub(sess), true);
    if (pub)
    {
      remote::ClientDisconnect msg;
      msg.client_id = w->client_id.load(std::memory_order_acquire);
      msg.namespace_prefix = "world";
      pub->Publish(remote::Encode(msg), false);
    }
  }

  BaseRenderEngine::Destroy();

  this->CloseSensorWorkers();

  {
    std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
    this->dataPtr->sensorEndpoints.clear();
    if (this->dataPtr->transport)
    {
      this->dataPtr->transport->Close();
      this->dataPtr->transport.reset();
    }
    this->dataPtr->connected.store(false, std::memory_order_release);
  }

  this->StopRendererProcess();
}

//////////////////////////////////////////////////
bool RemoteRenderEngine::SpawnRendererProcess()
{
#if defined(_WIN32) || defined(__EMSCRIPTEN__)
  gzwarn << "[gz-rendering-remote] auto_spawn not supported on this platform."
         << std::endl;
  return false;
#else
  std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
  if (this->dataPtr->spawnedPid > 0)
    return true;
  if (this->dataPtr->rendererBin.empty())
    return false;

  std::vector<std::string> args = {
      this->dataPtr->rendererBin,
      "--session", this->dataPtr->session,
      "--endpoint", this->dataPtr->endpoint};
  std::vector<char *> argv;
  argv.reserve(args.size() + 1);
  for (auto &a : args)
    argv.push_back(a.data());
  argv.push_back(nullptr);

  pid_t pid = -1;
  int rc = posix_spawnp(
      &pid, this->dataPtr->rendererBin.c_str(),
      nullptr, nullptr, argv.data(), environ);
  if (rc != 0)
  {
    gzerr << "[gz-rendering-remote] Failed to auto-spawn ["
          << this->dataPtr->rendererBin << "] rc=" << rc << std::endl;
    return false;
  }
  this->dataPtr->spawnedPid = pid;
  gzmsg << "[gz-rendering-remote] Auto-spawned [" << this->dataPtr->rendererBin
        << "] pid=" << pid << std::endl;
  return true;
#endif
}

//////////////////////////////////////////////////
void RemoteRenderEngine::StopRendererProcess()
{
#if !defined(_WIN32) && !defined(__EMSCRIPTEN__)
  std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
  if (this->dataPtr->spawnedPid > 0)
  {
    kill(this->dataPtr->spawnedPid, SIGTERM);
    int status = 0;
    waitpid(this->dataPtr->spawnedPid, &status, WNOHANG);
    this->dataPtr->spawnedPid = -1;
  }
#endif
}

// Register this plugin
GZ_ADD_PLUGIN(rendering::RemoteRenderEnginePlugin,
              rendering::RenderEnginePlugin)
GZ_ADD_PLUGIN_ALIAS(rendering::RemoteRenderEnginePlugin,
                    "gz::rendering::remote::Plugin")
