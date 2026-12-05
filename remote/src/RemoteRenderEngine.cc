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
#include <chrono>
#include <cstdlib>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#ifndef _WIN32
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

#ifndef _WIN32
  public: pid_t spawnedPid = -1;
#endif
};

namespace
{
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

//////////////////////////////////////////////////
bool RemoteRenderEngine::LoadImpl(
    const std::map<std::string, std::string> &_params)
{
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
        if (this->SpawnRendererProcess())
        {
          for (int attempt = 0; attempt < 25; ++attempt)
          {
            if (this->EnsureConnected(250))
              break;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
          }
        }
      }
    }
    else
    {
      gzwarn << "[gz-rendering-remote] Could not open Zenoh transport to ["
             << this->dataPtr->endpoint
             << "]; continuing in offline shadow-graph mode." << std::endl;
    }
  }
  return true;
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
  }
  gzmsg << "[gz-rendering-remote] Connected to [" << rep.backend_name
        << "] session=" << sess
        << " client_id=" << this->ClientId()
        << " role=" << this->RoleString()
        << " authoritative_present=" << (this->AuthoritativePresent() ? 1 : 0)
        << std::endl;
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
  // Notify external renderer so it garbage-collects gui/<client_id>/* cleanly
  if (this->dataPtr->connected.load(std::memory_order_acquire))
  {
    std::shared_ptr<remote::RemoteTransport> transport;
    std::string sess;
    {
      std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
      transport = this->dataPtr->transport;
      sess = this->dataPtr->session;
    }
    if (transport && transport->IsOpen())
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
  }

  BaseRenderEngine::Destroy();

  {
    std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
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
#ifdef _WIN32
  gzwarn << "[gz-rendering-remote] auto_spawn not yet implemented on Windows."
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
#ifndef _WIN32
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
