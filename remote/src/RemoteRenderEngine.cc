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
#include <cctype>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#ifndef __EMSCRIPTEN__
  #include <thread>
#endif
#include <unordered_map>
#include <unordered_set>
#include <vector>

#if !defined(_WIN32) && !defined(__EMSCRIPTEN__)
  #include <csignal>
  #include <dlfcn.h>
  #include <spawn.h>
  #include <sys/wait.h>
  #include <unistd.h>
  extern char **environ;
#endif

#include <gz/common/Console.hh>
#include <gz/plugin/Register.hh>

#include "gz/rendering/GraphicsAPI.hh"
#include "gz/rendering/InstallationDirectories.hh"
#include "gz/rendering/remote/EmbeddedBackendApi.h"
#include "gz/rendering/remote/InProcBus.hh"
#include "gz/rendering/remote/RemoteRenderEngine.hh"
#include "gz/rendering/remote/RemoteRenderPass.hh"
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

  // Embedded headless backend configuration & active in-process instances
  public: std::string embeddedBackend;
  public: std::string embeddedBackendLib;
  public: std::string embeddedQuality = "high";
  public: uint32_t embeddedSensorWorkers = 0;
  public: std::string embeddedSensorQuality;
  public: std::string embeddedExternalEndpoint;
  public: std::string embeddedEnvMap;
  public: std::string embeddedIblIntensity;
  public: std::string embeddedExposureEv;
  public: std::optional<bool> embeddedGi;
  public: std::optional<bool> embeddedBloom;
  public: std::string embeddedTonemapLut;
  public: bool embeddedNoDefaultIbl = false;
  public: std::string embeddedMaterialsDir;
  public: bool embeddedVerbose = false;

  public: const gz_embedded_renderer_v1_t *embeddedApi = nullptr;
  public: void *embeddedPrimaryHandle = nullptr;
  public: std::vector<void *> embeddedWorkerHandles;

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

  std::string ToLowerAscii(std::string _s)
  {
    std::transform(_s.begin(), _s.end(), _s.begin(),
        [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return _s;
  }

  std::string EscapeJson(const std::string &_s)
  {
    std::string out;
    out.reserve(_s.size() + 8u);
    for (unsigned char c : _s)
    {
      switch (c)
      {
        case '"':  out += "\\\""; break;
        case '\\': out += "\\\\"; break;
        case '\b': out += "\\b";  break;
        case '\f': out += "\\f";  break;
        case '\n': out += "\\n";  break;
        case '\r': out += "\\r";  break;
        case '\t': out += "\\t";  break;
        default:
          if (c < 0x20u)
          {
            char buf[8];
            std::snprintf(buf, sizeof(buf), "\\u%04x", c);
            out += buf;
          }
          else
          {
            out.push_back(static_cast<char>(c));
          }
          break;
      }
    }
    return out;
  }

  bool TryParseDouble(const std::string &_s, double &_out)
  {
    if (_s.empty())
      return false;
    try
    {
      size_t idx = 0;
      const double v = std::stod(_s, &idx);
      if (idx == _s.size())
      {
        _out = v;
        return true;
      }
    }
    catch (...)
    {
    }
    return false;
  }

  std::string BuildEmbeddedConfigJson(
      const std::string &_session,
      const std::string &_endpoint,
      const std::string &_quality,
      bool _isSensorWorker,
      uint32_t _workerIndex,
      const std::string &_envMap,
      const std::string &_iblIntensityStr,
      const std::string &_exposureEvStr,
      std::optional<bool> _gi,
      std::optional<bool> _bloom,
      const std::string &_tonemapLut,
      bool _noDefaultIbl,
      const std::string &_materialsDir,
      const std::string &_viewportTransport,
      bool _verbose)
  {
    std::ostringstream oss;
    oss << "{"
        << "\"session\":\"" << EscapeJson(_session) << "\","
        << "\"endpoint\":\"" << EscapeJson(_endpoint) << "\","
        << "\"quality\":\"" << EscapeJson(_quality) << "\","
        << "\"is_sensor_worker\":" << (_isSensorWorker ? "true" : "false") << ","
        << "\"worker_index\":" << _workerIndex << ","
        << "\"env_map\":\"" << EscapeJson(_envMap) << "\",";
    double iblVal = 0.0;
    if (TryParseDouble(_iblIntensityStr, iblVal))
      oss << "\"ibl_intensity\":" << iblVal << ",";
    double expVal = 0.0;
    if (TryParseDouble(_exposureEvStr, expVal))
      oss << "\"exposure_ev\":" << expVal << ",";
    if (_gi.has_value())
      oss << "\"gi\":" << (*_gi ? "true" : "false") << ",";
    if (_bloom.has_value())
      oss << "\"bloom\":" << (*_bloom ? "true" : "false") << ",";
    if (!_tonemapLut.empty())
      oss << "\"tonemap_lut\":\"" << EscapeJson(_tonemapLut) << "\",";
    oss << "\"no_default_ibl\":" << (_noDefaultIbl ? "true" : "false") << ","
        << "\"materials_dir\":\"" << EscapeJson(_materialsDir) << "\","
        << "\"viewport_transport\":\"" << EscapeJson(_viewportTransport) << "\","
        << "\"verbose\":" << (_verbose ? "true" : "false")
        << "}";
    return oss.str();
  }

#if !defined(_WIN32) && !defined(__EMSCRIPTEN__)
  /// \brief Process-wide cache of dlopen'd embedded backend plugin libraries
  /// (never dlclose'd so macOS Objective-C / Rust TLS runtimes remain safe
  /// across engine unload/reload cycles).
  const gz_embedded_renderer_v1_t *LoadEmbeddedBackendPlugin(
      const std::string &_backendName,
      const std::string &_explicitLibPath,
      std::string &_resolvedPathOut)
  {
    static std::mutex cacheMtx;
    static std::unordered_map<std::string, const gz_embedded_renderer_v1_t *>
        apiCache;

    const std::string lower = ToLowerAscii(TrimAscii(_backendName));
#ifdef __APPLE__
    const std::string ext = ".dylib";
#else
    const std::string ext = ".so";
#endif

    std::vector<std::string> libNames;
    if (lower == "filament")
    {
      libNames.push_back("libgz_embedded_filament" + ext);
    }
    else if (lower == "bevy")
    {
      libNames.push_back("libgz_bevy_renderer" + ext);
      libNames.push_back("libgz_embedded_bevy" + ext);
    }
    else if (!lower.empty())
    {
      libNames.push_back("libgz_embedded_" + lower + ext);
      libNames.push_back("lib" + lower + ext);
    }

    std::vector<std::string> candidates;
    if (!_explicitLibPath.empty())
      candidates.push_back(_explicitLibPath);

    std::vector<std::filesystem::path> searchDirs;
    const std::string installPrefix = gz::rendering::getInstallPrefix();
    if (!installPrefix.empty())
    {
      std::filesystem::path ip(installPrefix);
      searchDirs.push_back(ip / "lib");
      const std::filesystem::path wsRoot = ip.parent_path();
      if (!wsRoot.empty())
      {
        searchDirs.push_back(
            wsRoot / "build" / "gz-sim" / "external_renderer" /
            "filament_renderer");
        searchDirs.push_back(
            wsRoot / "build" / "gz-sim" / "external_renderer");
        searchDirs.push_back(
            wsRoot / "src" / "gz-sim" / "external_renderer" /
            "bevy_renderer" / "target" / "release");
        searchDirs.push_back(
            wsRoot / "src" / "gz-sim" / "external_renderer" /
            "bevy_renderer" / "target" / "debug");
      }
    }
    searchDirs.push_back(
        std::filesystem::path("build") / "gz-sim" / "external_renderer" /
        "filament_renderer");
    searchDirs.push_back(
        std::filesystem::path("src") / "gz-sim" / "external_renderer" /
        "bevy_renderer" / "target" / "release");

    for (const auto &dir : searchDirs)
    {
      for (const auto &name : libNames)
      {
        const std::filesystem::path p = dir / name;
        std::error_code ec;
        if (std::filesystem::exists(p, ec))
          candidates.push_back(p.string());
      }
    }
    // Finally try bare filenames so DYLD_LIBRARY_PATH / LD_LIBRARY_PATH work.
    for (const auto &name : libNames)
      candidates.push_back(name);

    std::lock_guard<std::mutex> lk(cacheMtx);
    std::string lastDlErr;
    for (const auto &cand : candidates)
    {
      auto cit = apiCache.find(cand);
      if (cit != apiCache.end() && cit->second)
      {
        _resolvedPathOut = cand;
        return cit->second;
      }

      void *handle = dlopen(cand.c_str(), RTLD_NOW | RTLD_LOCAL);
      if (!handle)
      {
        if (const char *err = dlerror())
          lastDlErr = err;
        continue;
      }

      void *sym = dlsym(handle, GZ_EMBEDDED_RENDERER_GET_API_SYMBOL);
      if (!sym)
      {
        if (const char *err = dlerror())
          lastDlErr = err;
        gzwarn << "[gz-rendering-remote] Loaded [" << cand
               << "] but symbol '" << GZ_EMBEDDED_RENDERER_GET_API_SYMBOL
               << "' was not found." << std::endl;
        continue;
      }

      gz_embedded_renderer_get_api_fn_t getApi = nullptr;
      std::memcpy(&getApi, &sym, sizeof(getApi));
      const gz_embedded_renderer_v1_t *api = getApi ? getApi() : nullptr;
      if (!api || api->abi_version != GZ_EMBEDDED_RENDERER_ABI_VERSION ||
          !api->start || !api->stop)
      {
        gzerr << "[gz-rendering-remote] Embedded backend [" << cand
              << "] returned invalid ABI descriptor." << std::endl;
        continue;
      }
      apiCache[cand] = api;
      _resolvedPathOut = cand;
      return api;
    }

    gzerr << "[gz-rendering-remote] Failed to locate embedded backend library "
          << "for [" << _backendName << "]"
          << (_explicitLibPath.empty() ? "" : (" (lib=" + _explicitLibPath + ")"))
          << ". Last dlerror: " << (lastDlErr.empty() ? "none" : lastDlErr)
          << std::endl;
    return nullptr;
  }
#endif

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
    const std::string s = ToLowerAscii(TrimAscii(_v));
    return s == "1" || s == "true" || s == "yes" || s == "on";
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
  RegisterRemoteRenderPasses(this->renderPassSystem);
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

std::string RemoteRenderEngine::EmbeddedBackendName() const
{
  std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
  return this->dataPtr->embeddedBackend;
}

bool RemoteRenderEngine::HasEmbeddedBackends() const
{
  std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
  return this->dataPtr->embeddedPrimaryHandle != nullptr ||
         !this->dataPtr->embeddedWorkerHandles.empty();
}

//////////////////////////////////////////////////
bool RemoteRenderEngine::LoadImpl(
    const std::map<std::string, std::string> &_params)
{
  this->CloseSensorWorkers();
  this->StopEmbeddedBackends();

  bool shouldStartEmbedded = false;
  bool shouldProbeExternalFirst = false;
  uint64_t probeTimeoutMs = 1200;
  std::string probeExternalEp;
  std::string probeSession;
  std::string clientConnectEndpoint;
  const bool hasWinId = (_params.find("winID") != _params.end());
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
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

    // Embedded headless renderer backend settings
    this->dataPtr->embeddedBackend = ToLowerAscii(TrimAscii(GetParamOrEnv(
        _params, "embedded_backend", "GZ_RENDERING_EMBEDDED_BACKEND", "")));
    this->dataPtr->embeddedBackendLib = TrimAscii(GetParamOrEnv(
        _params, "embedded_backend_lib", "GZ_RENDERING_EMBEDDED_BACKEND_LIB",
        ""));
    this->dataPtr->embeddedQuality = ToLowerAscii(TrimAscii(GetParamOrEnv(
        _params, "embedded_quality", "GZ_RENDERING_EMBEDDED_QUALITY", "high")));
    this->dataPtr->embeddedSensorQuality = ToLowerAscii(TrimAscii(GetParamOrEnv(
        _params, "embedded_sensor_quality",
        "GZ_RENDERING_EMBEDDED_SENSOR_QUALITY",
        this->dataPtr->embeddedQuality)));
    this->dataPtr->embeddedExternalEndpoint = TrimAscii(GetParamOrEnv(
        _params, "embedded_external_endpoint",
        "GZ_RENDERING_EMBEDDED_EXTERNAL_ENDPOINT", ""));
    this->dataPtr->embeddedEnvMap = GetParamOrEnv(
        _params, "embedded_env_map", "GZ_RENDERING_EMBEDDED_ENV_MAP", "");
    this->dataPtr->embeddedIblIntensity = TrimAscii(GetParamOrEnv(
        _params, "embedded_ibl_intensity",
        "GZ_RENDERING_EMBEDDED_IBL_INTENSITY", ""));
    this->dataPtr->embeddedExposureEv = TrimAscii(GetParamOrEnv(
        _params, "embedded_exposure_ev",
        "GZ_RENDERING_EMBEDDED_EXPOSURE_EV", ""));
    const std::string giStr = TrimAscii(GetParamOrEnv(
        _params, "embedded_gi", "GZ_RENDERING_EMBEDDED_GI", ""));
    if (!giStr.empty())
      this->dataPtr->embeddedGi = ParseBool(giStr);
    else
      this->dataPtr->embeddedGi.reset();

    const std::string bloomStr = TrimAscii(GetParamOrEnv(
        _params, "embedded_bloom", "GZ_RENDERING_EMBEDDED_BLOOM", ""));
    if (!bloomStr.empty())
      this->dataPtr->embeddedBloom = ParseBool(bloomStr);
    else
      this->dataPtr->embeddedBloom.reset();
    this->dataPtr->embeddedTonemapLut = TrimAscii(GetParamOrEnv(
        _params, "embedded_tonemap_lut", "GZ_RENDERING_EMBEDDED_TONEMAP_LUT",
        ""));
    this->dataPtr->embeddedNoDefaultIbl = ParseBool(GetParamOrEnv(
        _params, "embedded_no_default_ibl",
        "GZ_RENDERING_EMBEDDED_NO_DEFAULT_IBL", "false"));
    this->dataPtr->embeddedMaterialsDir = GetParamOrEnv(
        _params, "embedded_materials_dir",
        "GZ_RENDERING_EMBEDDED_MATERIALS_DIR", "");
    this->dataPtr->embeddedVerbose = ParseBool(GetParamOrEnv(
        _params, "embedded_verbose", "GZ_RENDERING_EMBEDDED_VERBOSE", "false"));

    // Only read GZ_RENDERING_EMBEDDED_SENSOR_WORKERS from env when NOT launched
    // as a GUI MinimalScene window ("winID" param) so child GUI processes
    // inheriting env vars never spawn N unused GPU sensor worker engines.
    std::string swStr = "0";
    auto swIt = _params.find("embedded_sensor_workers");
    if (swIt != _params.end() && !swIt->second.empty())
    {
      swStr = TrimAscii(swIt->second);
    }
    else if (!hasWinId)
    {
      if (const char *env = std::getenv("GZ_RENDERING_EMBEDDED_SENSOR_WORKERS"))
      {
        if (env[0] != '\0')
          swStr = TrimAscii(env);
      }
    }
    try
    {
      const unsigned long n = std::stoul(swStr);
      this->dataPtr->embeddedSensorWorkers =
          static_cast<uint32_t>(std::min<unsigned long>(n, 32ul));
    }
    catch (...)
    {
      this->dataPtr->embeddedSensorWorkers = 0;
    }

    const std::string probeStr = TrimAscii(GetParamOrEnv(
        _params, "embedded_probe_ms", "GZ_RENDERING_EMBEDDED_PROBE_MS", "1200"));
    try
    {
      probeTimeoutMs = std::stoull(probeStr);
    }
    catch (...)
    {
      probeTimeoutMs = 1200;
    }

    // Resolve endpoint: explicit param > GZ_RENDERING_REMOTE_ENDPOINT >
    // GZ_EXT_RENDER_ENDPOINT > inproc://<session> (when embedded_backend set)
    // > DefaultEndpoint().
    std::string explicitEp;
    auto epIt = _params.find("endpoint");
    if (epIt != _params.end() && !epIt->second.empty())
    {
      explicitEp = epIt->second;
    }
    else if (const char *env = std::getenv("GZ_RENDERING_REMOTE_ENDPOINT"))
    {
      if (env[0] != '\0')
        explicitEp = env;
    }
    else if (const char *env2 = std::getenv("GZ_EXT_RENDER_ENDPOINT"))
    {
      if (env2[0] != '\0')
        explicitEp = env2;
    }

    if (!explicitEp.empty())
    {
      this->dataPtr->endpoint = explicitEp;
    }
    else if (!this->dataPtr->embeddedBackend.empty() &&
             this->dataPtr->role != remote::ClientRole::OverlayClient)
    {
      this->dataPtr->endpoint = "inproc://" + this->dataPtr->session;
    }
    else
    {
      this->dataPtr->endpoint = remote::DefaultEndpoint();
    }

    const remote::ParsedEndpoint parsedEp =
        remote::ParseInProcEndpoint(this->dataPtr->endpoint);
    if (parsedEp.has_inproc)
    {
      // Client always connects over the fast local InProc leg; if a `+tcp/...`
      // external leg was supplied on the endpoint string, forward it to the
      // embedded server's dual-homed listener.
      clientConnectEndpoint = "inproc://" + parsedEp.inproc_bus;
      if (this->dataPtr->embeddedExternalEndpoint.empty() &&
          parsedEp.has_zenoh)
      {
        this->dataPtr->embeddedExternalEndpoint = parsedEp.zenoh_endpoint;
      }
      this->dataPtr->endpoint = clientConnectEndpoint;
    }
    else
    {
      clientConnectEndpoint = this->dataPtr->endpoint;
    }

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
    else if (!hasWinId)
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

    // When a headless Server process (!hasWinId) starts a dual-homed embedded
    // primary with role="auto", advertise as Authoritative so child/external
    // GUIs connecting over embeddedExternalEndpoint attach as OverlayClient.
    if (!hasWinId && this->dataPtr->rolePref == "auto" &&
        !this->dataPtr->embeddedBackend.empty() &&
        !this->dataPtr->embeddedExternalEndpoint.empty() &&
        parsedEp.has_inproc)
    {
      this->dataPtr->rolePref = "authoritative";
      this->dataPtr->role = remote::ClientRole::Authoritative;
    }

    // In combined `gz sim <world.sdf>`, sim_main spawns `gz_sim_gui_exe` as a
    // child process inheriting all env vars (winID set, role="auto"). Probe
    // embeddedExternalEndpoint first so the child GUI attaches as OverlayClient
    // to the Server's dual-homed primary instead of spawning a colliding 2nd
    // embedded engine on the same port; only fall back to a GUI-local embedded
    // primary (0 sensor workers) if nothing answers (e.g. shapes.sdf without
    // Sensors).
    if (!this->dataPtr->offline && hasWinId &&
        this->dataPtr->rolePref == "auto" && parsedEp.has_inproc &&
        !this->dataPtr->embeddedBackend.empty() &&
        !this->dataPtr->embeddedExternalEndpoint.empty())
    {
      shouldProbeExternalFirst = true;
      probeExternalEp = this->dataPtr->embeddedExternalEndpoint;
      probeSession = this->dataPtr->session;
    }

    shouldStartEmbedded =
        !this->dataPtr->offline &&
        !this->dataPtr->embeddedBackend.empty() &&
        this->dataPtr->role != remote::ClientRole::OverlayClient &&
        parsedEp.has_inproc;
  }

  if (!this->dataPtr->offline)
  {
    bool attachedViaExternalProbe = false;
    if (shouldProbeExternalFirst)
    {
      auto probeTransport = std::make_shared<remote::RemoteTransport>();
      if (probeTransport->Open(probeExternalEp, /*_listenMode=*/false))
      {
        remote::HandshakeRequest probeReq;
        probeReq.protocol_version = remote::kProtocolVersion;
        probeReq.role = remote::ClientRole::OverlayClient;
        probeReq.supported_transports = this->PreferredTransportMask();
        probeReq.client_name = "gz-rendering-remote-gui";

        remote::HandshakeReply probeRep;
        const auto probeDeadline = std::chrono::steady_clock::now() +
            std::chrono::milliseconds(probeTimeoutMs);
        bool probeOk = false;
        while (!probeOk)
        {
          const auto now = std::chrono::steady_clock::now();
          const auto remMs = std::chrono::duration_cast<
              std::chrono::milliseconds>(probeDeadline - now).count();
          const uint64_t stepMs = (remMs <= 0)
              ? 50u
              : static_cast<uint64_t>(std::min<int64_t>(remMs, 200));
          probeOk = probeTransport->CallHandshake(
                        probeSession, probeReq, probeRep, stepMs) &&
                    probeRep.accepted;
          if (probeOk || std::chrono::steady_clock::now() >= probeDeadline)
            break;
#ifndef __EMSCRIPTEN__
          std::this_thread::sleep_for(std::chrono::milliseconds(50));
#endif
        }

        if (probeOk)
        {
          attachedViaExternalProbe = true;
          shouldStartEmbedded = false;
          {
            std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
            this->dataPtr->transport = std::move(probeTransport);
            this->dataPtr->endpoint = probeExternalEp;
            this->dataPtr->clientId.store(
                probeRep.client_id != 0 ? probeRep.client_id : 1,
                std::memory_order_release);
            this->dataPtr->worldEpoch.store(
                probeRep.world_epoch != 0 ? probeRep.world_epoch : 1,
                std::memory_order_release);
            this->dataPtr->capabilitiesMask.store(
                probeRep.capabilities_mask, std::memory_order_release);
            this->dataPtr->authoritativePresent.store(
                probeRep.authoritative_present != 0, std::memory_order_release);
            this->dataPtr->negotiatedTransports = probeRep.supported_transports;
            this->dataPtr->role = (probeRep.authoritative_present != 0)
                ? remote::ClientRole::OverlayClient
                : remote::ClientRole::Standalone;
            this->dataPtr->sensorEndpoints.clear();
            this->dataPtr->embeddedSensorWorkers = 0;
            this->dataPtr->connected.store(true, std::memory_order_release);
          }
          gzmsg << "[gz-rendering-remote] GUI attached to existing embedded "
                << "server [" << probeRep.backend_name
                << "] on [" << probeExternalEp
                << "] session=" << probeSession
                << " role=" << this->RoleString()
                << " client_id=" << this->ClientId() << std::endl;
        }
        else
        {
          probeTransport->Close();
          // No external server responded; fall back to a GUI-local pure-inproc
          // embedded primary without binding the external port or spawning
          // sensor workers.
          std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
          this->dataPtr->embeddedExternalEndpoint.clear();
          this->dataPtr->embeddedSensorWorkers = 0;
        }
      }
    }

    if (!attachedViaExternalProbe)
    {
      bool startedEmbedded = false;
      if (shouldStartEmbedded)
        startedEmbedded = this->StartEmbeddedBackends();

      auto transport = std::make_shared<remote::RemoteTransport>();
      if (transport->Open(clientConnectEndpoint, /*_listenMode=*/false))
      {
        {
          std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
          this->dataPtr->transport = transport;
        }
        bool connected = this->EnsureConnected(this->dataPtr->connectTimeoutMs);
#ifndef __EMSCRIPTEN__
        if (!connected && startedEmbedded)
        {
          // Give an embedded backend's background thread a brief grace window
          // if its queryables finish registering right after start() returns.
          for (int attempt = 0; attempt < 20 && !connected; ++attempt)
          {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            connected = this->EnsureConnected(250);
          }
        }
        if (!connected && !startedEmbedded && this->dataPtr->autoSpawn)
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
#else
        (void)connected;
        (void)startedEmbedded;
#endif
      }
      else
      {
        gzwarn << "[gz-rendering-remote] Could not open transport to ["
               << clientConnectEndpoint
               << "]; continuing in offline shadow-graph mode." << std::endl;
      }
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
    req.supported_transports = prefMask |
        (_w->transport->HasInProc() ? remote::kTransportInProc : 0u);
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
  if (transport->HasInProc())
    req.supported_transports |= remote::kTransportInProc;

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

  this->StopEmbeddedBackends();
  this->StopRendererProcess();
}

//////////////////////////////////////////////////
bool RemoteRenderEngine::StartEmbeddedBackends()
{
#if defined(_WIN32) || defined(__EMSCRIPTEN__)
  gzwarn << "[gz-rendering-remote] Embedded headless renderer plugins are not "
         << "supported on this platform." << std::endl;
  return false;
#else
  std::string backendName;
  std::string backendLib;
  std::string sess;
  std::string bus;
  std::string externalEp;
  std::string primaryQuality;
  std::string sensorQuality;
  uint32_t numWorkers = 0;
  std::string envMap;
  std::string iblIntensity;
  std::string exposureEv;
  std::optional<bool> gi;
  std::optional<bool> bloom;
  std::string tonemapLut;
  bool noDefaultIbl = false;
  std::string materialsDir;
  std::string vpTransport;
  bool verbose = false;
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
    if (this->dataPtr->embeddedPrimaryHandle != nullptr)
      return true;
    backendName = this->dataPtr->embeddedBackend;
    backendLib = this->dataPtr->embeddedBackendLib;
    sess = this->dataPtr->session;
    bus = remote::ParseInProcEndpoint(this->dataPtr->endpoint).inproc_bus;
    if (bus.empty())
      bus = sess.empty() ? "default" : sess;
    externalEp = this->dataPtr->embeddedExternalEndpoint;
    primaryQuality = this->dataPtr->embeddedQuality;
    sensorQuality = this->dataPtr->embeddedSensorQuality;
    numWorkers = this->dataPtr->embeddedSensorWorkers;
    envMap = this->dataPtr->embeddedEnvMap;
    iblIntensity = this->dataPtr->embeddedIblIntensity;
    exposureEv = this->dataPtr->embeddedExposureEv;
    gi = this->dataPtr->embeddedGi;
    bloom = this->dataPtr->embeddedBloom;
    tonemapLut = this->dataPtr->embeddedTonemapLut;
    noDefaultIbl = this->dataPtr->embeddedNoDefaultIbl;
    materialsDir = this->dataPtr->embeddedMaterialsDir;
    vpTransport = this->dataPtr->frameTransportPref;
    verbose = this->dataPtr->embeddedVerbose;
  }

  std::string resolvedPath;
  const gz_embedded_renderer_v1_t *api =
      LoadEmbeddedBackendPlugin(backendName, backendLib, resolvedPath);
  if (!api)
    return false;

  const gz_inproc_api_t *inprocApi = gz_rendering_inproc_get_api();
  const std::string primaryEp = externalEp.empty()
      ? ("inproc://" + bus)
      : ("inproc://" + bus + "+" + externalEp);

  const std::string primaryJson = BuildEmbeddedConfigJson(
      sess, primaryEp, primaryQuality,
      /*_isSensorWorker=*/false, /*_workerIndex=*/0u,
      envMap, iblIntensity, exposureEv, gi, bloom, tonemapLut, noDefaultIbl,
      materialsDir, vpTransport, verbose);

  void *primaryHandle = api->start(primaryJson.c_str(), inprocApi);
  if (!primaryHandle)
  {
    gzerr << "[gz-rendering-remote] Embedded backend [" << backendName
          << "] (" << resolvedPath << ") failed to start primary instance on ["
          << primaryEp << "]." << std::endl;
    return false;
  }

  gzmsg << "[gz-rendering-remote] Started embedded ["
        << (api->backend_name ? api->backend_name : backendName)
        << "] primary renderer on [" << primaryEp
        << "] quality=" << primaryQuality
        << " (" << resolvedPath << ")" << std::endl;

  std::vector<void *> workerHandles;
  std::vector<std::string> workerEndpoints;
  workerHandles.reserve(numWorkers);
  workerEndpoints.reserve(numWorkers);

  for (uint32_t i = 0; i < numWorkers; ++i)
  {
    const std::string swEp = "inproc://" + bus + "-sw" + std::to_string(i);
    const std::string swJson = BuildEmbeddedConfigJson(
        sess, swEp, sensorQuality,
        /*_isSensorWorker=*/true, i,
        envMap, iblIntensity, exposureEv, gi, bloom, tonemapLut, noDefaultIbl,
        materialsDir, vpTransport, verbose);
    void *wh = api->start(swJson.c_str(), inprocApi);
    if (!wh)
    {
      gzerr << "[gz-rendering-remote] Embedded backend [" << backendName
            << "] failed to start sensor worker[" << i << "] on [" << swEp
            << "]; rolling back embedded instances." << std::endl;
      for (auto it = workerHandles.rbegin(); it != workerHandles.rend(); ++it)
        api->stop(*it);
      api->stop(primaryHandle);
      return false;
    }
    gzmsg << "[gz-rendering-remote] Started embedded ["
          << (api->backend_name ? api->backend_name : backendName)
          << "] sensor worker[" << i << "] on [" << swEp
          << "] quality=" << sensorQuality << std::endl;
    workerHandles.push_back(wh);
    workerEndpoints.push_back(swEp);
  }

  {
    std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
    this->dataPtr->embeddedApi = api;
    this->dataPtr->embeddedPrimaryHandle = primaryHandle;
    this->dataPtr->embeddedWorkerHandles = std::move(workerHandles);
    if (!workerEndpoints.empty())
      this->dataPtr->sensorEndpoints = std::move(workerEndpoints);
  }
  return true;
#endif
}

//////////////////////////////////////////////////
void RemoteRenderEngine::StopEmbeddedBackends()
{
  const gz_embedded_renderer_v1_t *api = nullptr;
  void *primaryHandle = nullptr;
  std::vector<void *> workerHandles;
  {
    std::lock_guard<std::mutex> lk(this->dataPtr->mtx);
    api = this->dataPtr->embeddedApi;
    primaryHandle = this->dataPtr->embeddedPrimaryHandle;
    workerHandles.swap(this->dataPtr->embeddedWorkerHandles);
    this->dataPtr->embeddedPrimaryHandle = nullptr;
    this->dataPtr->embeddedApi = nullptr;
  }
  if (!api || !api->stop)
    return;
  // Stop sensor workers first, then primary instance.
  for (auto it = workerHandles.rbegin(); it != workerHandles.rend(); ++it)
  {
    if (*it)
      api->stop(*it);
  }
  if (primaryHandle)
    api->stop(primaryHandle);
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
