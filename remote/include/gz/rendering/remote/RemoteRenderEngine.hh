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
#ifndef GZ_RENDERING_REMOTE_REMOTERENDERENGINE_HH_
#define GZ_RENDERING_REMOTE_REMOTERENDERENGINE_HH_

#include <cstdint>
#include <map>
#include <memory>
#include <string>

#include <gz/common/SingletonT.hh>

#include "gz/rendering/GraphicsAPI.hh"
#include "gz/rendering/RenderEnginePlugin.hh"
#include "gz/rendering/base/BaseRenderEngine.hh"
#include "gz/rendering/remote/Export.hh"
#include "gz/rendering/remote/RemoteProtocol.hh"
#include "gz/rendering/remote/RemoteRenderTypes.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    namespace remote
    {
      class RemoteTransport;
    }

    class RemoteRenderEnginePrivate;

    /// \brief Plugin class registered via GZ_ADD_PLUGIN for engine("remote").
    class GZ_RENDERING_REMOTE_VISIBLE RemoteRenderEnginePlugin :
      public RenderEnginePlugin
    {
      public: RemoteRenderEnginePlugin();
      public: virtual ~RemoteRenderEnginePlugin();

      public: virtual std::string Name() const override;
      public: virtual RenderEngine *Engine() const override;
    };

    /// \brief Proxy RenderEngine forwarding gz-rendering calls to an
    /// out-of-process external renderer over Wire Protocol v2 (Zenoh + SHM).
    class GZ_RENDERING_REMOTE_VISIBLE RemoteRenderEngine :
      public virtual BaseRenderEngine,
      public common::SingletonT<RemoteRenderEngine>
    {
      private: RemoteRenderEngine();
      public: virtual ~RemoteRenderEngine();

      // RenderEngine overrides
      public: virtual void Destroy() override;
      public: virtual bool IsEnabled() const override;
      public: virtual std::string Name() const override;
      public: virtual rendering::GraphicsAPI GraphicsAPI() const override;

      /// \brief Singleton accessor.
      public: static RemoteRenderEngine *Instance();

      // Connection / configuration accessors used by RemoteScene
      public: std::string Endpoint() const;
      public: std::string SessionName() const;
      public: std::string RoleString() const;
      public: remote::ClientRole Role() const;
      public: std::string FrameTransportPref() const;
      public: uint32_t PreferredTransportMask() const;
      public: bool IsConnected() const;
      public: bool AuthoritativePresent() const;
      public: uint64_t ClientId() const;
      public: uint64_t WorldEpoch() const;
      public: uint64_t CapabilitiesMask() const;
      public: std::string NamespacePrefix() const;

      /// \brief Attempt (or lazily retry) Zenoh connection + HandshakeQuery.
      public: bool EnsureConnected(uint64_t _timeoutMs = 500);

      /// \brief Access underlying Zenoh RemoteTransport (may be nullptr if
      /// offline mode).
      public: std::shared_ptr<remote::RemoteTransport> Transport() const;

      protected: virtual bool LoadImpl(
                     const std::map<std::string, std::string> &_params) override;
      protected: virtual bool InitImpl() override;
      protected: virtual ScenePtr CreateSceneImpl(
                     unsigned int _id, const std::string &_name) override;
      protected: virtual SceneStorePtr Scenes() const override;

      private: bool SpawnRendererProcess();
      private: void StopRendererProcess();

      private: std::unique_ptr<RemoteRenderEnginePrivate> dataPtr;
      private: friend class common::SingletonT<RemoteRenderEngine>;
    };
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTERENDERENGINE_HH_
