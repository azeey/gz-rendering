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
#ifndef GZ_RENDERING_REMOTE_REMOTEOBJECT_HH_
#define GZ_RENDERING_REMOTE_REMOTEOBJECT_HH_

#include "gz/rendering/config.hh"
#include "gz/rendering/base/BaseObject.hh"
#include "gz/rendering/remote/Export.hh"
#include "gz/rendering/remote/RemoteRenderTypes.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    /// \brief Remote proxy implementation of Object.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteObject :
      public BaseObject
    {
      protected: RemoteObject();

      public: virtual ~RemoteObject();

      // Documentation inherited
      public: virtual ScenePtr Scene() const override;

      /// \brief Return typed pointer to owning RemoteScene.
      public: RemoteScenePtr RemoteSceneRaw() const { return this->scene; }

      protected: RemoteScenePtr scene;

      private: friend class RemoteScene;
    };
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTEOBJECT_HH_
