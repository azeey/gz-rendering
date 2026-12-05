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
#ifndef GZ_RENDERING_REMOTE_REMOTESTORAGE_HH_
#define GZ_RENDERING_REMOTE_REMOTESTORAGE_HH_

#include <memory>

#include "gz/rendering/base/BaseStorage.hh"
#include "gz/rendering/remote/RemoteGeometry.hh"
#include "gz/rendering/remote/RemoteLight.hh"
#include "gz/rendering/remote/RemoteMaterial.hh"
#include "gz/rendering/remote/RemoteNode.hh"
#include "gz/rendering/remote/RemoteScene.hh"
#include "gz/rendering/remote/RemoteSensor.hh"
#include "gz/rendering/remote/RemoteVisual.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    typedef BaseGeometryStore<RemoteGeometry> RemoteGeometryStore;
    typedef BaseLightStore<RemoteLight>       RemoteLightStore;
    typedef BaseNodeStore<RemoteNode>         RemoteNodeStore;
    typedef BaseSceneStore<RemoteScene>       RemoteSceneStore;
    typedef BaseSensorStore<RemoteSensor>     RemoteSensorStore;
    typedef BaseSubMeshStore<RemoteSubMesh>   RemoteSubMeshStore;
    typedef BaseVisualStore<RemoteVisual>     RemoteVisualStore;
    typedef BaseMaterialMap<RemoteMaterial>   RemoteMaterialMap;

    typedef std::shared_ptr<RemoteGeometryStore> RemoteGeometryStorePtr;
    typedef std::shared_ptr<RemoteLightStore>    RemoteLightStorePtr;
    typedef std::shared_ptr<RemoteNodeStore>     RemoteNodeStorePtr;
    typedef std::shared_ptr<RemoteSceneStore>    RemoteSceneStorePtr;
    typedef std::shared_ptr<RemoteSensorStore>   RemoteSensorStorePtr;
    typedef std::shared_ptr<RemoteSubMeshStore>  RemoteSubMeshStorePtr;
    typedef std::shared_ptr<RemoteVisualStore>   RemoteVisualStorePtr;
    typedef std::shared_ptr<RemoteMaterialMap>   RemoteMaterialMapPtr;
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTESTORAGE_HH_
