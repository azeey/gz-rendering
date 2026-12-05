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
#ifndef GZ_RENDERING_REMOTE_REMOTERENDERTYPES_HH_
#define GZ_RENDERING_REMOTE_REMOTERENDERTYPES_HH_

#include <memory>

#include "gz/rendering/config.hh"
#include "gz/rendering/RenderTypes.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    class RemoteRenderEngine;
    class RemoteScene;
    class RemoteObject;
    class RemoteNode;
    class RemoteVisual;
    class RemoteMaterial;
    class RemoteGeometry;
    class RemoteMesh;
    class RemoteSubMesh;
    class RemoteCapsule;
    class RemoteDynamicGeometry;
    class RemoteGrid;
    class RemoteMarker;
    class RemoteWireBox;
    class RemoteText;
    class RemoteHeightmap;
    class RemoteLight;
    class RemoteDirectionalLight;
    class RemotePointLight;
    class RemoteSpotLight;
    class RemoteRenderTarget;
    class RemoteRenderTexture;
    class RemoteRenderWindow;
    class RemoteSensor;
    class RemoteCamera;
    class RemoteDepthCamera;
    class RemoteGpuRays;
    class RemoteThermalCamera;
    class RemoteSegmentationCamera;
    class RemoteWideAngleCamera;
    class RemoteBoundingBoxCamera;
    class RemoteRayQuery;
    class RemoteArrowVisual;
    class RemoteAxisVisual;
    class RemoteGizmoVisual;
    class RemoteJointVisual;
    class RemoteCOMVisual;
    class RemoteInertiaVisual;
    class RemoteLightVisual;
    class RemoteLidarVisual;
    class RemoteFrustumVisual;
    class RemoteParticleEmitter;
    class RemoteProjector;

    typedef std::shared_ptr<RemoteScene>              RemoteScenePtr;
    typedef std::shared_ptr<RemoteObject>             RemoteObjectPtr;
    typedef std::shared_ptr<RemoteNode>               RemoteNodePtr;
    typedef std::shared_ptr<RemoteVisual>             RemoteVisualPtr;
    typedef std::shared_ptr<RemoteMaterial>           RemoteMaterialPtr;
    typedef std::shared_ptr<RemoteGeometry>           RemoteGeometryPtr;
    typedef std::shared_ptr<RemoteMesh>               RemoteMeshPtr;
    typedef std::shared_ptr<RemoteSubMesh>            RemoteSubMeshPtr;
    typedef std::shared_ptr<RemoteCapsule>            RemoteCapsulePtr;
    typedef std::shared_ptr<RemoteDynamicGeometry>    RemoteDynamicGeometryPtr;
    typedef std::shared_ptr<RemoteGrid>               RemoteGridPtr;
    typedef std::shared_ptr<RemoteMarker>             RemoteMarkerPtr;
    typedef std::shared_ptr<RemoteWireBox>            RemoteWireBoxPtr;
    typedef std::shared_ptr<RemoteText>               RemoteTextPtr;
    typedef std::shared_ptr<RemoteHeightmap>          RemoteHeightmapPtr;
    typedef std::shared_ptr<RemoteLight>              RemoteLightPtr;
    typedef std::shared_ptr<RemoteDirectionalLight>   RemoteDirectionalLightPtr;
    typedef std::shared_ptr<RemotePointLight>         RemotePointLightPtr;
    typedef std::shared_ptr<RemoteSpotLight>          RemoteSpotLightPtr;
    typedef std::shared_ptr<RemoteRenderTarget>       RemoteRenderTargetPtr;
    typedef std::shared_ptr<RemoteRenderTexture>      RemoteRenderTexturePtr;
    typedef std::shared_ptr<RemoteRenderWindow>       RemoteRenderWindowPtr;
    typedef std::shared_ptr<RemoteSensor>             RemoteSensorPtr;
    typedef std::shared_ptr<RemoteCamera>             RemoteCameraPtr;
    typedef std::shared_ptr<RemoteDepthCamera>        RemoteDepthCameraPtr;
    typedef std::shared_ptr<RemoteGpuRays>            RemoteGpuRaysPtr;
    typedef std::shared_ptr<RemoteThermalCamera>      RemoteThermalCameraPtr;
    typedef std::shared_ptr<RemoteSegmentationCamera> RemoteSegmentationCameraPtr;
    typedef std::shared_ptr<RemoteWideAngleCamera>    RemoteWideAngleCameraPtr;
    typedef std::shared_ptr<RemoteBoundingBoxCamera>  RemoteBoundingBoxCameraPtr;
    typedef std::shared_ptr<RemoteRayQuery>           RemoteRayQueryPtr;
    typedef std::shared_ptr<RemoteArrowVisual>        RemoteArrowVisualPtr;
    typedef std::shared_ptr<RemoteAxisVisual>         RemoteAxisVisualPtr;
    typedef std::shared_ptr<RemoteGizmoVisual>        RemoteGizmoVisualPtr;
    typedef std::shared_ptr<RemoteJointVisual>        RemoteJointVisualPtr;
    typedef std::shared_ptr<RemoteCOMVisual>          RemoteCOMVisualPtr;
    typedef std::shared_ptr<RemoteInertiaVisual>      RemoteInertiaVisualPtr;
    typedef std::shared_ptr<RemoteLightVisual>        RemoteLightVisualPtr;
    typedef std::shared_ptr<RemoteLidarVisual>        RemoteLidarVisualPtr;
    typedef std::shared_ptr<RemoteFrustumVisual>      RemoteFrustumVisualPtr;
    typedef std::shared_ptr<RemoteParticleEmitter>    RemoteParticleEmitterPtr;
    typedef std::shared_ptr<RemoteProjector>          RemoteProjectorPtr;
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTERENDERTYPES_HH_
