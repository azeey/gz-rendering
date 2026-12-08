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
#ifndef GZ_RENDERING_REMOTE_REMOTERAYQUERY_HH_
#define GZ_RENDERING_REMOTE_REMOTERAYQUERY_HH_

#include "gz/rendering/base/BaseRayQuery.hh"
#include "gz/rendering/remote/Export.hh"
#include "gz/rendering/remote/RemoteObject.hh"

namespace gz
{
  namespace rendering
  {
    inline namespace GZ_RENDERING_VERSION_NAMESPACE {
    /// \brief Remote RayQuery forwarding ClosestPoint() to RayPick RPC after
    /// flushing dirty overlays.
    class GZ_RENDERING_REMOTE_VISIBLE RemoteRayQuery :
      public BaseRayQuery<RemoteObject>
    {
      protected: RemoteRayQuery();

      public: virtual ~RemoteRayQuery();

      // Documentation inherited
      public: virtual void SetOrigin(const math::Vector3d &_origin) override;

      // Documentation inherited
      public: virtual void SetDirection(const math::Vector3d &_dir) override;

      // Documentation inherited
      public: virtual void SetFromCamera(
                  const CameraPtr &_camera,
                  const math::Vector2d &_coord) override;

      // Documentation inherited
      public: virtual void SetFromCamera(
                  const WideAngleCameraPtr &_camera,
                  uint32_t _faceIdx,
                  const math::Vector2d &_coord) override;

      // Documentation inherited
      public: virtual RayQueryResult ClosestPoint(
                  bool _forceSceneUpdate = true) override;

      private: CameraPtr lastCamera;
      private: math::Vector2d lastNdc{0.0, 0.0};
      private: bool hasCameraCoord = false;
      private: uint32_t explicitVisibilityMask = GZ_VISIBILITY_ALL;

      private: friend class RemoteScene;
    };
    }
  }
}

#endif  // GZ_RENDERING_REMOTE_REMOTERAYQUERY_HH_
