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
#include "gz/rendering/Camera.hh"
#include "gz/rendering/WideAngleCamera.hh"
#include "gz/rendering/remote/RemoteRayQuery.hh"
#include "gz/rendering/remote/RemoteScene.hh"

using namespace gz;
using namespace rendering;

//////////////////////////////////////////////////
RemoteRayQuery::RemoteRayQuery() = default;
RemoteRayQuery::~RemoteRayQuery() = default;

//////////////////////////////////////////////////
void RemoteRayQuery::SetOrigin(const math::Vector3d &_origin)
{
  BaseRayQuery<RemoteObject>::SetOrigin(_origin);
  this->hasCameraCoord = false;
  this->lastCamera.reset();
}

//////////////////////////////////////////////////
void RemoteRayQuery::SetDirection(const math::Vector3d &_dir)
{
  BaseRayQuery<RemoteObject>::SetDirection(_dir);
  this->hasCameraCoord = false;
  this->lastCamera.reset();
}

//////////////////////////////////////////////////
void RemoteRayQuery::SetFromCamera(
    const CameraPtr &_camera, const math::Vector2d &_coord)
{
  BaseRayQuery<RemoteObject>::SetFromCamera(_camera, _coord);
  this->lastCamera = _camera;
  this->lastNdc = _coord;
  this->hasCameraCoord = (_camera != nullptr);
}

//////////////////////////////////////////////////
void RemoteRayQuery::SetFromCamera(
    const WideAngleCameraPtr &_camera, uint32_t /*_faceIdx*/,
    const math::Vector2d &_coord)
{
  this->SetFromCamera(std::static_pointer_cast<Camera>(_camera), _coord);
}

//////////////////////////////////////////////////
RayQueryResult RemoteRayQuery::ClosestPoint(bool _forceSceneUpdate)
{
  RayQueryResult result;
  result.distance = -1.0;
  if (!this->scene)
    return result;

  if (_forceSceneUpdate)
    this->scene->FlushSceneDeltas();

  remote::RayPickRequest req;
  req.client_id = this->scene->RemoteClientId();
  req.visibility_mask = GZ_VISIBILITY_ALL;
  if (this->hasCameraCoord && this->lastCamera)
  {
    req.camera_id = static_cast<uint64_t>(this->lastCamera->Id());
    // Convert NDC [-1, 1] (x right, y up) to normalized UV [0, 1] (u right, v down)
    req.u = static_cast<float>((this->lastNdc.X() + 1.0) * 0.5);
    req.v = static_cast<float>((1.0 - this->lastNdc.Y()) * 0.5);
    req.visibility_mask = this->lastCamera->VisibilityMask();
    req.use_explicit_ray = false;
  }
  else
  {
    req.use_explicit_ray = true;
  }
  req.ray_origin = {this->origin.X(), this->origin.Y(), this->origin.Z()};
  req.ray_dir = {this->direction.X(), this->direction.Y(), this->direction.Z()};

  remote::RayPickReply rep;
  if (!this->scene->PerformRayPick(req, rep) || !rep.hit)
    return result;

  result.distance = rep.distance;
  result.point.Set(rep.hit_pos[0], rep.hit_pos[1], rep.hit_pos[2]);

  auto vis = this->scene->FindVisualByRemoteIdOrEntity(
      rep.visual_id, rep.entity_id, rep.visual_name);
  result.objectId = vis ? vis->Id() : static_cast<unsigned int>(rep.visual_id);
  return result;
}
