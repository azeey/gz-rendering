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
#include <gz/math/Helpers.hh>
#include <gz/math/Quaternion.hh>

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
  this->explicitVisibilityMask = GZ_VISIBILITY_ALL;
}

//////////////////////////////////////////////////
void RemoteRayQuery::SetDirection(const math::Vector3d &_dir)
{
  BaseRayQuery<RemoteObject>::SetDirection(_dir);
  this->hasCameraCoord = false;
  this->lastCamera.reset();
  this->explicitVisibilityMask = GZ_VISIBILITY_ALL;
}

//////////////////////////////////////////////////
void RemoteRayQuery::SetFromCamera(
    const CameraPtr &_camera, const math::Vector2d &_coord)
{
  BaseRayQuery<RemoteObject>::SetFromCamera(_camera, _coord);
  this->lastCamera = _camera;
  this->lastNdc = _coord;
  this->hasCameraCoord = (_camera != nullptr);
  this->explicitVisibilityMask =
      _camera ? _camera->VisibilityMask() : GZ_VISIBILITY_ALL;
}

//////////////////////////////////////////////////
void RemoteRayQuery::SetFromCamera(
    const WideAngleCameraPtr &_camera, uint32_t _faceIdx,
    const math::Vector2d &_coord)
{
  this->lastCamera.reset();
  this->hasCameraCoord = false;
  this->explicitVisibilityMask =
      _camera ? _camera->VisibilityMask() : GZ_VISIBILITY_ALL;
  if (!_camera)
    return;

  // Match Ogre2WideAngleCamera::kCubemapRotations (Ogre2WideAngleCamera.cc):
  //   0: +X_gl (right)   RotY(-pi/2)
  //   1: -X_gl (left)    RotY(+pi/2)
  //   2: +Y_gl (up)      RotX(+pi/2)
  //   3: -Y_gl (down)    RotX(-pi/2)
  //   4: -Z_gl (forward) Identity
  //   5: +Z_gl (back)    RotY(pi)
  math::Quaterniond faceRot = math::Quaterniond::Identity;
  switch (_faceIdx)
  {
    case 0u:
      faceRot = math::Quaterniond(math::Vector3d::UnitY, -GZ_PI * 0.5);
      break;
    case 1u:
      faceRot = math::Quaterniond(math::Vector3d::UnitY, GZ_PI * 0.5);
      break;
    case 2u:
      faceRot = math::Quaterniond(math::Vector3d::UnitX, GZ_PI * 0.5);
      break;
    case 3u:
      faceRot = math::Quaterniond(math::Vector3d::UnitX, -GZ_PI * 0.5);
      break;
    case 4u:
      faceRot = math::Quaterniond::Identity;
      break;
    case 5u:
      faceRot = math::Quaterniond(math::Vector3d::UnitY, GZ_PI);
      break;
    default:
      faceRot = math::Quaterniond::Identity;
      break;
  }

  // 90 deg FOV, aspect 1.0 perspective face looking along -Z_face
  const math::Vector3d dirFaceGl(_coord.X(), _coord.Y(), -1.0);
  const math::Vector3d dirCamGl = faceRot.RotateVector(dirFaceGl);
  // OpenGL view frame (+X right, +Y up, -Z forward) ->
  // Gazebo camera frame (+X forward, +Y left, +Z up)
  const math::Vector3d dirCamGz(-dirCamGl.Z(), -dirCamGl.X(), dirCamGl.Y());

  this->origin = _camera->WorldPosition();
  this->direction = _camera->WorldRotation().RotateVector(dirCamGz);
  if (this->direction.Length() > 1e-12)
    this->direction.Normalize();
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
  req.visibility_mask = this->explicitVisibilityMask;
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
