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
#include <cmath>
#include <cstring>
#include <limits>
#include <random>
#include <vector>

#include <gz/math/Helpers.hh>
#include <gz/math/Matrix4.hh>
#include <gz/math/Vector2.hh>
#include <gz/math/Vector3.hh>

#include "gz/rendering/Camera.hh"
#include "gz/rendering/Light.hh"
#include "gz/rendering/RayQuery.hh"
#include "gz/rendering/RenderPassSystem.hh"
#include "gz/rendering/Scene.hh"
#include "gz/rendering/remote/RemoteRenderPass.hh"

using namespace gz;
using namespace rendering;

namespace
{
  math::Vector2d BrownDistort(
      const math::Vector2d &_in,
      const math::Vector2d &_center,
      double _k1, double _k2, double _k3,
      double _p1, double _p2,
      double _width, double _f)
  {
    const math::Vector2d n2 = (_in - _center) * (_width / _f);
    const double nx = n2.X();
    const double ny = n2.Y();
    const double rSq = nx * nx + ny * ny;
    const double radial =
        1.0 + _k1 * rSq + _k2 * rSq * rSq + _k3 * rSq * rSq * rSq;
    const double dx =
        nx * radial + _p2 * (rSq + 2.0 * nx * nx) + 2.0 * _p1 * nx * ny;
    const double dy =
        ny * radial + _p1 * (rSq + 2.0 * ny * ny) + 2.0 * _p2 * nx * ny;
    return math::Vector2d(
        (_center.X() * _width + dx * _f) / _width,
        (_center.Y() * _width + dy * _f) / _width);
  }

  float ClampF(float _v, float _lo, float _hi)
  {
    return std::max(_lo, std::min(_hi, _v));
  }

  // Exact port of lens_flare_fs.glsl::lensflare()
  math::Vector3d EvalLensFlare(
      const math::Vector2d &_uv, const math::Vector2d &_pos, double _scale)
  {
    if (_scale <= 1e-6)
      return math::Vector3d::Zero;

    const double uvLen = _uv.Length();
    const math::Vector2d uvd = _uv * uvLen;

    const double mainLen = (_uv - _pos).Length();
    const double f0 = 1.0 / (mainLen * 16.0 / _scale + 1.0);

    const auto f2Term = [&](double _k, double _w)
    {
      const double d = (uvd + _pos * _k).Length();
      return std::max(1.0 / (1.0 + 32.0 * d * d), 0.0) * _w;
    };
    const double f2 = f2Term(0.8, 0.25);
    const double f22 = f2Term(0.85, 0.23);
    const double f23 = f2Term(0.9, 0.21);

    const auto mix2 = [](const math::Vector2d &_a, const math::Vector2d &_b,
                         double _t)
    {
      return _a * (1.0 - _t) + _b * _t;
    };

    const math::Vector2d uvx4 = mix2(_uv, uvd, -0.5);
    const auto f4Term = [&](double _k, double _w)
    {
      const double d = (uvx4 + _pos * _k).Length();
      return std::max(0.01 - std::pow(d, 2.4), 0.0) * _w;
    };
    const double f4 = f4Term(0.4, 6.0);
    const double f42 = f4Term(0.45, 5.0);
    const double f43 = f4Term(0.5, 3.0);

    const math::Vector2d uvx5 = mix2(_uv, uvd, -0.4);
    const auto f5Term = [&](double _k, double _w)
    {
      const double d = (uvx5 + _pos * _k).Length();
      return std::max(0.01 - std::pow(d, 5.5), 0.0) * _w;
    };
    const double f5 = f5Term(0.2, 2.0);
    const double f52 = f5Term(0.4, 2.0);
    const double f53 = f5Term(0.6, 2.0);

    const math::Vector2d uvx6 = mix2(_uv, uvd, -0.5);
    const auto f6Term = [&](double _k, double _w)
    {
      const double d = (uvx6 - _pos * _k).Length();
      return std::max(0.01 - std::pow(d, 1.6), 0.0) * _w;
    };
    const double f6 = f6Term(0.3, 6.0);
    const double f62 = f6Term(0.325, 3.0);
    const double f63 = f6Term(0.35, 5.0);

    const double ghostScale = std::min(_scale, 0.2) / 0.2;
    return math::Vector3d(
        (f2 + f4 + f5 + f6) * ghostScale + f0,
        (f22 + f42 + f52 + f62) * ghostScale + f0,
        (f23 + f43 + f53 + f63) * ghostScale + f0);
  }

  template <typename PassClass>
  class RemoteRenderPassFactoryT final : public RenderPassFactory
  {
    public: RenderPass *New() const override
    {
      return new PassClass();
    }
  };
}  // namespace

//////////////////////////////////////////////////
// RemoteRenderPass
//////////////////////////////////////////////////
void RemoteRenderPass::ApplyToColorImage(
    const CameraPtr &, uint8_t *, unsigned int, unsigned int, PixelFormat) const
{
}

void RemoteRenderPass::ApplyToDepthImage(
    const CameraPtr &, float *, unsigned int, unsigned int) const
{
}

void RemoteRenderPass::ApplyToThermalImage(
    const CameraPtr &, uint16_t *, unsigned int, unsigned int, PixelFormat) const
{
}

//////////////////////////////////////////////////
// RemoteDistortionPass
//////////////////////////////////////////////////
RemoteDistortionPass::RemoteDistortionPass() = default;
RemoteDistortionPass::~RemoteDistortionPass() = default;

bool RemoteDistortionPass::ModifiesColor() const
{
  if (!this->enabled)
    return false;
  return !math::equal(this->k1, 0.0) || !math::equal(this->k2, 0.0) ||
         !math::equal(this->k3, 0.0) || !math::equal(this->p1, 0.0) ||
         !math::equal(this->p2, 0.0);
}

void RemoteDistortionPass::EnsureLutLocked(
    unsigned int _width, unsigned int _height, double _hfov) const
{
  if (this->lutWidth == _width && this->lutHeight == _height &&
      std::abs(this->lutHfov - _hfov) <= 1e-12 &&
      math::equal(this->lutK1, this->k1) &&
      math::equal(this->lutK2, this->k2) &&
      math::equal(this->lutK3, this->k3) &&
      math::equal(this->lutP1, this->p1) &&
      math::equal(this->lutP2, this->p2) &&
      this->lutCenter == this->lensCenter &&
      this->lutSrcX.size() == static_cast<size_t>(_width) * _height)
  {
    return;
  }

  this->lutWidth = _width;
  this->lutHeight = _height;
  this->lutHfov = _hfov;
  this->lutK1 = this->k1;
  this->lutK2 = this->k2;
  this->lutK3 = this->k3;
  this->lutP1 = this->p1;
  this->lutP2 = this->p2;
  this->lutCenter = this->lensCenter;

  // Match OgreDistortionPass: build square normalized distortion table
  // so radial distortion is isotropic, favoring pixels closer to lensCenter
  // to avoid fold-over, filling single-pixel gaps from neighbors, and applying
  // crop scaling when k1 < 0.
  const unsigned int texSize = std::max(_width, _height);
  const double aspect = static_cast<double>(_width) / static_cast<double>(_height);
  const double clampedHfov = std::clamp(_hfov, 1e-3, GZ_PI - 1e-3);
  const double vfov = 2.0 * std::atan(std::tan(clampedHfov * 0.5) / aspect);
  const double maxFov = (_height > _width) ? vfov : clampedHfov;
  const double focalLength =
      static_cast<double>(texSize) / (2.0 * std::tan(maxFov * 0.5));

  const size_t sqN = static_cast<size_t>(texSize) * texSize;
  std::vector<math::Vector2d> distMap(sqN, math::Vector2d(-1.0, -1.0));
  const double step = 1.0 / static_cast<double>(texSize);
  const math::Vector2d halfTexel(0.5 * step, 0.5 * step);
  const math::Vector2d centerPx(
      this->lensCenter.X() * texSize, this->lensCenter.Y() * texSize);
  const math::Vector2d unset(-1.0, -1.0);

  for (unsigned int row = 0; row < texSize; ++row)
  {
    const double ny = static_cast<double>(row) * step;
    for (unsigned int col = 0; col < texSize; ++col)
    {
      const double nx = static_cast<double>(col) * step;
      const math::Vector2d loc(nx, ny);
      const math::Vector2d dst = BrownDistort(
          loc, this->lensCenter,
          this->k1, this->k2, this->k3, this->p1, this->p2,
          static_cast<double>(texSize), focalLength);

      const int dCol = static_cast<int>(std::llround(dst.X() * texSize));
      const int dRow = static_cast<int>(std::llround(dst.Y() * texSize));
      if (dCol >= 0 && dRow >= 0 &&
          static_cast<unsigned int>(dCol) < texSize &&
          static_cast<unsigned int>(dRow) < texSize)
      {
        const size_t idx = static_cast<size_t>(dRow) * texSize +
            static_cast<size_t>(dCol);
        if (distMap[idx] != unset)
        {
          const math::Vector2d curPx = distMap[idx] * texSize;
          const math::Vector2d newPx(
              static_cast<double>(col), static_cast<double>(row));
          if (newPx.Distance(centerPx) < curPx.Distance(centerPx))
            distMap[idx] = loc + halfTexel;
        }
        else
        {
          distMap[idx] = loc + halfTexel;
        }
      }
    }
  }

  // Fill single-pixel gaps using 4-neighbor average (matching OgreDistortionPass)
  std::vector<math::Vector2d> filledMap = distMap;
  auto sampleClamped = [&](int _x, int _y) -> math::Vector2d
  {
    if (_x < 0 || _y < 0 ||
        _x >= static_cast<int>(texSize) || _y >= static_cast<int>(texSize))
    {
      return unset;
    }
    return distMap[static_cast<size_t>(_y) * texSize + static_cast<size_t>(_x)];
  };

  for (unsigned int y = 0; y < texSize; ++y)
  {
    for (unsigned int x = 0; x < texSize; ++x)
    {
      const size_t idx = static_cast<size_t>(y) * texSize + x;
      if (distMap[idx] != unset)
        continue;
      const math::Vector2d n[4] = {
          sampleClamped(static_cast<int>(x) - 1, static_cast<int>(y)),
          sampleClamped(static_cast<int>(x) + 1, static_cast<int>(y)),
          sampleClamped(static_cast<int>(x), static_cast<int>(y) - 1),
          sampleClamped(static_cast<int>(x), static_cast<int>(y) + 1)};
      math::Vector2d sum(0.0, 0.0);
      int validCount = 0;
      for (const auto &v : n)
      {
        if (v.X() >= 0.0 && v.Y() >= 0.0)
        {
          sum += v;
          ++validCount;
        }
      }
      if (validCount > 0)
        filledMap[idx] = sum / static_cast<double>(validCount);
    }
  }

  // Compute barrel crop scale (matching OgreDistortionPass::CalculateAndApplyDistortionScale)
  math::Vector2d distScale(1.0, 1.0);
  if (this->k1 < 0.0)
  {
    const math::Vector2d bA = BrownDistort(
        math::Vector2d(0.0, 0.0), this->lensCenter,
        this->k1, this->k2, this->k3, this->p1, this->p2,
        static_cast<double>(texSize), focalLength);
    const math::Vector2d bB = BrownDistort(
        math::Vector2d(1.0, 1.0), this->lensCenter,
        this->k1, this->k2, this->k3, this->p1, this->p2,
        static_cast<double>(texSize), focalLength);
    const math::Vector2d s = bB - bA;
    if (s.X() >= 1e-7 && s.Y() >= 1e-7)
      distScale = s;
  }

  const size_t outN = static_cast<size_t>(_width) * _height;
  this->lutSrcX.assign(outN, -1.0f);
  this->lutSrcY.assign(outN, -1.0f);

  for (unsigned int y = 0; y < _height; ++y)
  {
    const double v = (static_cast<double>(y) + 0.5) / static_cast<double>(_height);
    const double mv = (v - this->lensCenter.Y()) * distScale.Y() +
                      this->lensCenter.Y();
    for (unsigned int x = 0; x < _width; ++x)
    {
      const double u = (static_cast<double>(x) + 0.5) / static_cast<double>(_width);
      const double mu = (u - this->lensCenter.X()) * distScale.X() +
                        this->lensCenter.X();
      const size_t outIdx = static_cast<size_t>(y) * _width + x;
      if (mu < 0.0 || mu >= 1.0 || mv < 0.0 || mv >= 1.0)
        continue;

      const double fx = mu * static_cast<double>(texSize) - 0.5;
      const double fy = mv * static_cast<double>(texSize) - 0.5;
      const int x0 = std::clamp(static_cast<int>(std::floor(fx)), 0,
                                static_cast<int>(texSize) - 1);
      const int y0 = std::clamp(static_cast<int>(std::floor(fy)), 0,
                                static_cast<int>(texSize) - 1);
      const int x1 = std::min(x0 + 1, static_cast<int>(texSize) - 1);
      const int y1 = std::min(y0 + 1, static_cast<int>(texSize) - 1);
      const double tx = std::clamp(fx - x0, 0.0, 1.0);
      const double ty = std::clamp(fy - y0, 0.0, 1.0);

      const auto &p00 = filledMap[static_cast<size_t>(y0) * texSize + x0];
      const auto &p10 = filledMap[static_cast<size_t>(y0) * texSize + x1];
      const auto &p01 = filledMap[static_cast<size_t>(y1) * texSize + x0];
      const auto &p11 = filledMap[static_cast<size_t>(y1) * texSize + x1];

      if (p00.X() < 0.0 || p10.X() < 0.0 || p01.X() < 0.0 || p11.X() < 0.0)
      {
        const auto &nearest = filledMap[
            static_cast<size_t>(std::clamp(
                static_cast<int>(std::llround(mv * (texSize - 1))),
                0, static_cast<int>(texSize) - 1)) * texSize +
            static_cast<size_t>(std::clamp(
                static_cast<int>(std::llround(mu * (texSize - 1))),
                0, static_cast<int>(texSize) - 1))];
        if (nearest.X() >= 0.0 && nearest.Y() >= 0.0)
        {
          this->lutSrcX[outIdx] = static_cast<float>(
              nearest.X() * static_cast<double>(_width) - 0.5);
          this->lutSrcY[outIdx] = static_cast<float>(
              nearest.Y() * static_cast<double>(_height) - 0.5);
        }
        continue;
      }

      const double su = (p00.X() * (1.0 - tx) + p10.X() * tx) * (1.0 - ty) +
                        (p01.X() * (1.0 - tx) + p11.X() * tx) * ty;
      const double sv = (p00.Y() * (1.0 - tx) + p10.Y() * tx) * (1.0 - ty) +
                        (p01.Y() * (1.0 - tx) + p11.Y() * tx) * ty;
      this->lutSrcX[outIdx] =
          static_cast<float>(su * static_cast<double>(_width) - 0.5);
      this->lutSrcY[outIdx] =
          static_cast<float>(sv * static_cast<double>(_height) - 0.5);
    }
  }
}

void RemoteDistortionPass::ApplyToColorImage(
    const CameraPtr &_camera,
    uint8_t *_pixels,
    unsigned int _width,
    unsigned int _height,
    PixelFormat _format) const
{
  if (!this->ModifiesColor() || !_pixels || _width == 0 || _height == 0)
    return;

  const double hfov = _camera ? _camera->HFOV().Radian() : (GZ_PI / 3.0);
  std::lock_guard<std::mutex> lk(this->lutMtx);
  this->EnsureLutLocked(_width, _height, hfov);

  const unsigned int bpp = PixelUtil::BytesPerPixel(_format);
  if (bpp == 0)
    return;
  const size_t totalBytes = static_cast<size_t>(_width) * _height * bpp;
  std::vector<uint8_t> src(_pixels, _pixels + totalBytes);

  if (_format == PF_L16)
  {
    const auto *s16 = reinterpret_cast<const uint16_t *>(src.data());
    auto *d16 = reinterpret_cast<uint16_t *>(_pixels);
    for (unsigned int y = 0; y < _height; ++y)
    {
      for (unsigned int x = 0; x < _width; ++x)
      {
        const size_t idx = static_cast<size_t>(y) * _width + x;
        const float sx = this->lutSrcX[idx];
        const float sy = this->lutSrcY[idx];
        if (sx < 0.0f || sy < 0.0f ||
            sx > static_cast<float>(_width - 1) ||
            sy > static_cast<float>(_height - 1))
        {
          d16[idx] = 0u;
          continue;
        }
        const int x0 = std::clamp(static_cast<int>(std::floor(sx)), 0,
                                  static_cast<int>(_width) - 1);
        const int y0 = std::clamp(static_cast<int>(std::floor(sy)), 0,
                                  static_cast<int>(_height) - 1);
        const int x1 = std::min(x0 + 1, static_cast<int>(_width) - 1);
        const int y1 = std::min(y0 + 1, static_cast<int>(_height) - 1);
        const float tx = sx - static_cast<float>(x0);
        const float ty = sy - static_cast<float>(y0);
        const float v00 = static_cast<float>(s16[static_cast<size_t>(y0) * _width + x0]);
        const float v10 = static_cast<float>(s16[static_cast<size_t>(y0) * _width + x1]);
        const float v01 = static_cast<float>(s16[static_cast<size_t>(y1) * _width + x0]);
        const float v11 = static_cast<float>(s16[static_cast<size_t>(y1) * _width + x1]);
        const float v = (v00 * (1.0f - tx) + v10 * tx) * (1.0f - ty) +
                        (v01 * (1.0f - tx) + v11 * tx) * ty;
        d16[idx] = static_cast<uint16_t>(ClampF(std::round(v), 0.0f, 65535.0f));
      }
    }
    return;
  }

  if (_format == PF_FLOAT32_R)
  {
    const auto *sf = reinterpret_cast<const float *>(src.data());
    auto *df = reinterpret_cast<float *>(_pixels);
    for (unsigned int y = 0; y < _height; ++y)
    {
      for (unsigned int x = 0; x < _width; ++x)
      {
        const size_t idx = static_cast<size_t>(y) * _width + x;
        const float sx = this->lutSrcX[idx];
        const float sy = this->lutSrcY[idx];
        if (sx < 0.0f || sy < 0.0f ||
            sx > static_cast<float>(_width - 1) ||
            sy > static_cast<float>(_height - 1))
        {
          df[idx] = 0.0f;
          continue;
        }
        const int x0 = std::clamp(static_cast<int>(std::floor(sx)), 0,
                                  static_cast<int>(_width) - 1);
        const int y0 = std::clamp(static_cast<int>(std::floor(sy)), 0,
                                  static_cast<int>(_height) - 1);
        const int x1 = std::min(x0 + 1, static_cast<int>(_width) - 1);
        const int y1 = std::min(y0 + 1, static_cast<int>(_height) - 1);
        const float tx = sx - static_cast<float>(x0);
        const float ty = sy - static_cast<float>(y0);
        const float v00 = sf[static_cast<size_t>(y0) * _width + x0];
        const float v10 = sf[static_cast<size_t>(y0) * _width + x1];
        const float v01 = sf[static_cast<size_t>(y1) * _width + x0];
        const float v11 = sf[static_cast<size_t>(y1) * _width + x1];
        df[idx] = (v00 * (1.0f - tx) + v10 * tx) * (1.0f - ty) +
                  (v01 * (1.0f - tx) + v11 * tx) * ty;
      }
    }
    return;
  }

  // 8-bit per channel formats (PF_R8G8B8, PF_R8G8B8A8, PF_B8G8R8, PF_L8)
  const unsigned int ch = bpp;
  for (unsigned int y = 0; y < _height; ++y)
  {
    for (unsigned int x = 0; x < _width; ++x)
    {
      const size_t idx = static_cast<size_t>(y) * _width + x;
      uint8_t *dst = _pixels + idx * ch;
      const float sx = this->lutSrcX[idx];
      const float sy = this->lutSrcY[idx];
      if (sx < 0.0f || sy < 0.0f ||
          sx > static_cast<float>(_width - 1) ||
          sy > static_cast<float>(_height - 1))
      {
        for (unsigned int c = 0; c < ch; ++c)
          dst[c] = (c == 3u) ? 255u : 0u;
        continue;
      }
      const int x0 = std::clamp(static_cast<int>(std::floor(sx)), 0,
                                static_cast<int>(_width) - 1);
      const int y0 = std::clamp(static_cast<int>(std::floor(sy)), 0,
                                static_cast<int>(_height) - 1);
      const int x1 = std::min(x0 + 1, static_cast<int>(_width) - 1);
      const int y1 = std::min(y0 + 1, static_cast<int>(_height) - 1);
      const float tx = sx - static_cast<float>(x0);
      const float ty = sy - static_cast<float>(y0);

      const uint8_t *s00 = src.data() + (static_cast<size_t>(y0) * _width + x0) * ch;
      const uint8_t *s10 = src.data() + (static_cast<size_t>(y0) * _width + x1) * ch;
      const uint8_t *s01 = src.data() + (static_cast<size_t>(y1) * _width + x0) * ch;
      const uint8_t *s11 = src.data() + (static_cast<size_t>(y1) * _width + x1) * ch;
      for (unsigned int c = 0; c < ch; ++c)
      {
        const float v =
            (s00[c] * (1.0f - tx) + s10[c] * tx) * (1.0f - ty) +
            (s01[c] * (1.0f - tx) + s11[c] * tx) * ty;
        dst[c] = static_cast<uint8_t>(ClampF(std::round(v), 0.0f, 255.0f));
      }
    }
  }
}

//////////////////////////////////////////////////
// RemoteGaussianNoisePass
//////////////////////////////////////////////////
RemoteGaussianNoisePass::RemoteGaussianNoisePass()
{
  static std::atomic<uint32_t> seedCounter{1u};
  std::random_device rd;
  this->rng.seed(rd() ^ (seedCounter.fetch_add(1u, std::memory_order_relaxed) * 2654435761u));
}

RemoteGaussianNoisePass::~RemoteGaussianNoisePass() = default;

bool RemoteGaussianNoisePass::ModifiesColor() const
{
  return this->enabled &&
      (!math::equal(this->mean, 0.0) || !math::equal(this->stdDev, 0.0));
}

bool RemoteGaussianNoisePass::ModifiesDepth() const
{
  return this->ModifiesColor();
}

bool RemoteGaussianNoisePass::ModifiesThermal() const
{
  return this->ModifiesColor();
}

void RemoteGaussianNoisePass::ApplyToColorImage(
    const CameraPtr &,
    uint8_t *_pixels,
    unsigned int _width,
    unsigned int _height,
    PixelFormat _format) const
{
  if (!this->ModifiesColor() || !_pixels || _width == 0 || _height == 0)
    return;

  const size_t n = static_cast<size_t>(_width) * _height;
  std::lock_guard<std::mutex> lk(this->rngMtx);
  std::normal_distribution<float> dist(
      static_cast<float>(this->mean),
      static_cast<float>(std::max(0.0, this->stdDev)));

  if (_format == PF_L16)
  {
    auto *p16 = reinterpret_cast<uint16_t *>(_pixels);
    for (size_t i = 0; i < n; ++i)
    {
      const float v = static_cast<float>(p16[i]) + dist(this->rng) * 65535.0f;
      p16[i] = static_cast<uint16_t>(ClampF(std::round(v), 0.0f, 65535.0f));
    }
    return;
  }

  if (_format == PF_FLOAT32_R)
  {
    auto *pf = reinterpret_cast<float *>(_pixels);
    for (size_t i = 0; i < n; ++i)
      pf[i] = ClampF(pf[i] + dist(this->rng), 0.0f, 1.0f);
    return;
  }

  const unsigned int bpp = PixelUtil::BytesPerPixel(_format);
  if (bpp == 0)
    return;
  const unsigned int colorCh = (bpp == 4u) ? 3u : bpp;
  for (size_t i = 0; i < n; ++i)
  {
    const float delta = dist(this->rng) * 255.0f;
    uint8_t *px = _pixels + i * bpp;
    for (unsigned int c = 0; c < colorCh; ++c)
    {
      px[c] = static_cast<uint8_t>(
          ClampF(std::round(static_cast<float>(px[c]) + delta), 0.0f, 255.0f));
    }
  }
}

void RemoteGaussianNoisePass::ApplyToDepthImage(
    const CameraPtr &_camera,
    float *_depth,
    unsigned int _width,
    unsigned int _height) const
{
  if (!this->ModifiesDepth() || !_depth || _width == 0 || _height == 0)
    return;

  const size_t n = static_cast<size_t>(_width) * _height;
  const float nearClip = _camera ? static_cast<float>(_camera->NearClipPlane()) : 0.0f;
  const float farClip = _camera ? static_cast<float>(_camera->FarClipPlane()) : 1e6f;
  std::lock_guard<std::mutex> lk(this->rngMtx);
  std::normal_distribution<float> dist(
      static_cast<float>(this->mean),
      static_cast<float>(std::max(0.0, this->stdDev)));

  for (size_t i = 0; i < n; ++i)
  {
    const float d = _depth[i];
    if (!std::isfinite(d))
      continue;
    const float noisy = d + dist(this->rng);
    if (noisy < nearClip)
      _depth[i] = -math::INF_F;
    else if (noisy > farClip)
      _depth[i] = math::INF_F;
    else
      _depth[i] = noisy;
  }
}

void RemoteGaussianNoisePass::ApplyToThermalImage(
    const CameraPtr &,
    uint16_t *_thermal,
    unsigned int _width,
    unsigned int _height,
    PixelFormat _format) const
{
  if (!this->ModifiesThermal() || !_thermal || _width == 0 || _height == 0)
    return;

  const size_t n = static_cast<size_t>(_width) * _height;
  const float maxVal = (_format == PF_L8) ? 255.0f : 65535.0f;
  std::lock_guard<std::mutex> lk(this->rngMtx);
  std::normal_distribution<float> dist(
      static_cast<float>(this->mean),
      static_cast<float>(std::max(0.0, this->stdDev)));

  for (size_t i = 0; i < n; ++i)
  {
    const float v = static_cast<float>(_thermal[i]) + dist(this->rng) * maxVal;
    _thermal[i] = static_cast<uint16_t>(ClampF(std::round(v), 0.0f, maxVal));
  }
}

//////////////////////////////////////////////////
// RemoteLensFlarePass
//////////////////////////////////////////////////
RemoteLensFlarePass::RemoteLensFlarePass()
{
  this->afterStitching = true;
}

RemoteLensFlarePass::~RemoteLensFlarePass()
{
  this->Destroy();
}

void RemoteLensFlarePass::Init(ScenePtr _scene)
{
  this->flareScene = _scene;
  if (_scene)
    this->rayQuery = _scene->CreateRayQuery();
}

void RemoteLensFlarePass::Destroy()
{
  this->rayQuery.reset();
  this->flareScene.reset();
  this->light.reset();
  this->hasCachedLight = false;
}

void RemoteLensFlarePass::PreRender(const CameraPtr &)
{
  this->hasCachedLight = false;
  if (!this->enabled || !this->light)
    return;

  if (auto *dirLight = dynamic_cast<DirectionalLight *>(this->light.get()))
  {
    this->cachedLightWorldPos =
        -(this->light->WorldPose().Rot() * dirLight->Direction()) * 100000.0;
  }
  else
  {
    this->cachedLightWorldPos = this->light->WorldPose().Pos();
  }
  this->hasCachedLight = true;
}

void RemoteLensFlarePass::SetScale(double _scale)
{
  this->scale = _scale;
}

double RemoteLensFlarePass::Scale() const
{
  return this->scale;
}

void RemoteLensFlarePass::SetColor(const math::Vector3d &_color)
{
  this->color = _color;
}

const math::Vector3d &RemoteLensFlarePass::Color() const
{
  return this->color;
}

void RemoteLensFlarePass::SetOcclusionSteps(uint32_t _occlusionSteps)
{
  this->occlusionSteps = _occlusionSteps;
}

uint32_t RemoteLensFlarePass::OcclusionSteps() const
{
  return this->occlusionSteps;
}

bool RemoteLensFlarePass::ModifiesColor() const
{
  return this->enabled && this->light != nullptr && this->scale > 0.0;
}

double RemoteLensFlarePass::ComputeOcclusionScale(
    const CameraPtr &_camera,
    const math::Vector3d &_lightNdc,
    const math::Vector3d &_lightWorldPos) const
{
  if (this->occlusionSteps == 0u || !this->rayQuery || !_camera)
    return this->scale;

  const math::Vector3d camPos = _camera->WorldPosition();
  const double lightDistSq = (_lightWorldPos - camPos).SquaredLength();

  this->rayQuery->SetFromCamera(
      _camera, math::Vector2d(_lightNdc.X(), _lightNdc.Y()));
  RayQueryResult centerRes = this->rayQuery->ClosestPoint(false);
  if (centerRes.distance >= 0.0 &&
      (centerRes.point - camPos).SquaredLength() < lightDistSq)
  {
    return 0.0;
  }

  const double halfSize = 0.05 * this->scale;
  const double steps = static_cast<double>(this->occlusionSteps);
  const double stepSize = (halfSize * 2.0) / steps;
  unsigned int rays = 0u;
  unsigned int occluded = 0u;
  for (double y = _lightNdc.Y() - halfSize; y < _lightNdc.Y() + halfSize;
       y += stepSize)
  {
    for (double x = _lightNdc.X() - halfSize; x < _lightNdc.X() + halfSize;
         x += stepSize)
    {
      this->rayQuery->SetFromCamera(_camera, math::Vector2d(x, y));
      RayQueryResult res = this->rayQuery->ClosestPoint(false);
      if (res.distance >= 0.0 &&
          (res.point - camPos).SquaredLength() < lightDistSq)
      {
        ++occluded;
      }
      ++rays;
    }
  }
  if (rays == 0u)
    return this->scale;
  return (static_cast<double>(rays - occluded) / static_cast<double>(rays)) *
         this->scale;
}

void RemoteLensFlarePass::ApplyToColorImage(
    const CameraPtr &_camera,
    uint8_t *_pixels,
    unsigned int _width,
    unsigned int _height,
    PixelFormat _format) const
{
  if (!this->ModifiesColor() || !_camera || !_pixels ||
      _width == 0 || _height == 0)
  {
    return;
  }

  math::Vector3d lightWorldPos = this->cachedLightWorldPos;
  if (!this->hasCachedLight && this->light)
  {
    if (auto *dirLight = dynamic_cast<DirectionalLight *>(this->light.get()))
    {
      lightWorldPos =
          -(this->light->WorldPose().Rot() * dirLight->Direction()) * 100000.0;
    }
    else
    {
      lightWorldPos = this->light->WorldPose().Pos();
    }
  }

  const math::Matrix4d viewProj =
      _camera->ProjectionMatrix() * _camera->ViewMatrix();
  const double px = viewProj(0, 0) * lightWorldPos.X() +
                    viewProj(0, 1) * lightWorldPos.Y() +
                    viewProj(0, 2) * lightWorldPos.Z() + viewProj(0, 3);
  const double py = viewProj(1, 0) * lightWorldPos.X() +
                    viewProj(1, 1) * lightWorldPos.Y() +
                    viewProj(1, 2) * lightWorldPos.Z() + viewProj(1, 3);
  const double pz = viewProj(2, 0) * lightWorldPos.X() +
                    viewProj(2, 1) * lightWorldPos.Y() +
                    viewProj(2, 2) * lightWorldPos.Z() + viewProj(2, 3);
  const double pw = viewProj(3, 0) * lightWorldPos.X() +
                    viewProj(3, 1) * lightWorldPos.Y() +
                    viewProj(3, 2) * lightWorldPos.Z() + viewProj(3, 3);

  if (pw <= 1e-6)
    return;

  const math::Vector3d lightNdc(px / pw, py / pw, pz + std::abs(pw));
  if (lightNdc.Z() < 0.0)
    return;

  const double effScale =
      this->ComputeOcclusionScale(_camera, lightNdc, lightWorldPos);
  if (effScale <= 1e-6)
    return;

  const double aspect = static_cast<double>(_width) / static_cast<double>(_height);
  const math::Vector2d pos(
      lightNdc.X() * 0.5 * aspect, -lightNdc.Y() * 0.5);

  const bool isBgr = (_format == PF_B8G8R8);
  const bool isL8 = (_format == PF_L8);
  const bool isL16 = (_format == PF_L16);
  const unsigned int bpp = PixelUtil::BytesPerPixel(_format);
  if (bpp == 0)
    return;

  for (unsigned int y = 0; y < _height; ++y)
  {
    const double v = (static_cast<double>(y) + 0.5) / static_cast<double>(_height) - 0.5;
    for (unsigned int x = 0; x < _width; ++x)
    {
      const double u = ((static_cast<double>(x) + 0.5) / static_cast<double>(_width) - 0.5) * aspect;
      const math::Vector3d f = EvalLensFlare(math::Vector2d(u, v), pos, effScale);
      const float fr = static_cast<float>(f.X() * this->color.X());
      const float fg = static_cast<float>(f.Y() * this->color.Y());
      const float fb = static_cast<float>(f.Z() * this->color.Z());
      const size_t idx = static_cast<size_t>(y) * _width + x;

      if (isL16)
      {
        auto *p16 = reinterpret_cast<uint16_t *>(_pixels);
        const float lum = (0.299f * fr + 0.587f * fg + 0.114f * fb) * 65535.0f;
        p16[idx] = static_cast<uint16_t>(
            ClampF(static_cast<float>(p16[idx]) + lum, 0.0f, 65535.0f));
      }
      else if (isL8)
      {
        const float lum = (0.299f * fr + 0.587f * fg + 0.114f * fb) * 255.0f;
        _pixels[idx] = static_cast<uint8_t>(
            ClampF(static_cast<float>(_pixels[idx]) + lum, 0.0f, 255.0f));
      }
      else if (_format == PF_FLOAT32_R)
      {
        auto *pf = reinterpret_cast<float *>(_pixels);
        pf[idx] = ClampF(pf[idx] + (0.299f * fr + 0.587f * fg + 0.114f * fb),
                         0.0f, 1.0f);
      }
      else if (bpp >= 3u)
      {
        uint8_t *pxPtr = _pixels + idx * bpp;
        const float c0 = (isBgr ? fb : fr) * 255.0f;
        const float c1 = fg * 255.0f;
        const float c2 = (isBgr ? fr : fb) * 255.0f;
        pxPtr[0] = static_cast<uint8_t>(
            ClampF(static_cast<float>(pxPtr[0]) + c0, 0.0f, 255.0f));
        pxPtr[1] = static_cast<uint8_t>(
            ClampF(static_cast<float>(pxPtr[1]) + c1, 0.0f, 255.0f));
        pxPtr[2] = static_cast<uint8_t>(
            ClampF(static_cast<float>(pxPtr[2]) + c2, 0.0f, 255.0f));
      }
    }
  }
}

//////////////////////////////////////////////////
void gz::rendering::RegisterRemoteRenderPasses(
    const RenderPassSystemPtr &_rpSystem)
{
  if (!_rpSystem)
    return;
  static RemoteRenderPassFactoryT<RemoteDistortionPass> distortionFactory;
  static RemoteRenderPassFactoryT<RemoteGaussianNoisePass> noiseFactory;
  static RemoteRenderPassFactoryT<RemoteLensFlarePass> flareFactory;
  _rpSystem->RegisterLocal<DistortionPass>(&distortionFactory);
  _rpSystem->RegisterLocal<GaussianNoisePass>(&noiseFactory);
  _rpSystem->RegisterLocal<LensFlarePass>(&flareFactory);
}
