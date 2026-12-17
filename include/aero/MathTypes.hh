/*
 * Copyright (C) 2026 ArduPilot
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
 */

#ifndef AERO_MATHTYPES_HH_
#define AERO_MATHTYPES_HH_

#include <cmath>

namespace ardupilot_gazebo
{
namespace aero
{

/// \brief Mathematical constant pi.
constexpr double kPi = 3.14159265358979323846;

/// \brief Degrees to radians conversion factor.
constexpr double kDegToRad = kPi / 180.0;

/// \brief Radians to degrees conversion factor (also 1/deg -> 1/rad).
constexpr double kRadToDeg = 180.0 / kPi;

/// \brief Minimum speed threshold for aerodynamic computations [m/s].
constexpr double kMinSpeedEps = 1e-9;

/// \brief Lightweight 3D vector in SI units (zero external dependencies).
struct Vec3
{
  double x{0.0};
  double y{0.0};
  double z{0.0};

  constexpr Vec3() = default;
  constexpr Vec3(double _x, double _y, double _z)
      : x(_x), y(_y), z(_z)
  {
  }

  constexpr Vec3 operator+(const Vec3 &_rhs) const
  {
    return Vec3(x + _rhs.x, y + _rhs.y, z + _rhs.z);
  }

  constexpr Vec3 operator-(const Vec3 &_rhs) const
  {
    return Vec3(x - _rhs.x, y - _rhs.y, z - _rhs.z);
  }

  constexpr Vec3 operator-() const
  {
    return Vec3(-x, -y, -z);
  }

  constexpr Vec3 operator*(double _s) const
  {
    return Vec3(x * _s, y * _s, z * _s);
  }

  constexpr Vec3 operator/(double _s) const
  {
    return Vec3(x / _s, y / _s, z / _s);
  }

  Vec3 &operator+=(const Vec3 &_rhs)
  {
    x += _rhs.x;
    y += _rhs.y;
    z += _rhs.z;
    return *this;
  }

  Vec3 &operator-=(const Vec3 &_rhs)
  {
    x -= _rhs.x;
    y -= _rhs.y;
    z -= _rhs.z;
    return *this;
  }

  constexpr double Dot(const Vec3 &_rhs) const
  {
    return x * _rhs.x + y * _rhs.y + z * _rhs.z;
  }

  constexpr Vec3 Cross(const Vec3 &_rhs) const
  {
    return Vec3(
        y * _rhs.z - z * _rhs.y,
        z * _rhs.x - x * _rhs.z,
        x * _rhs.y - y * _rhs.x);
  }

  constexpr double NormSq() const
  {
    return x * x + y * y + z * z;
  }

  double Norm() const
  {
    return std::sqrt(NormSq());
  }

  Vec3 Normalized(double _eps = 1e-12) const
  {
    const double n = Norm();
    if (n <= _eps)
    {
      return Vec3(0.0, 0.0, 0.0);
    }
    return Vec3(x / n, y / n, z / n);
  }

  bool IsFinite() const
  {
    return std::isfinite(x) && std::isfinite(y) && std::isfinite(z);
  }
};

inline constexpr Vec3 operator*(double _s, const Vec3 &_v)
{
  return Vec3(_s * _v.x, _s * _v.y, _s * _v.z);
}

/// \brief 6-DoF wrench (force in N, torque in N*m) in FRD body frame.
struct Wrench
{
  Vec3 force{};
  Vec3 torque{};

  constexpr Wrench() = default;
  constexpr Wrench(const Vec3 &_force, const Vec3 &_torque)
      : force(_force), torque(_torque)
  {
  }

  constexpr Wrench operator+(const Wrench &_rhs) const
  {
    return Wrench(force + _rhs.force, torque + _rhs.torque);
  }

  constexpr Wrench operator-(const Wrench &_rhs) const
  {
    return Wrench(force - _rhs.force, torque - _rhs.torque);
  }

  Wrench &operator+=(const Wrench &_rhs)
  {
    force += _rhs.force;
    torque += _rhs.torque;
    return *this;
  }

  bool IsFinite() const
  {
    return force.IsFinite() && torque.IsFinite();
  }
};

/// \brief Singularity-free sign function avoiding 0/0 NaN at alpha == 0.
inline double SgnEps(double _value, double _eps = 1e-12)
{
  if (std::abs(_value) < _eps)
  {
    return 0.0;
  }
  return std::copysign(1.0, _value);
}

/// \brief Numerically stable logistic function 1 / (1 + exp(-x)).
inline double LogisticStable(double _x)
{
  if (_x >= 0.0)
  {
    return 1.0 / (1.0 + std::exp(-_x));
  }
  const double ex = std::exp(_x);
  return ex / (1.0 + ex);
}

/// \brief Overflow-safe stall sigmoid blending function matching upstream
/// AdvancedLiftDrag:
///   sigma = (1 + exp(-M*(a - a_s)) + exp(M*(a + a_s))) /
///           ((1 + exp(-M*(a - a_s))) * (1 + exp(M*(a + a_s))))
///         = 1 - logistic(-M*(a - a_s)) * logistic(M*(a + a_s)).
inline double ComputeStallSigmoid(
    double _alpha, double _alphaStall, double _M = 15.0)
{
  const double a = -_M * (_alpha - _alphaStall);
  const double b = _M * (_alpha + _alphaStall);
  return 1.0 - LogisticStable(a) * LogisticStable(b);
}

}  // namespace aero
}  // namespace ardupilot_gazebo

#endif  // AERO_MATHTYPES_HH_
