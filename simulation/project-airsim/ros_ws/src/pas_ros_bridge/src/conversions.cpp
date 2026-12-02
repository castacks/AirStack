// Copyright (c) 2026 Carnegie Mellon University
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include "pas_ros_bridge/conversions.hpp"

#include <cmath>
#include <cstring>
#include <limits>

namespace pas_ros_bridge {

namespace {
constexpr double kSqrt2Inv = 0.70710678118654752440;
}  // namespace

Vec3 NedToEnu(const Vec3& v) { return {v.y, v.x, -v.z}; }

Quat NedFrdToEnuFlu(const Quat& q) {
  // Expanded product of 180° about (1,1,0)/√2 (NED→ENU), q, and 180° about +X
  // (FLU→FRD); identical to ms_airsim_ros_bridge._ned_quat_to_enu.
  return {
      -kSqrt2Inv * (q.w + q.z),
      -kSqrt2Inv * (q.x + q.y),
      kSqrt2Inv * (q.y - q.x),
      kSqrt2Inv * (q.z - q.w),
  };
}

Vec3 FrdToFlu(const Vec3& v) { return {v.x, -v.y, -v.z}; }

Quat Conjugate(const Quat& q) { return {q.w, -q.x, -q.y, -q.z}; }

Vec3 Rotate(const Quat& q, const Vec3& v) {
  // v' = v + 2w (u × v) + 2 u × (u × v), u = (x, y, z)
  const double ux = q.x, uy = q.y, uz = q.z;
  const double tx = 2.0 * (uy * v.z - uz * v.y);
  const double ty = 2.0 * (uz * v.x - ux * v.z);
  const double tz = 2.0 * (ux * v.y - uy * v.x);
  return {
      v.x + q.w * tx + (uy * tz - uz * ty),
      v.y + q.w * ty + (uz * tx - ux * tz),
      v.z + q.w * tz + (ux * ty - uy * tx),
  };
}

float HalfToFloat(std::uint16_t h) {
  const std::uint32_t sign = static_cast<std::uint32_t>(h & 0x8000u) << 16;
  std::uint32_t exponent = (h >> 10) & 0x1Fu;
  std::uint32_t mantissa = h & 0x3FFu;
  std::uint32_t bits;
  if (exponent == 0) {
    if (mantissa == 0) {
      bits = sign;  // ±0
    } else {
      // Subnormal: normalise.
      exponent = 1;
      while ((mantissa & 0x400u) == 0) {
        mantissa <<= 1;
        --exponent;
      }
      mantissa &= 0x3FFu;
      bits = sign | ((exponent + (127 - 15)) << 23) | (mantissa << 13);
    }
  } else if (exponent == 0x1F) {
    bits = sign | 0x7F800000u | (mantissa << 13);  // inf / NaN
  } else {
    bits = sign | ((exponent + (127 - 15)) << 23) | (mantissa << 13);
  }
  float out;
  std::memcpy(&out, &bits, sizeof(out));
  return out;
}

void Depth16ToFloat32(const std::uint8_t* src, std::size_t n_pixels, float* dst) {
  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (std::size_t i = 0; i < n_pixels; ++i) {
    const std::uint16_t h =
        static_cast<std::uint16_t>(src[2 * i]) |
        static_cast<std::uint16_t>(static_cast<std::uint16_t>(src[2 * i + 1]) << 8);
    // Exponent all-ones = inf or NaN = no return.
    dst[i] = ((h & 0x7C00u) == 0x7C00u) ? nan : HalfToFloat(h);
  }
}

Intrinsics IntrinsicsFromFov(std::uint32_t width, std::uint32_t height, double fov_deg) {
  Intrinsics k;
  k.width = width;
  k.height = height;
  k.fx = static_cast<double>(width) / (2.0 * std::tan(fov_deg * M_PI / 360.0));
  k.fy = k.fx;
  k.cx = static_cast<double>(width) / 2.0;
  k.cy = static_cast<double>(height) / 2.0;
  return k;
}

sensor_msgs::msg::CameraInfo MakeCameraInfo(const Intrinsics& k, double baseline_m,
                                            bool is_right, const std::string& frame_id) {
  sensor_msgs::msg::CameraInfo info;
  info.header.frame_id = frame_id;
  info.width = k.width;
  info.height = k.height;
  info.distortion_model = "plumb_bob";
  info.d.assign(5, 0.0);
  info.k = {k.fx, 0.0, k.cx, 0.0, k.fy, k.cy, 0.0, 0.0, 1.0};
  info.r = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
  const double tx = is_right ? -k.fx * baseline_m : 0.0;
  info.p = {k.fx, 0.0, k.cx, tx, 0.0, k.fy, k.cy, 0.0, 0.0, 0.0, 1.0, 0.0};
  return info;
}

}  // namespace pas_ros_bridge
