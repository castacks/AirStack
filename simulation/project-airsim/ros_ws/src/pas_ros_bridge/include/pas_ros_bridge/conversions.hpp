// Copyright (c) 2026 Carnegie Mellon University
// SPDX-License-Identifier: BSD-3-Clause-Clear
//
// Pure conversions between Project AirSim's conventions and ROS's.
//
// Project AirSim: world NED, body FRD, depth as IEEE-754 binary16 metres
// (little-endian, +inf = no return), pinhole cameras with fx = fy =
// w / (2 tan(fov/2)) and the principal point at the image centre.
// ROS / AirStack: world ENU, body FLU, depth 32FC1 metres with NaN = no
// return, REP-103/104 camera_info.
//
// The NED→ENU math is the same as the legacy ms_airsim_ros_bridge
// (_ned_vec_to_enu / _ned_quat_to_enu); test/test_conversions.cpp pins
// numerically identical outputs on shared fixtures.
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include <sensor_msgs/msg/camera_info.hpp>

namespace pas_ros_bridge {

struct Vec3 {
  double x{0.0}, y{0.0}, z{0.0};
};

struct Quat {
  double w{1.0}, x{0.0}, y{0.0}, z{0.0};
};

// World-frame vector (position / velocity) NED → ENU.
Vec3 NedToEnu(const Vec3& v);

// Body-FRD-in-world-NED orientation → body-FLU-in-world-ENU.
// q_enu = q_NED_TO_ENU * q_ned * q_FLU_TO_FRD.
Quat NedFrdToEnuFlu(const Quat& q);

// Body-frame vector FRD → FLU (also sensor-frame points).
Vec3 FrdToFlu(const Vec3& v);

// Rotate v by unit quaternion q (q v q*).
Vec3 Rotate(const Quat& q, const Vec3& v);
Quat Conjugate(const Quat& q);

// IEEE-754 binary16 → float (handles subnormals, inf, NaN).
float HalfToFloat(std::uint16_t h);

// Convert `n_pixels` little-endian binary16 depth values (2 bytes each) to
// float32 metres. +inf / NaN (no return) become quiet NaN, the AirStack
// invalid-depth convention (matches the Isaac and legacy bridges).
void Depth16ToFloat32(const std::uint8_t* src, std::size_t n_pixels, float* dst);

struct Intrinsics {
  std::uint32_t width{0};
  std::uint32_t height{0};
  double fx{0.0}, fy{0.0}, cx{0.0}, cy{0.0};
};

// Intrinsics from image size and horizontal FOV (degrees), Project AirSim's
// camera model (core_sim/src/sensors/camera.cpp).
Intrinsics IntrinsicsFromFov(std::uint32_t width, std::uint32_t height, double fov_deg);

// camera_info for a rectified, undistorted pinhole camera. For the RIGHT
// camera of a stereo pair, P[0,3] = -fx * baseline (REP-104), so
// stereo_image_proc recovers depth; the left camera gets P[0,3] = 0.
// (Upstream Project AirSim publishes P = identity, unstamped, once.)
sensor_msgs::msg::CameraInfo MakeCameraInfo(const Intrinsics& k, double baseline_m,
                                            bool is_right, const std::string& frame_id);

}  // namespace pas_ros_bridge
