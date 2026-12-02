// Copyright (c) 2026 Carnegie Mellon University
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

#include "pas_ros_bridge/conversions.hpp"

using namespace pas_ros_bridge;

namespace {

// Expected values were produced by the legacy ms_airsim_ros_bridge
// _ned_vec_to_enu / _ned_quat_to_enu functions (extracted with ast from
// simulation/ms-airsim/ros_ws/src/ms_airsim_ros_bridge/ms_airsim_ros_bridge/
// bridge_node.py on 2026-11-30): both bridges must publish identical
// odom_ground_truth for the same kinematics.
constexpr double kTol = 1e-12;

void ExpectQuat(const Quat& q, double x, double y, double z, double w) {
  EXPECT_NEAR(q.x, x, kTol);
  EXPECT_NEAR(q.y, y, kTol);
  EXPECT_NEAR(q.z, z, kTol);
  EXPECT_NEAR(q.w, w, kTol);
}

std::uint16_t FloatToHalfBits(float f) {
  // Reference encoder for ±0 and normal-range values only (tests below).
  std::uint32_t b;
  std::memcpy(&b, &f, 4);
  const std::uint32_t sign = (b >> 16) & 0x8000u;
  if ((b & 0x7FFFFFFFu) == 0) return static_cast<std::uint16_t>(sign);
  const int exp = static_cast<int>((b >> 23) & 0xFF) - 127 + 15;
  const std::uint32_t mant = (b >> 13) & 0x3FFu;
  return static_cast<std::uint16_t>(sign | (static_cast<std::uint32_t>(exp) << 10) | mant);
}

}  // namespace

TEST(Frames, NedVectorMatchesLegacy) {
  const Vec3 v = NedToEnu({1.5, -2.25, -3.0});
  EXPECT_DOUBLE_EQ(v.x, -2.25);
  EXPECT_DOUBLE_EQ(v.y, 1.5);
  EXPECT_DOUBLE_EQ(v.z, 3.0);
}

TEST(Frames, IdentityQuatMatchesLegacy) {
  // Nose north, level (NED identity) → facing +y in ENU (yaw +90°).
  ExpectQuat(NedFrdToEnuFlu({1, 0, 0, 0}), -0.0, 0.0, -0.70710678118654746, -0.70710678118654746);
}

TEST(Frames, GeneralQuatMatchesLegacy) {
  // roll 5°, pitch 10°, yaw 30° (NED/FRD)
  const Quat q{0.96231828515262297, 0.019436667336159463, 0.095352424550506409,
               0.25391661851111352};
  ExpectQuat(NedFrdToEnuFlu(q), -0.081168145279307144, 0.053680546725176283,
             -0.50091562228606334, -0.86000794789639534);
}

TEST(Frames, FrdToFluFlipsYZ) {
  const Vec3 v = FrdToFlu({1, 2, 3});
  EXPECT_EQ(v.x, 1);
  EXPECT_EQ(v.y, -2);
  EXPECT_EQ(v.z, -3);
}

TEST(Frames, RotateAndConjugateRoundTrip) {
  const double h = std::sqrt(0.5);
  const Quat yaw90{h, 0, 0, h};  // +90° about z
  const Vec3 r = Rotate(yaw90, {1, 0, 0});
  EXPECT_NEAR(r.x, 0, kTol);
  EXPECT_NEAR(r.y, 1, kTol);
  const Vec3 back = Rotate(Conjugate(yaw90), r);
  EXPECT_NEAR(back.x, 1, kTol);
  EXPECT_NEAR(back.y, 0, kTol);
}

TEST(Depth, HalfDecodesExactly) {
  for (float f : {0.0f, 0.5f, 1.0f, 2.75f, 10.0f, 123.5f, 65504.0f}) {
    EXPECT_EQ(HalfToFloat(FloatToHalfBits(f)), f) << f;
  }
  EXPECT_EQ(HalfToFloat(0x0001), std::ldexp(1.0f, -24));  // smallest subnormal
  EXPECT_EQ(HalfToFloat(0x03FF), std::ldexp(1023.0f, -24));
  EXPECT_TRUE(std::isinf(HalfToFloat(0x7C00)));
  EXPECT_TRUE(std::signbit(HalfToFloat(0x8000)));
}

TEST(Depth, NoReturnBecomesNaN) {
  // Little-endian binary16: 4.0 m, +inf (sky), NaN, 0.25 m.
  const std::uint16_t vals[] = {FloatToHalfBits(4.0f), 0x7C00, 0x7E00, FloatToHalfBits(0.25f)};
  std::vector<std::uint8_t> bytes;
  for (auto v : vals) {
    bytes.push_back(static_cast<std::uint8_t>(v & 0xFF));
    bytes.push_back(static_cast<std::uint8_t>(v >> 8));
  }
  float out[4];
  Depth16ToFloat32(bytes.data(), 4, out);
  EXPECT_EQ(out[0], 4.0f);
  EXPECT_TRUE(std::isnan(out[1]));
  EXPECT_TRUE(std::isnan(out[2]));
  EXPECT_EQ(out[3], 0.25f);
}

TEST(CameraInfo, IntrinsicsMatchProjectAirSimModel) {
  const Intrinsics k = IntrinsicsFromFov(480, 300, 90.0);
  EXPECT_NEAR(k.fx, 240.0, 1e-9);  // w / (2 tan 45°)
  EXPECT_EQ(k.fy, k.fx);
  EXPECT_EQ(k.cx, 240.0);
  EXPECT_EQ(k.cy, 150.0);
}

TEST(CameraInfo, StereoProjectionCarriesBaseline) {
  const Intrinsics k = IntrinsicsFromFov(480, 300, 90.0);
  const auto left = MakeCameraInfo(k, 0.12, false, "camera_left");
  const auto right = MakeCameraInfo(k, 0.12, true, "camera_right");
  EXPECT_EQ(left.header.frame_id, "camera_left");
  EXPECT_EQ(left.distortion_model, "plumb_bob");
  EXPECT_EQ(left.k[0], k.fx);
  EXPECT_EQ(left.k[2], k.cx);
  // P = [K | 0] for the left camera — never identity (upstream's bug).
  EXPECT_EQ(left.p[0], k.fx);
  EXPECT_EQ(left.p[3], 0.0);
  // REP-104: right camera P[0,3] = -fx * baseline.
  EXPECT_NEAR(right.p[3], -k.fx * 0.12, 1e-12);
  EXPECT_NEAR(-right.p[3] / right.p[0], 0.12, 1e-12);  // what stereo_image_proc reads
}
