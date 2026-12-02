// Copyright (c) 2026 Carnegie Mellon University
// SPDX-License-Identifier: BSD-3-Clause-Clear
//
// Decoders against synthetic payloads packed with the same msgpack layouts
// the server uses (core_sim/src/message/*_message.cpp, MSGPACK_DEFINE_MAP).
#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "msgpack.hpp"
#include "pas_ros_bridge/decode.hpp"

using namespace pas_ros_bridge;

namespace {

struct Packer {
  msgpack::sbuffer buf;
  msgpack::packer<msgpack::sbuffer> pk{buf};
  std::string str() const { return {buf.data(), buf.size()}; }
};

std::string PackImage(std::int64_t stamp, std::uint32_t w, std::uint32_t h, const std::string& enc,
                      const std::vector<std::uint8_t>& data) {
  Packer p;
  p.pk.pack_map(7);
  p.pk.pack(std::string("time_stamp")); p.pk.pack(stamp);
  p.pk.pack(std::string("height")); p.pk.pack(h);
  p.pk.pack(std::string("width")); p.pk.pack(w);
  p.pk.pack(std::string("encoding")); p.pk.pack(enc);
  p.pk.pack(std::string("big_endian")); p.pk.pack(false);
  p.pk.pack(std::string("step")); p.pk.pack(1u);  // the server really sends 1
  p.pk.pack(std::string("data"));
  p.pk.pack_bin(static_cast<std::uint32_t>(data.size()));
  p.pk.pack_bin_body(reinterpret_cast<const char*>(data.data()),
                     static_cast<std::uint32_t>(data.size()));
  return p.str();
}

void PackVec3(msgpack::packer<msgpack::sbuffer>& pk, float x, float y, float z) {
  pk.pack_map(3);
  pk.pack(std::string("x")); pk.pack(x);
  pk.pack(std::string("y")); pk.pack(y);
  pk.pack(std::string("z")); pk.pack(z);
}

std::string PackLidar(std::int64_t stamp, const std::vector<float>& xyz,
                      const std::vector<float>& intensity, float px, float py, float pz,
                      float qw, float qx, float qy, float qz) {
  Packer p;
  p.pk.pack_map(4);
  p.pk.pack(std::string("time_stamp")); p.pk.pack(stamp);
  p.pk.pack(std::string("point_cloud")); p.pk.pack(xyz);
  p.pk.pack(std::string("intensity_cloud")); p.pk.pack(intensity);
  p.pk.pack(std::string("pose"));
  p.pk.pack_map(2);
  p.pk.pack(std::string("position")); PackVec3(p.pk, px, py, pz);
  p.pk.pack(std::string("orientation"));
  p.pk.pack_map(4);
  p.pk.pack(std::string("w")); p.pk.pack(qw);
  p.pk.pack(std::string("x")); p.pk.pack(qx);
  p.pk.pack(std::string("y")); p.pk.pack(qy);
  p.pk.pack(std::string("z")); p.pk.pack(qz);
  return p.str();
}

const float* Points(const sensor_msgs::msg::PointCloud2& c) {
  return reinterpret_cast<const float*>(c.data.data());
}

}  // namespace

TEST(Image, BgrPassesThroughWithComputedStep) {
  std::vector<std::uint8_t> px(4 * 2 * 3);
  for (std::size_t i = 0; i < px.size(); ++i) px[i] = static_cast<std::uint8_t>(i);
  sensor_msgs::msg::Image img;
  std::string err;
  ASSERT_TRUE(DecodeImage(PackImage(1'500'000'000LL, 4, 2, "BGR", px), "camera_left", &img, &err))
      << err;
  EXPECT_EQ(img.encoding, "bgr8");
  EXPECT_EQ(img.step, 12u);
  EXPECT_EQ(img.data, px);
  EXPECT_EQ(img.header.frame_id, "camera_left");
  EXPECT_EQ(img.header.stamp.sec, 1);
  EXPECT_EQ(img.header.stamp.nanosec, 500'000'000u);
}

TEST(Image, DepthBecomes32FC1WithNaN) {
  // 2x1: 2.0 m (0x4000), +inf (0x7C00)
  const std::vector<std::uint8_t> px{0x00, 0x40, 0x00, 0x7C};
  sensor_msgs::msg::Image img;
  std::string err;
  ASSERT_TRUE(DecodeImage(PackImage(0, 2, 1, "16FC1", px), "camera_left", &img, &err)) << err;
  EXPECT_EQ(img.encoding, "32FC1");
  EXPECT_EQ(img.step, 8u);
  float d[2];
  std::memcpy(d, img.data.data(), 8);
  EXPECT_EQ(d[0], 2.0f);
  EXPECT_TRUE(std::isnan(d[1]));
}

TEST(Image, RejectsPngAndSizeMismatch) {
  sensor_msgs::msg::Image img;
  std::string err;
  EXPECT_FALSE(DecodeImage(PackImage(0, 1, 1, "PNG", {1, 2, 3}), "c", &img, &err));
  EXPECT_NE(err.find("PNG"), std::string::npos);
  EXPECT_FALSE(DecodeImage(PackImage(0, 2, 2, "BGR", {1, 2, 3}), "c", &img, &err));
  EXPECT_FALSE(DecodeImage("not msgpack at all", "c", &img, &err));
}

TEST(Lidar, SensorFrameFlipsToFlu) {
  sensor_msgs::msg::PointCloud2 cloud;
  std::string err;
  ASSERT_TRUE(DecodeLidar(PackLidar(42, {1, 2, 3, 4, -5, 6}, {0.5f, 0.25f}, 0, 0, 0, 1, 0, 0, 0),
                          LidarFrame::kSensor, "ouster", &cloud, &err))
      << err;
  ASSERT_EQ(cloud.width, 2u);
  ASSERT_EQ(cloud.fields.size(), 4u);  // x y z intensity
  EXPECT_EQ(cloud.point_step, 16u);
  EXPECT_EQ(cloud.row_step, 32u);
  EXPECT_EQ(cloud.header.frame_id, "ouster");
  const float* p = Points(cloud);
  EXPECT_EQ(p[0], 1);
  EXPECT_EQ(p[1], -2);
  EXPECT_EQ(p[2], -3);
  EXPECT_EQ(p[3], 0.5f);
  EXPECT_EQ(p[4], 4);
  EXPECT_EQ(p[5], 5);
  EXPECT_EQ(p[6], -6);
}

TEST(Lidar, WorldFrameUsesSensorPose) {
  // Sensor at NED (10, 0, -2), yawed +90° (facing east). A world point 3 m
  // east of the sensor is 3 m straight ahead in the sensor frame.
  const float h = std::sqrt(0.5f);
  sensor_msgs::msg::PointCloud2 cloud;
  std::string err;
  ASSERT_TRUE(DecodeLidar(PackLidar(0, {10, 3, -2}, {}, 10, 0, -2, h, 0, 0, h),
                          LidarFrame::kWorld, "ouster", &cloud, &err))
      << err;
  ASSERT_EQ(cloud.fields.size(), 3u);  // intensity count mismatch → dropped
  const float* p = Points(cloud);
  EXPECT_NEAR(p[0], 3, 1e-5);
  EXPECT_NEAR(p[1], 0, 1e-5);
  EXPECT_NEAR(p[2], 0, 1e-5);
}

TEST(Lidar, RejectsRaggedCloud) {
  sensor_msgs::msg::PointCloud2 cloud;
  std::string err;
  EXPECT_FALSE(DecodeLidar(PackLidar(0, {1, 2}, {}, 0, 0, 0, 1, 0, 0, 0), LidarFrame::kSensor,
                           "ouster", &cloud, &err));
}

TEST(Clock, ReadsTimeStamp) {
  Packer p;
  p.pk.pack_map(1);
  p.pk.pack(std::string("time_stamp"));
  p.pk.pack(std::int64_t{3'000'000});
  std::int64_t ns = 0;
  std::string err;
  ASSERT_TRUE(DecodeClock(p.str(), &ns, &err)) << err;
  EXPECT_EQ(ns, 3'000'000);
}

TEST(Kinematics, FlatServiceResultToOdometry) {
  const nlohmann::json result = {
      {"time_stamp", 2'000'000'000LL},
      {"pose", {{"position", {{"x", 1.0}, {"y", 2.0}, {"z", -3.0}}},
                {"orientation", {{"w", 1.0}, {"x", 0.0}, {"y", 0.0}, {"z", 0.0}}}}},
      {"twist", {{"linear", {{"x", 0.5}, {"y", 0.0}, {"z", -1.0}}},
                 {"angular", {{"x", 0.0}, {"y", 0.0}, {"z", 0.1}}}}},
      {"accels", {{"linear", {{"x", 0}, {"y", 0}, {"z", 0}}},
                  {"angular", {{"x", 0}, {"y", 0}, {"z", 0}}}}}};
  nav_msgs::msg::Odometry odom;
  std::string err;
  ASSERT_TRUE(KinematicsJsonToOdometry(result, Vec3{}, "robot_1/map", "robot_1/base_link", &odom,
                                       &err))
      << err;
  EXPECT_EQ(odom.header.frame_id, "robot_1/map");
  EXPECT_EQ(odom.child_frame_id, "robot_1/base_link");
  EXPECT_EQ(odom.header.stamp.sec, 2);
  EXPECT_DOUBLE_EQ(odom.pose.pose.position.x, 2.0);   // east
  EXPECT_DOUBLE_EQ(odom.pose.pose.position.y, 1.0);   // north
  EXPECT_DOUBLE_EQ(odom.pose.pose.position.z, 3.0);   // up
  EXPECT_DOUBLE_EQ(odom.twist.twist.linear.y, 0.5);
  EXPECT_DOUBLE_EQ(odom.twist.twist.linear.z, 1.0);
  // Nested (topic-form) results parse identically.
  nav_msgs::msg::Odometry nested;
  ASSERT_TRUE(KinematicsJsonToOdometry(
      {{"time_stamp", 2'000'000'000LL},
       {"kinematics", {{"pose", result["pose"]}, {"twist", result["twist"]}}}},
      Vec3{}, "robot_1/map", "robot_1/base_link", &nested, &err))
      << err;
  EXPECT_EQ(nested.pose.pose.position.x, odom.pose.pose.position.x);
  EXPECT_FALSE(KinematicsJsonToOdometry({{"pose", 1}}, Vec3{}, "m", "b", &odom, &err));
  // Relative to the robot's spawn: world NED (1, 2, -3) seen from a spawn at
  // NED (-7, -7, -2.2) is (8, 9, -0.8) NED → ENU (9, 8, 0.8).
  ASSERT_TRUE(KinematicsJsonToOdometry(result, Vec3{-7, -7, -2.2}, "m", "b", &odom, &err)) << err;
  EXPECT_NEAR(odom.pose.pose.position.x, 9.0, 1e-12);
  EXPECT_NEAR(odom.pose.pose.position.y, 8.0, 1e-12);
  EXPECT_NEAR(odom.pose.pose.position.z, 0.8, 1e-12);
}

namespace {
sensor_msgs::msg::PointCloud2 Ring(std::int64_t stamp_ns, std::vector<float> xyz) {
  sensor_msgs::msg::PointCloud2 c;
  std::string err;
  DecodeLidar(PackLidar(stamp_ns, xyz, {}, 0, 0, 0, 1, 0, 0, 0), LidarFrame::kSensor, "ouster",
              &c, &err);
  return c;
}
}  // namespace

TEST(Sweep, AccumulatesOnePeriodAndDropsRepeats) {
  SweepAccumulator acc(0.1);  // 10 Hz
  sensor_msgs::msg::PointCloud2 out;
  EXPECT_FALSE(acc.Add(Ring(0, {1, 0, 0}), &out));
  EXPECT_FALSE(acc.Add(Ring(25'000'000, {1, 0, 0}), &out));  // exact repeat
  EXPECT_EQ(acc.duplicates(), 1u);
  EXPECT_FALSE(acc.Add(Ring(50'000'000, {2, 0, 0, 3, 0, 0}), &out));
  EXPECT_FALSE(acc.Add(Ring(90'000'000, {4, 0, 0}), &out));  // still slot 0 [0, 100 ms)
  // First ring of slot 1 emits slot 0's sweep and starts the next one.
  ASSERT_TRUE(acc.Add(Ring(130'000'000, {5, 0, 0}), &out));
  EXPECT_EQ(out.width, 4u);  // 1 + 2 + 1, repeat excluded
  EXPECT_EQ(out.row_step, out.point_step * 4);
  EXPECT_EQ(out.data.size(), out.row_step);
  EXPECT_EQ(out.header.stamp.nanosec, 90'000'000u);
  EXPECT_EQ(Points(out)[0], 1.0f);
  EXPECT_EQ(Points(out)[9], 4.0f);
  ASSERT_TRUE(acc.Add(Ring(200'000'000, {6, 0, 0}), &out));
  EXPECT_EQ(out.width, 1u);  // slot 1 held only the 130 ms ring
}
