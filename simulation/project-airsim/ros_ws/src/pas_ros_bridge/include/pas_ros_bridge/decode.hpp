// Copyright (c) 2026 Carnegie Mellon University
// SPDX-License-Identifier: BSD-3-Clause-Clear
//
// Decoders for Project AirSim topic payloads (msgpack maps, layouts from
// core_sim/src/message/*_message.cpp at the pinned client SHA) into ROS
// messages. No network, no node — unit-tested on synthetic payloads.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <builtin_interfaces/msg/time.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "json.hpp"  // nlohmann-json, shipped with the Project AirSim client

#include "pas_ros_bridge/conversions.hpp"

namespace pas_ros_bridge {

builtin_interfaces::msg::Time NanosToRosTime(std::int64_t nanos);

// ImageMessage: {time_stamp, height, width, encoding, big_endian, step,
// data(bin), pos_*, rot_*, annotations}. Encodings: "BGR" (8UC3), "16FC1"
// (binary16 depth metres), "PNG" (compressed — rejected: the generator never
// enables compression, and decoding PNG would cost more than the transport
// it saves).
//
// Fills `out` (header stamp + data + encoding + step) and returns true, or
// returns false with `error` set. Depth becomes 32FC1 metres (NaN = no
// return). The payload's `step` field is not trusted (the server sends 1).
bool DecodeImage(const std::string& payload, const std::string& frame_id,
                 sensor_msgs::msg::Image* out, std::string* error);

enum class LidarFrame {
  kSensor,  // point_cloud already in the sensor frame (FRD)
  kWorld,   // point_cloud in world NED; transform by the message's sensor pose
};

bool ParseLidarFrame(const std::string& name, LidarFrame* out);

// LidarMessage: {time_stamp, point_cloud[x,y,z,...] (float), azimuth_..,
// segmentation_cloud, intensity_cloud, laser_index_cloud, pose{position,
// orientation}}. Produces an x,y,z(,intensity) float32 PointCloud2 in the
// sensor's FLU frame `frame_id`.
bool DecodeLidar(const std::string& payload, LidarFrame frame, const std::string& frame_id,
                 sensor_msgs::msg::PointCloud2* out, std::string* error);

// Project AirSim's GPU LiDAR publishes a complete 360-degree ring every
// render frame (~40+ Hz, coarse azimuth step that varies with frame time),
// and republishes an unchanged ring between renders. A spinning LiDAR (what
// AirStack's planners and mappers are tuned on — Isaac's OS1 at 10 Hz)
// delivers one dense sweep per rotation. SweepAccumulator merges rings over
// one sweep period into a single cloud and drops exact repeats; the motion
// smear is bounded like a real spinning sensor's (period x speed).
class SweepAccumulator {
 public:
  explicit SweepAccumulator(double sweep_period_s);
  // Rings are bucketed into fixed time slots floor(stamp / period); when a
  // ring from a NEW slot arrives, the previous slot's merged sweep is emitted
  // (returns true, fills `out`, stamp = that slot's newest ring) and the new
  // ring starts the next sweep. One sweep per slot = exactly the configured
  // rate whenever rings arrive faster than it, at the cost of one ring of
  // latency.
  bool Add(const sensor_msgs::msg::PointCloud2& ring, sensor_msgs::msg::PointCloud2* out);
  std::uint64_t duplicates() const { return duplicates_; }

 private:
  std::int64_t period_ns_;
  std::int64_t slot_{-1};
  sensor_msgs::msg::PointCloud2 acc_;
  std::vector<std::uint8_t> last_ring_head_;
  std::uint32_t last_ring_width_{0};
  std::uint64_t duplicates_{0};
};

// ClockMessage: {time_stamp}.
bool DecodeClock(const std::string& payload, std::int64_t* nanos, std::string* error);

// GetGroundTruthKinematics service result (KinematicsMessage as JSON):
// {time_stamp, pose:{position,orientation}, twist:{linear, angular},
// accels:{...}} (the topic form nests these under "kinematics"; both work).
// NED/FRD in, ENU/FLU out — the same convention as the legacy
// ms_airsim_ros_bridge's /<robot>/odom_ground_truth (pose and twist vectors
// rotated world NED → ENU) so test_takeoff_hover_land compares
// it against MAVROS odometry unchanged. Position is reported relative to
// `origin_ned` (the robot's spawn point, world NED) — Project AirSim
// kinematics are world-frame, while MAVROS's local origin and the legacy
// bridge's ground truth start at the robot's own spawn.
bool KinematicsJsonToOdometry(const nlohmann::json& result, const Vec3& origin_ned,
                              const std::string& frame_id,
                              const std::string& child_frame_id, nav_msgs::msg::Odometry* out,
                              std::string* error);

}  // namespace pas_ros_bridge
