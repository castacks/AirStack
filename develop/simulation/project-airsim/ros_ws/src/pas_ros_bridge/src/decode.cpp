// Copyright (c) 2026 Carnegie Mellon University
// SPDX-License-Identifier: BSD-3-Clause-Clear
#include "pas_ros_bridge/decode.hpp"

#include <cstring>
#include <stdexcept>
#include <string_view>

#include "msgpack.hpp"

namespace pas_ros_bridge {

namespace {

// Reference STR/BIN in the caller's payload instead of copying them into the
// msgpack zone: the payload outlives every decode call (it is the topic
// callback's argument), and images are the bulk of the traffic.
bool ReferenceAll(msgpack::type::object_type, std::size_t, void*) { return true; }

msgpack::object_handle Unpack(const std::string& payload) {
  return msgpack::unpack(payload.data(), payload.size(), ReferenceAll);
}

std::string_view KeyOf(const msgpack::object_kv& kv) {
  if (kv.key.type == msgpack::type::STR) return {kv.key.via.str.ptr, kv.key.via.str.size};
  return {};
}

const msgpack::object* Find(const msgpack::object& map, std::string_view key) {
  if (map.type != msgpack::type::MAP) return nullptr;
  for (std::uint32_t i = 0; i < map.via.map.size; ++i) {
    if (KeyOf(map.via.map.ptr[i]) == key) return &map.via.map.ptr[i].val;
  }
  return nullptr;
}

bool AsInt64(const msgpack::object* o, std::int64_t* out) {
  if (!o) return false;
  if (o->type == msgpack::type::POSITIVE_INTEGER) {
    *out = static_cast<std::int64_t>(o->via.u64);
    return true;
  }
  if (o->type == msgpack::type::NEGATIVE_INTEGER) {
    *out = o->via.i64;
    return true;
  }
  return false;
}

double AsDouble(const msgpack::object& o) {
  switch (o.type) {
    case msgpack::type::FLOAT32:
    case msgpack::type::FLOAT64: return o.via.f64;
    case msgpack::type::POSITIVE_INTEGER: return static_cast<double>(o.via.u64);
    case msgpack::type::NEGATIVE_INTEGER: return static_cast<double>(o.via.i64);
    default: throw std::runtime_error("expected a number");
  }
}

std::string_view AsBytes(const msgpack::object* o) {
  if (!o) return {};
  if (o->type == msgpack::type::BIN) return {o->via.bin.ptr, o->via.bin.size};
  if (o->type == msgpack::type::STR) return {o->via.str.ptr, o->via.str.size};
  return {};
}

bool AsVec3(const msgpack::object* o, Vec3* out) {
  if (!o || o->type != msgpack::type::MAP) return false;
  const auto* x = Find(*o, "x");
  const auto* y = Find(*o, "y");
  const auto* z = Find(*o, "z");
  if (!x || !y || !z) return false;
  *out = {AsDouble(*x), AsDouble(*y), AsDouble(*z)};
  return true;
}

bool AsQuat(const msgpack::object* o, Quat* out) {
  if (!o || o->type != msgpack::type::MAP) return false;
  const auto* w = Find(*o, "w");
  const auto* x = Find(*o, "x");
  const auto* y = Find(*o, "y");
  const auto* z = Find(*o, "z");
  if (!w || !x || !y || !z) return false;
  *out = {AsDouble(*w), AsDouble(*x), AsDouble(*y), AsDouble(*z)};
  return true;
}

void SetFields(sensor_msgs::msg::PointCloud2* cloud, bool with_intensity) {
  const char* names[] = {"x", "y", "z", "intensity"};
  const int n = with_intensity ? 4 : 3;
  cloud->fields.clear();
  for (int i = 0; i < n; ++i) {
    sensor_msgs::msg::PointField f;
    f.name = names[i];
    f.offset = static_cast<std::uint32_t>(4 * i);
    f.datatype = sensor_msgs::msg::PointField::FLOAT32;
    f.count = 1;
    cloud->fields.push_back(f);
  }
  cloud->point_step = static_cast<std::uint32_t>(4 * n);
}

double JsonNumber(const nlohmann::json& j, const char* key) {
  if (!j.contains(key) || !j[key].is_number()) {
    throw std::runtime_error(std::string("missing number '") + key + "'");
  }
  return j[key].get<double>();
}

Vec3 JsonVec3(const nlohmann::json& j) {
  return {JsonNumber(j, "x"), JsonNumber(j, "y"), JsonNumber(j, "z")};
}

}  // namespace

builtin_interfaces::msg::Time NanosToRosTime(std::int64_t nanos) {
  builtin_interfaces::msg::Time t;
  if (nanos < 0) nanos = 0;
  t.sec = static_cast<std::int32_t>(nanos / 1000000000LL);
  t.nanosec = static_cast<std::uint32_t>(nanos % 1000000000LL);
  return t;
}

bool DecodeImage(const std::string& payload, const std::string& frame_id,
                 sensor_msgs::msg::Image* out, std::string* error) {
  try {
    const auto handle = Unpack(payload);
    const msgpack::object& msg = handle.get();
    std::int64_t stamp = 0, width = 0, height = 0;
    if (!AsInt64(Find(msg, "time_stamp"), &stamp) || !AsInt64(Find(msg, "width"), &width) ||
        !AsInt64(Find(msg, "height"), &height) || width <= 0 || height <= 0) {
      *error = "image payload lacks time_stamp/width/height";
      return false;
    }
    const auto encoding = AsBytes(Find(msg, "encoding"));
    const auto data = AsBytes(Find(msg, "data"));
    const auto w = static_cast<std::uint32_t>(width);
    const auto h = static_cast<std::uint32_t>(height);
    const std::size_t pixels = static_cast<std::size_t>(w) * h;

    out->header.stamp = NanosToRosTime(stamp);
    out->header.frame_id = frame_id;
    out->width = w;
    out->height = h;
    out->is_bigendian = 0;
    if (encoding == "BGR") {
      if (data.size() != pixels * 3) {
        *error = "BGR image size mismatch";
        return false;
      }
      out->encoding = "bgr8";
      out->step = w * 3;
      out->data.assign(reinterpret_cast<const std::uint8_t*>(data.data()),
                       reinterpret_cast<const std::uint8_t*>(data.data()) + data.size());
      return true;
    }
    if (encoding == "16FC1") {
      if (data.size() != pixels * 2) {
        *error = "16FC1 depth size mismatch";
        return false;
      }
      out->encoding = "32FC1";
      out->step = w * 4;
      out->data.resize(pixels * 4);
      Depth16ToFloat32(reinterpret_cast<const std::uint8_t*>(data.data()), pixels,
                       reinterpret_cast<float*>(out->data.data()));
      return true;
    }
    *error = "unsupported image encoding '" + std::string(encoding) +
             "' (PNG compression must stay disabled in the scene config)";
    return false;
  } catch (const std::exception& ex) {
    *error = std::string("image decode failed: ") + ex.what();
    return false;
  }
}

bool ParseLidarFrame(const std::string& name, LidarFrame* out) {
  if (name == "sensor") {
    *out = LidarFrame::kSensor;
    return true;
  }
  if (name == "world") {
    *out = LidarFrame::kWorld;
    return true;
  }
  return false;
}

bool DecodeLidar(const std::string& payload, LidarFrame frame, const std::string& frame_id,
                 sensor_msgs::msg::PointCloud2* out, std::string* error) {
  try {
    const auto handle = Unpack(payload);
    const msgpack::object& msg = handle.get();
    std::int64_t stamp = 0;
    if (!AsInt64(Find(msg, "time_stamp"), &stamp)) {
      *error = "lidar payload lacks time_stamp";
      return false;
    }
    const auto* points = Find(msg, "point_cloud");
    if (!points || points->type != msgpack::type::ARRAY || points->via.array.size % 3 != 0) {
      *error = "lidar point_cloud missing or not a multiple of 3";
      return false;
    }
    const std::uint32_t n = points->via.array.size / 3;
    const auto* intensity = Find(msg, "intensity_cloud");
    const bool with_intensity = intensity && intensity->type == msgpack::type::ARRAY &&
                                intensity->via.array.size == n;

    Quat inv_orientation;
    Vec3 sensor_position;
    if (frame == LidarFrame::kWorld) {
      const auto* pose = Find(msg, "pose");
      Quat q;
      if (!pose || !AsVec3(Find(*pose, "position"), &sensor_position) ||
          !AsQuat(Find(*pose, "orientation"), &q)) {
        *error = "lidar frame mode 'world' needs the message pose";
        return false;
      }
      inv_orientation = Conjugate(q);
    }

    out->header.stamp = NanosToRosTime(stamp);
    out->header.frame_id = frame_id;
    out->height = 1;
    out->width = n;
    out->is_bigendian = false;
    out->is_dense = true;
    SetFields(out, with_intensity);
    out->row_step = out->point_step * n;
    out->data.resize(static_cast<std::size_t>(out->row_step));

    const msgpack::object* p = points->via.array.ptr;
    auto* dst = reinterpret_cast<float*>(out->data.data());
    const std::uint32_t stride = with_intensity ? 4 : 3;
    for (std::uint32_t i = 0; i < n; ++i) {
      Vec3 v{AsDouble(p[3 * i]), AsDouble(p[3 * i + 1]), AsDouble(p[3 * i + 2])};
      if (frame == LidarFrame::kWorld) {
        v = Rotate(inv_orientation,
                   {v.x - sensor_position.x, v.y - sensor_position.y, v.z - sensor_position.z});
      }
      const Vec3 flu = FrdToFlu(v);
      float* d = dst + static_cast<std::size_t>(i) * stride;
      d[0] = static_cast<float>(flu.x);
      d[1] = static_cast<float>(flu.y);
      d[2] = static_cast<float>(flu.z);
      if (with_intensity) d[3] = static_cast<float>(AsDouble(intensity->via.array.ptr[i]));
    }
    return true;
  } catch (const std::exception& ex) {
    *error = std::string("lidar decode failed: ") + ex.what();
    return false;
  }
}

SweepAccumulator::SweepAccumulator(double sweep_period_s)
    : period_ns_(static_cast<std::int64_t>(sweep_period_s * 1e9)) {}

bool SweepAccumulator::Add(const sensor_msgs::msg::PointCloud2& ring,
                           sensor_msgs::msg::PointCloud2* out) {
  // Exact repeat of the previous ring (same size, same leading bytes): the
  // server re-sent an unchanged render — skip it.
  const std::size_t head = std::min<std::size_t>(ring.data.size(), 64);
  if (ring.width == last_ring_width_ && head > 0 && last_ring_head_.size() == head &&
      std::memcmp(last_ring_head_.data(), ring.data.data(), head) == 0) {
    ++duplicates_;
    return false;
  }
  last_ring_width_ = ring.width;
  last_ring_head_.assign(ring.data.begin(), ring.data.begin() + static_cast<std::ptrdiff_t>(head));

  const std::int64_t stamp =
      static_cast<std::int64_t>(ring.header.stamp.sec) * 1000000000LL + ring.header.stamp.nanosec;
  const std::int64_t slot = period_ns_ > 0 ? stamp / period_ns_ : stamp;
  bool emitted = false;
  if (slot_ >= 0 && (slot != slot_ || acc_.point_step != ring.point_step)) {
    *out = std::move(acc_);  // previous slot complete
    emitted = true;
    slot_ = -1;
  }
  if (slot_ < 0) {
    acc_ = ring;  // first ring of a sweep
    slot_ = slot;
  } else {
    acc_.data.insert(acc_.data.end(), ring.data.begin(), ring.data.end());
    acc_.width += ring.width;
    acc_.row_step = acc_.point_step * acc_.width;
    acc_.header.stamp = ring.header.stamp;
  }
  return emitted;
}

bool DecodeClock(const std::string& payload, std::int64_t* nanos, std::string* error) {
  try {
    const auto handle = Unpack(payload);
    if (!AsInt64(Find(handle.get(), "time_stamp"), nanos) || *nanos < 0) {
      *error = "clock payload lacks a valid time_stamp";
      return false;
    }
    return true;
  } catch (const std::exception& ex) {
    *error = std::string("clock decode failed: ") + ex.what();
    return false;
  }
}

bool KinematicsJsonToOdometry(const nlohmann::json& result, const Vec3& origin_ned,
                              const std::string& frame_id,
                              const std::string& child_frame_id, nav_msgs::msg::Odometry* out,
                              std::string* error) {
  try {
    // The service result is flat ({time_stamp, pose, twist, accels} — see
    // core_sim json_utils.hpp); the msgpack topic form nests the same fields
    // under "kinematics". Accept both.
    const auto& kin = result.contains("kinematics") ? result.at("kinematics") : result;
    const auto& pose = kin.at("pose");
    const Vec3 world = JsonVec3(pose.at("position"));
    const Vec3 p = NedToEnu({world.x - origin_ned.x, world.y - origin_ned.y,
                             world.z - origin_ned.z});
    const auto& o = pose.at("orientation");
    const Quat q = NedFrdToEnuFlu(
        {JsonNumber(o, "w"), JsonNumber(o, "x"), JsonNumber(o, "y"), JsonNumber(o, "z")});
    const auto& twist = kin.at("twist");
    const Vec3 lin = NedToEnu(JsonVec3(twist.at("linear")));
    const Vec3 ang = NedToEnu(JsonVec3(twist.at("angular")));

    std::int64_t stamp = 0;
    if (result.contains("time_stamp") && result["time_stamp"].is_number_integer()) {
      stamp = result["time_stamp"].get<std::int64_t>();
    }
    out->header.stamp = NanosToRosTime(stamp);
    out->header.frame_id = frame_id;
    out->child_frame_id = child_frame_id;
    out->pose.pose.position.x = p.x;
    out->pose.pose.position.y = p.y;
    out->pose.pose.position.z = p.z;
    out->pose.pose.orientation.w = q.w;
    out->pose.pose.orientation.x = q.x;
    out->pose.pose.orientation.y = q.y;
    out->pose.pose.orientation.z = q.z;
    out->twist.twist.linear.x = lin.x;
    out->twist.twist.linear.y = lin.y;
    out->twist.twist.linear.z = lin.z;
    out->twist.twist.angular.x = ang.x;
    out->twist.twist.angular.y = ang.y;
    out->twist.twist.angular.z = ang.z;
    return true;
  } catch (const std::exception& ex) {
    *error = std::string("kinematics parse failed: ") + ex.what();
    return false;
  }
}

}  // namespace pas_ros_bridge
