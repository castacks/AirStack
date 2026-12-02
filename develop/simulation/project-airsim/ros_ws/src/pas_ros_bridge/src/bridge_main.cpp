// Copyright (c) 2026 Carnegie Mellon University
// SPDX-License-Identifier: BSD-3-Clause-Clear
//
// pas_ros_bridge — Project AirSim → ROS 2 for every robot of the loaded scene.
//
// Why one process for all robots: Project AirSim's topic socket is an NNG
// PAIR0 socket — exactly one client may subscribe. So this process holds the
// single topic connection and fans data out to one rclcpp::Context per robot,
// each initialised on that robot's ROS_DOMAIN_ID (AirStack's isolation rule:
// robot N lives on domain N and sees only its own sensors and its own copy of
// /clock).
//
// The topic map (Project AirSim topic → ROS topic, frame ids, kinds) comes
// from airstack_meta.json, written by simulation/project-airsim/config/
// generate_scene.py; this file holds no topic names.
//
// Usage:
//   pas_ros_bridge --meta /root/project-airsim/generated/airstack_meta.json
//                  [--host 127.0.0.1] [--port-topics 8989] [--port-services 8990]
//                  [--clock-rate 100] [--gt-rate 50] [--lidar-frame sensor|world]
//                  [--stats-period 10]
#include <ProjectAirsimClient/ProjectAirsimClient.h>
#include <ProjectAirSimMessage/response_message.hpp>

#include <atomic>
#include <chrono>
#include <csignal>
#include <fstream>
#include <iostream>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "json.hpp"
#include "pas_ros_bridge/conversions.hpp"
#include "pas_ros_bridge/decode.hpp"

namespace pasc = microsoft::projectairsim::client;
namespace mp = microsoft::projectairsim;
using json = nlohmann::json;
using namespace std::chrono_literals;
using namespace pas_ros_bridge;

namespace {

std::atomic<bool> g_stop{false};
std::atomic<int> g_exit_code{0};

void OnSignal(int) { g_stop = true; }

struct Args {
  std::string meta;
  std::string host = "127.0.0.1";
  unsigned port_topics = 8989;
  unsigned port_services = 8990;
  double clock_rate = 100.0;
  double gt_rate = 50.0;
  std::string lidar_frame = "sensor";
  double stats_period = 10.0;
  double connect_timeout = 120.0;
};

[[noreturn]] void Usage(const std::string& error) {
  std::cerr << "pas_ros_bridge: " << error
            << "\nusage: pas_ros_bridge --meta FILE [--host H] [--port-topics P]"
               " [--port-services P] [--clock-rate HZ] [--gt-rate HZ]"
               " [--lidar-frame sensor|world] [--stats-period S] [--connect-timeout S]\n";
  std::exit(2);
}

Args ParseArgs(int argc, char** argv) {
  Args a;
  for (int i = 1; i < argc; ++i) {
    const std::string k = argv[i];
    if (k == "--ros-args") break;  // leave ROS arguments to rclcpp
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) Usage("missing value for " + k);
      return argv[++i];
    };
    try {
      if (k == "--meta") a.meta = next();
      else if (k == "--host") a.host = next();
      else if (k == "--port-topics") a.port_topics = static_cast<unsigned>(std::stoul(next()));
      else if (k == "--port-services") a.port_services = static_cast<unsigned>(std::stoul(next()));
      else if (k == "--clock-rate") a.clock_rate = std::stod(next());
      else if (k == "--gt-rate") a.gt_rate = std::stod(next());
      else if (k == "--lidar-frame") a.lidar_frame = next();
      else if (k == "--stats-period") a.stats_period = std::stod(next());
      else if (k == "--connect-timeout") a.connect_timeout = std::stod(next());
      else Usage("unknown argument " + k);
    } catch (const std::invalid_argument&) {
      Usage("bad number for " + k);
    }
  }
  if (a.meta.empty()) Usage("--meta is required");
  if (a.clock_rate <= 0 || a.gt_rate <= 0) Usage("rates must be > 0");
  return a;
}

// Reliable + keep-last: a RELIABLE publisher matches both reliable and
// best-effort subscribers (the reverse is not true), and the legacy AirSim
// bridge published every sensor stream reliably, so existing consumers keep
// matching. Depth 2 bounds latency for large images.
rclcpp::QoS SensorQoS() { return rclcpp::QoS(rclcpp::KeepLast(2)).reliable(); }

enum class Kind { kImage, kDepth, kLidar };

struct Counters {
  std::atomic<std::uint64_t> received{0};
  std::atomic<std::uint64_t> published{0};
  std::atomic<std::uint64_t> idle{0};  // dropped: no ROS subscriber
  std::atomic<std::uint64_t> errors{0};
};

struct Stream {
  Kind kind{Kind::kImage};
  std::string pas_topic, ros_topic, frame_id;
  bool right{false};
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr image_pub;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr info_pub;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub;
  sensor_msgs::msg::CameraInfo info_template;
  std::unique_ptr<SweepAccumulator> sweep;  // lidar only
  Counters counters;
  std::uint64_t last_published{0};  // stats thread only
  rclcpp::Logger logger = rclcpp::get_logger("pas_ros_bridge");
};

struct Robot {
  std::string name;
  std::size_t domain_id{0};
  rclcpp::Context::SharedPtr context;
  rclcpp::Node::SharedPtr node;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_pub;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub;
  std::string kinematics_method, odom_frame, odom_child_frame;
  Vec3 spawn_ned;  // ground truth is reported relative to this point
  std::vector<std::unique_ptr<Stream>> streams;
  Counters odom;
};

class Bridge {
 public:
  Bridge(const Args& args, const json& meta, int argc, char** argv)
      : args_(args) {
    if (!ParseLidarFrame(args.lidar_frame, &lidar_frame_)) {
      Usage("--lidar-frame must be sensor or world");
    }
    clock_topic_ = meta.at("clock_topic").get<std::string>();
    clock_period_ns_ = static_cast<std::int64_t>(1e9 / args.clock_rate);
    const auto& cam = meta.at("camera");
    Intrinsics k;
    k.width = cam.at("width").get<std::uint32_t>();
    k.height = cam.at("height").get<std::uint32_t>();
    k.fx = cam.at("fx").get<double>();
    k.fy = cam.at("fy").get<double>();
    k.cx = cam.at("cx").get<double>();
    k.cy = cam.at("cy").get<double>();
    const double baseline = cam.at("baseline").get<double>();
    const double lidar_rate = meta.at("lidar").value("rate", 10.0);

    bool first = true;
    for (const auto& r : meta.at("robots")) {
      auto robot = std::make_unique<Robot>();
      robot->name = r.at("name").get<std::string>();
      robot->domain_id = r.at("domain_id").get<std::size_t>();
      robot->kinematics_method = r.at("kinematics_method").get<std::string>();
      robot->odom_frame = r.at("odom_frame_id").get<std::string>();
      robot->odom_child_frame = r.at("odom_child_frame_id").get<std::string>();
      const auto& spawn = r.at("spawn_ned");
      robot->spawn_ned = {spawn.at(0).get<double>(), spawn.at(1).get<double>(),
                          spawn.at(2).get<double>()};

      rclcpp::InitOptions init;
      init.set_domain_id(robot->domain_id);
      init.auto_initialize_logging(first);  // rcl logging is process-global
      first = false;
      robot->context = std::make_shared<rclcpp::Context>();
      robot->context->init(argc, argv, init);
      rclcpp::NodeOptions opts;
      opts.context(robot->context);
      opts.start_parameter_services(false);
      robot->node = std::make_shared<rclcpp::Node>("pas_ros_bridge", opts);

      robot->clock_pub = robot->node->create_publisher<rosgraph_msgs::msg::Clock>(
          "/clock", rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
      robot->odom_pub = robot->node->create_publisher<nav_msgs::msg::Odometry>(
          r.at("odom_topic").get<std::string>(), rclcpp::QoS(rclcpp::KeepLast(10)).reliable());
      robot->diag_pub = robot->node->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
          "/" + robot->name + "/pas_bridge/diagnostics", rclcpp::QoS(rclcpp::KeepLast(1)));

      for (const auto& s : r.at("streams")) {
        auto st = std::make_unique<Stream>();
        const auto kind = s.at("kind").get<std::string>();
        st->pas_topic = s.at("pas_topic").get<std::string>();
        st->ros_topic = s.at("ros_topic").get<std::string>();
        st->frame_id = s.at("frame_id").get<std::string>();
        st->logger = robot->node->get_logger();
        if (kind == "image") {
          st->kind = Kind::kImage;
          st->right = s.value("right", false);
          st->image_pub = robot->node->create_publisher<sensor_msgs::msg::Image>(
              st->ros_topic, SensorQoS());
          st->info_pub = robot->node->create_publisher<sensor_msgs::msg::CameraInfo>(
              s.at("info_topic").get<std::string>(), SensorQoS());
          Intrinsics ki = k;
          if (s.contains("width") && s.contains("height") && s.contains("fov")) {
            ki = IntrinsicsFromFov(s.at("width").get<std::uint32_t>(),
                                   s.at("height").get<std::uint32_t>(),
                                   s.at("fov").get<double>());  // e.g. the chase camera
          }
          st->info_template = MakeCameraInfo(ki, baseline, st->right, st->frame_id);
        } else if (kind == "depth") {
          st->kind = Kind::kDepth;
          st->image_pub = robot->node->create_publisher<sensor_msgs::msg::Image>(
              st->ros_topic, SensorQoS());
        } else if (kind == "lidar") {
          st->kind = Kind::kLidar;
          st->cloud_pub = robot->node->create_publisher<sensor_msgs::msg::PointCloud2>(
              st->ros_topic, SensorQoS());
          st->sweep = std::make_unique<SweepAccumulator>(1.0 / lidar_rate);
        } else {
          throw std::runtime_error("unknown stream kind '" + kind + "' in meta");
        }
        by_topic_[st->pas_topic] = st.get();
        robot->streams.push_back(std::move(st));
      }
      RCLCPP_INFO(robot->node->get_logger(), "%s: domain %zu, %zu stream(s)",
                  robot->name.c_str(), robot->domain_id, robot->streams.size());
      robots_.push_back(std::move(robot));
    }
  }

  rclcpp::Logger log() const { return robots_.front()->node->get_logger(); }

  bool Connect() {
    client_ = std::make_shared<pasc::Client>();
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::duration<double>(args_.connect_timeout);
    while (!g_stop) {
      const auto status = client_->Connect(args_.host, args_.port_topics, args_.port_services);
      if (status == pasc::Status::OK) break;
      if (std::chrono::steady_clock::now() > deadline) {
        RCLCPP_FATAL(log(), "could not connect to Project AirSim at %s:%u/%u",
                     args_.host.c_str(), args_.port_topics, args_.port_services);
        return false;
      }
      std::this_thread::sleep_for(1s);
    }
    std::string server_hash;
    if (client_->GetBuildCommitHash(&server_hash) == pasc::Status::OK) {
      RCLCPP_INFO(log(), "connected; server build %s, client %s", server_hash.c_str(),
                  pasc::Client::GetVersion());
    }
    return !g_stop;
  }

  // Subscribe every mapped topic once it exists (the scene is loaded before
  // the bridge starts, but topics can trail the load by a few ticks).
  bool Subscribe() {
    std::set<std::string> pending;
    pending.insert(clock_topic_);
    for (const auto& [topic, _] : by_topic_) pending.insert(topic);
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::duration<double>(args_.connect_timeout);
    auto callback = [this](const std::string& topic, const std::string& payload) {
      OnMessage(topic, payload);
    };
    while (!pending.empty() && !g_stop) {
      const auto available = client_->GetTopicInfo();
      const std::set<std::string> have(available.begin(), available.end());
      for (auto it = pending.begin(); it != pending.end();) {
        if (have.count(*it) && client_->Subscribe(it->c_str(), callback) == pasc::Status::OK) {
          RCLCPP_INFO(log(), "subscribed %s", it->c_str());
          it = pending.erase(it);
        } else {
          ++it;
        }
      }
      if (pending.empty()) break;
      if (std::chrono::steady_clock::now() > deadline) {
        for (const auto& t : pending) RCLCPP_ERROR(log(), "topic never appeared: %s", t.c_str());
        return false;
      }
      std::this_thread::sleep_for(500ms);
    }
    return !g_stop;
  }

  void Run() {
    std::vector<std::thread> threads;
    for (auto& r : robots_) threads.emplace_back([this, rp = r.get()] { OdomLoop(*rp); });
    threads.emplace_back([this] { StatsLoop(); });
    while (!g_stop) std::this_thread::sleep_for(100ms);
    for (auto& t : threads) t.join();
    client_->UnsubscribeAll();
    client_->Disconnect();
    for (auto& r : robots_) r->context->shutdown("pas_ros_bridge exiting");
  }

 private:
  void OnMessage(const std::string& topic, const std::string& payload) {
    if (topic == clock_topic_) {
      OnClock(payload);
      return;
    }
    const auto it = by_topic_.find(topic);
    if (it == by_topic_.end()) return;
    Stream& s = *it->second;
    s.counters.received++;
    std::string error;
    switch (s.kind) {
      case Kind::kImage: {
        if (s.image_pub->get_subscription_count() == 0 &&
            s.info_pub->get_subscription_count() == 0) {
          s.counters.idle++;
          return;
        }
        auto img = std::make_unique<sensor_msgs::msg::Image>();
        if (!DecodeImage(payload, s.frame_id, img.get(), &error)) break;
        auto info = std::make_unique<sensor_msgs::msg::CameraInfo>(s.info_template);
        info->header = img->header;
        s.image_pub->publish(std::move(img));
        s.info_pub->publish(std::move(info));
        s.counters.published++;
        return;
      }
      case Kind::kDepth: {
        if (s.image_pub->get_subscription_count() == 0) {
          s.counters.idle++;
          return;
        }
        auto img = std::make_unique<sensor_msgs::msg::Image>();
        if (!DecodeImage(payload, s.frame_id, img.get(), &error)) break;
        s.image_pub->publish(std::move(img));
        s.counters.published++;
        return;
      }
      case Kind::kLidar: {
        if (s.cloud_pub->get_subscription_count() == 0) {
          s.counters.idle++;
          return;
        }
        sensor_msgs::msg::PointCloud2 ring;
        if (!DecodeLidar(payload, lidar_frame_, s.frame_id, &ring, &error)) break;
        auto sweep = std::make_unique<sensor_msgs::msg::PointCloud2>();
        if (s.sweep->Add(ring, sweep.get())) {
          s.cloud_pub->publish(std::move(sweep));
          s.counters.published++;
        }
        return;
      }
    }
    s.counters.errors++;
    RCLCPP_WARN_THROTTLE(s.logger, *robots_.front()->node->get_clock(), 5000, "%s: %s",
                         topic.c_str(), error.c_str());
  }

  void OnClock(const std::string& payload) {
    std::int64_t nanos = 0;
    std::string error;
    if (!DecodeClock(payload, &nanos, &error)) {
      RCLCPP_WARN_THROTTLE(log(), *robots_.front()->node->get_clock(), 5000, "%s", error.c_str());
      return;
    }
    // A steppable clock restarts at 0 when the scene reloads. ROS time
    // jumping backwards breaks every use_sim_time node, and PX4 must restart
    // too — fail loudly instead of publishing a rewound clock.
    if (nanos + clock_period_ns_ < last_clock_ns_) {
      RCLCPP_FATAL(log(), "sim clock went backwards (%ld -> %ld ns): scene reloaded? "
                   "Restart the project-airsim container.", static_cast<long>(last_clock_ns_.load()),
                   static_cast<long>(nanos));
      g_exit_code = 3;
      g_stop = true;
      return;
    }
    if (nanos > last_clock_ns_) last_clock_ns_ = nanos;
    if (nanos - last_clock_pub_ns_ < clock_period_ns_ && last_clock_pub_ns_ != 0) return;
    last_clock_pub_ns_ = nanos;
    rosgraph_msgs::msg::Clock msg;
    msg.clock = NanosToRosTime(nanos);
    for (auto& r : robots_) r->clock_pub->publish(msg);
  }

  void OdomLoop(Robot& r) {
    const auto period = std::chrono::duration<double>(1.0 / args_.gt_rate);
    auto next = std::chrono::steady_clock::now();
    while (!g_stop) {
      next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
      pasc::Message response;
      pasc::Status status;
      {
        std::lock_guard<std::mutex> lock(request_mutex_);
        status = client_->Request(r.kinematics_method, json::object(), &response);
      }
      if (status == pasc::Status::OK) {
        mp::ResponseMessage reply;
        reply.Deserialize(response);
        nav_msgs::msg::Odometry odom;
        std::string error;
        r.odom.received++;
        if (reply.GetErrorCode() == 0 &&
            KinematicsJsonToOdometry(reply.GetResult(), r.spawn_ned, r.odom_frame,
                                     r.odom_child_frame, &odom, &error)) {
          r.odom_pub->publish(odom);
          r.odom.published++;
        } else {
          r.odom.errors++;
          RCLCPP_WARN_THROTTLE(r.node->get_logger(), *r.node->get_clock(), 5000,
                               "ground truth for %s: %s", r.name.c_str(),
                               error.empty() ? reply.GetResult().dump().c_str() : error.c_str());
        }
      } else {
        r.odom.errors++;
      }
      std::this_thread::sleep_until(next);
    }
  }

  void StatsLoop() {
    const auto period = std::chrono::duration<double>(args_.stats_period);
    auto next = std::chrono::steady_clock::now();
    std::uint64_t last_odom_total = 0;
    while (!g_stop) {
      next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
      while (!g_stop && std::chrono::steady_clock::now() < next) std::this_thread::sleep_for(100ms);
      if (g_stop) break;
      std::uint64_t odom_total = 0;
      for (auto& r : robots_) {
        diagnostic_msgs::msg::DiagnosticArray diag;
        diag.header.stamp = NanosToRosTime(last_clock_ns_);
        for (auto& s : r->streams) {
          const auto pub = s->counters.published.load();
          const double hz = static_cast<double>(pub - s->last_published) / args_.stats_period;
          s->last_published = pub;
          diagnostic_msgs::msg::DiagnosticStatus st;
          st.name = s->ros_topic;
          st.hardware_id = s->pas_topic;
          st.level = s->counters.errors > 0 ? diagnostic_msgs::msg::DiagnosticStatus::WARN
                                            : diagnostic_msgs::msg::DiagnosticStatus::OK;
          auto kv = [](const char* k, const std::string& v) {
            diagnostic_msgs::msg::KeyValue p;
            p.key = k;
            p.value = v;
            return p;
          };
          st.values = {kv("publish_hz", std::to_string(hz)),
                       kv("received", std::to_string(s->counters.received.load())),
                       kv("published", std::to_string(pub)),
                       kv("idle_no_subscriber", std::to_string(s->counters.idle.load())),
                       kv("errors", std::to_string(s->counters.errors.load()))};
          diag.status.push_back(st);
          if (pub > 0 || s->counters.errors > 0) {
            RCLCPP_INFO(r->node->get_logger(), "%-50s %6.1f Hz (rx %lu, err %lu)",
                        s->ros_topic.c_str(), hz,
                        static_cast<unsigned long>(s->counters.received.load()),
                        static_cast<unsigned long>(s->counters.errors.load()));
          }
        }
        odom_total += r->odom.published;
        r->diag_pub->publish(diag);
      }
      RCLCPP_INFO(log(), "sim time %.2f s, ground truth %.1f Hz total",
                  static_cast<double>(last_clock_ns_) / 1e9,
                  static_cast<double>(odom_total - last_odom_total) / args_.stats_period);
      last_odom_total = odom_total;
    }
  }

  Args args_;
  LidarFrame lidar_frame_{LidarFrame::kSensor};
  std::string clock_topic_;
  std::int64_t clock_period_ns_{0};
  std::atomic<std::int64_t> last_clock_ns_{0};  // written by the client thread
  std::int64_t last_clock_pub_ns_{0};
  std::vector<std::unique_ptr<Robot>> robots_;
  std::unordered_map<std::string, Stream*> by_topic_;
  std::shared_ptr<pasc::Client> client_;
  std::mutex request_mutex_;
};

}  // namespace

int main(int argc, char** argv) {
  const Args args = ParseArgs(argc, argv);
  std::signal(SIGINT, OnSignal);
  std::signal(SIGTERM, OnSignal);

  json meta;
  try {
    std::ifstream in(args.meta);
    if (!in) Usage("cannot read " + args.meta);
    meta = json::parse(in);
  } catch (const json::exception& ex) {
    Usage(std::string("bad meta file: ") + ex.what());
  }

  try {
    Bridge bridge(args, meta, argc, argv);
    if (!bridge.Connect() || !bridge.Subscribe()) return g_stop ? 0 : 1;
    RCLCPP_INFO(bridge.log(), "bridging; lidar frame mode: %s", args.lidar_frame.c_str());
    bridge.Run();
  } catch (const std::exception& ex) {
    std::cerr << "pas_ros_bridge: fatal: " << ex.what() << std::endl;
    return 1;
  }
  return g_exit_code;
}
