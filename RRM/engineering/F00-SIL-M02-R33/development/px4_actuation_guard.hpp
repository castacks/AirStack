// Copyright (c) 2026 Carnegie Mellon University. BSD-3-Clause-Clear.
#pragma once

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <mavros_msgs/msg/extended_state.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <yaml-cpp/yaml.h>
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <cstdlib>
#include "readback_trace.hpp"

namespace mavros_interface {
// PX4 profile guard. Startup writes are allowed only with fresh grounded evidence;
// command admission is read-only and never trusts a previous successful readback.
class Px4ActuationGuard {
  using Clock = std::chrono::steady_clock;
  using Get = rcl_interfaces::srv::GetParameters;
  using Set = rcl_interfaces::srv::SetParameters;
  rclcpp::Node &node_;
  rclcpp::CallbackGroup::SharedPtr clients_group_, timer_group_;
  rclcpp::Client<Get>::SharedPtr get_;
  rclcpp::Client<Set>::SharedPtr set_;
  rclcpp::Subscription<mavros_msgs::msg::State>::SharedPtr state_sub_;
  rclcpp::Subscription<mavros_msgs::msg::ExtendedState>::SharedPtr ground_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr ready_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  std::string startup_reason_ = "WAITING_FOR_SAFE_STARTUP";
  rclcpp::TimerBase::SharedPtr timer_;
  std::mutex state_mutex_;
  std::timed_mutex query_mutex_;
  mavros_msgs::msg::State state_;
  uint8_t landed_ = 0;
  Clock::time_point state_at_{}, ground_at_{}, verified_at_{};
  const Clock::time_point started_ = Clock::now();
  double startup_timeout_ = 10.0;
  bool config_valid_ = false, attempted_ = false;
  std::atomic<bool> initialized_{false};
  std::atomic<bool> unsafe_seen_{false};

  // R33_DIAG_FIELDS_BEGIN
  ReadbackTrace trace_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr trace_pub_;
  rclcpp::CallbackGroup::SharedPtr trace_group_;
  rclcpp::TimerBase::SharedPtr trace_timer_;
  static int64_t trace_now() noexcept {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
  }
  // R33_DIAG_FIELDS_END

  template<class S>
  typename S::Response::SharedPtr call(
      const typename rclcpp::Client<S>::SharedPtr &client,
      const typename S::Request::SharedPtr &request, bool grounded_write = false, uint64_t trace_id = 0) {
    // R33_DIAG_BEGIN
    try {
    // R33_DIAG_END
    if (!client->wait_for_service(std::chrono::milliseconds(250))) {
      // R33_DIAG_BEGIN
      if(trace_id)trace_.mark(trace_id,ReadbackTrace::SERVICE_UNAVAILABLE,trace_now());
      // R33_DIAG_END
      return nullptr;
    }
    // R33_DIAG_BEGIN
    if(trace_id)trace_.mark(trace_id,ReadbackTrace::SERVICE_AVAILABLE,trace_now());
    // R33_DIAG_END
    if (grounded_write && !safe_to_configure()) { return nullptr; }
    auto future = client->async_send_request(request);
    // R33_DIAG_BEGIN
    if(trace_id)trace_.mark(trace_id,ReadbackTrace::REQUEST_SENT,trace_now());
    // R33_DIAG_END
    if (future.wait_for(std::chrono::milliseconds(250)) != std::future_status::ready) {
      // R33_DIAG_BEGIN
      if(trace_id)trace_.mark(trace_id,ReadbackTrace::RESPONSE_TIMEOUT,trace_now());
      // R33_DIAG_END
      client->remove_pending_request(future);
      return nullptr;
    }
    // R33_DIAG_BEGIN
    if(trace_id)trace_.mark(trace_id,ReadbackTrace::RESPONSE_READY,trace_now());
    // R33_DIAG_END
    return future.get();
    // R33_DIAG_BEGIN
    } catch (...) {
      if(trace_id)trace_.mark(trace_id,ReadbackTrace::TRANSPORT_EXCEPTION,trace_now());
      throw;
    }
    // R33_DIAG_END
  }

  bool safe_to_configure() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const auto now = Clock::now();
    return !unsafe_seen_ && state_at_ != Clock::time_point{} && ground_at_ != Clock::time_point{} &&
      now - state_at_ <= std::chrono::milliseconds(500) &&
      now - ground_at_ <= std::chrono::milliseconds(500) &&
      state_.connected && !state_.armed &&
      landed_ == mavros_msgs::msg::ExtendedState::LANDED_STATE_ON_GROUND;
  }

  bool readback() {
    auto request = std::make_shared<Get::Request>();
    request->names = {"thrust_scaling"};
    // R33_DIAG_BEGIN
    const auto trace_id=trace_.begin(trace_now());
    // R33_DIAG_END
    auto response = call<Get>(get_, request, false, trace_id);
    const bool valid = response && response->values.size() == 1 &&
      response->values[0].type == rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE &&
      std::isfinite(response->values[0].double_value) && response->values[0].double_value == 1.0;
    // R33_DIAG_BEGIN
    ReadbackTrace::Code outcome=ReadbackTrace::VALID;
    if(!response)outcome=ReadbackTrace::NULL_RESPONSE;
    else if(response->values.size()!=1)outcome=ReadbackTrace::WRONG_COUNT;
    else if(response->values[0].type!=rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE)outcome=ReadbackTrace::WRONG_TYPE;
    else if(!std::isfinite(response->values[0].double_value))outcome=ReadbackTrace::NONFINITE;
    else if(response->values[0].double_value!=1.0)outcome=ReadbackTrace::WRONG_VALUE;
    // R33_DIAG_END
    std::lock_guard<std::mutex> lock(state_mutex_);
    verified_at_ = valid ? Clock::now() : Clock::time_point{};
    // R33_DIAG_BEGIN
    trace_.completed(trace_id);
    trace_.mark(trace_id,outcome,trace_now(),valid?0:-1,response?response->values.size():-1,
      response && response->values.size()==1?response->values[0].type:-1,
      response && response->values.size()==1?response->values[0].double_value:0,initialized_?1:0,
      std::chrono::duration_cast<std::chrono::nanoseconds>(verified_at_.time_since_epoch()).count());
    // R33_DIAG_END
    return valid;
  }

  void publish_status(const std::string &reason) {
    std_msgs::msg::String message;
    message.data = reason;
    status_pub_->publish(message);
  }

  void tick() {
    try {
      std::unique_lock<std::timed_mutex> query_lock(query_mutex_, std::try_to_lock);
      if (!query_lock.owns_lock()) {
        // R33_DIAG_BEGIN
        trace_.mark(0,ReadbackTrace::TICK_LOCK_BUSY,trace_now());
        // R33_DIAG_END
        publish_status("QUERY_BUSY"); return;
      }
      if (config_valid_ && !attempted_) {
        if (unsafe_seen_ || std::chrono::duration<double>(Clock::now() - started_).count() >= startup_timeout_) {
          attempted_ = true;
          startup_reason_ = unsafe_seen_ ? "UNSAFE_BEFORE_INITIALIZATION" : "STARTUP_DEADLINE";
          RCLCPP_ERROR(node_.get_logger(), "Actuation NOT_READY: %s", startup_reason_.c_str());
        } else if (safe_to_configure()) {
          // Wait for service before the final safety check; no delayed write after
          // waiting on discovery. This guard never writes again after an attempt.
          if (!set_->wait_for_service(std::chrono::milliseconds(250))) {
            publish_status("WAITING_FOR_PARAMETER_SERVICE"); return;
          }
          if (!safe_to_configure()) { publish_status("WAITING_FOR_SAFE_STARTUP"); return; }
          attempted_ = true;
          auto request = std::make_shared<Set::Request>();
          rcl_interfaces::msg::Parameter parameter;
          parameter.name = "thrust_scaling";
          parameter.value.type = rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE;
          parameter.value.double_value = 1.0;
          request->parameters = {parameter};
          auto response = call<Set>(set_, request, true);
          initialized_ = response && response->results.size() == 1 &&
            response->results[0].successful && readback() && safe_to_configure();
          startup_reason_ = initialized_ ? "INITIALIZED" : "STARTUP_NOT_VERIFIED";
          RCLCPP_INFO(node_.get_logger(), "PX4 actuation startup: %s",
            initialized_ ? "VERIFIED" : "NOT_READY (restart required)");
        }
      } else if (initialized_) {
        readback();  // Only observe after startup; never repair an active vehicle.
      }
    } catch (const std::exception &error) {
      attempted_ = true; initialized_ = false;
      startup_reason_ = "EXCEPTION";
      RCLCPP_ERROR(node_.get_logger(), "Actuation NOT_READY: %s", error.what());
    }
    std_msgs::msg::Bool message;
    message.data = ready();
    ready_pub_->publish(message);
    publish_status(initialized_ ? (message.data ? "READY" : "READBACK_UNVERIFIED") : startup_reason_);
  }

public:
  explicit Px4ActuationGuard(rclcpp::Node &node) : node_(node) {
    try {
      auto path = node_.declare_parameter<std::string>("mavros_actuation_config", "");
      if (path.empty()) {
        path = ament_index_cpp::get_package_share_directory("interface_bringup") + "/config/px4_config.yaml";
      }
      startup_timeout_ = node_.declare_parameter<double>("actuation_startup_timeout_s", 10.0);
      const auto value = YAML::LoadFile(path)["/**/setpoint_raw"]["ros__parameters"]["thrust_scaling"];
      // Require the explicit normalized floating-point profile, not coercible
      // strings, booleans, integers or an arbitrary deployment scaling factor.
      const auto scalar = value.IsScalar() ? value.Scalar() : "";
      config_valid_ = value.IsScalar() && (value.Tag() == "?" ||
        value.Tag() == "tag:yaml.org,2002:float") &&
        scalar.find_first_of(".eE") != std::string::npos &&
        std::isfinite(value.as<double>()) && value.as<double>() == 1.0 &&
        std::isfinite(startup_timeout_) && startup_timeout_ > 0.0 && startup_timeout_ <= 60.0;
      if (!config_valid_) { throw std::runtime_error("invalid normalized PX4 actuation profile"); }
    } catch (const std::exception &error) {
      config_valid_ = false; attempted_ = true;
      startup_reason_ = "CONFIG_REJECTED";
      RCLCPP_ERROR(node_.get_logger(), "Actuation config rejected: %s", error.what());
    }
    // R33_DIAG_SETUP_BEGIN
    const char *enable=std::getenv("RRM_GUARD_TRACE");
    if(enable && enable[0]=='1' && enable[1]==0) {
      try {
        // A bounded optional delay selects a post-startup window, not a guard timeout.
        int64_t delay_ns=0;
        const char *delay=std::getenv("RRM_GUARD_TRACE_DELAY_S");
        if(delay) {
          char *end=nullptr;const double seconds=std::strtod(delay,&end);
          if(end==delay || *end || !std::isfinite(seconds) || seconds<0 || seconds>3600)throw std::runtime_error("diagnostic delay");
          delay_ns=static_cast<int64_t>(seconds*1e9);
        }
        trace_pub_=node_.create_publisher<std_msgs::msg::String>("actuation_readback_diagnostic",rclcpp::QoS(513).reliable().transient_local());
        trace_group_=node_.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
        trace_timer_=node_.create_wall_timer(std::chrono::milliseconds(200),[this]() {
          trace_.drain([this](const char *text) {
            std_msgs::msg::String msg;msg.data=text;trace_pub_->publish(msg);
          },trace_now());
        },trace_group_);
        trace_.arm(trace_now()+delay_ns);
      } catch (...) {
        // Optional diagnostic setup failure never changes guard config/readiness.
        trace_pub_.reset();trace_timer_.reset();trace_group_.reset();
      }
    }
    // R33_DIAG_SETUP_END
    clients_group_ = node_.create_callback_group(rclcpp::CallbackGroupType::Reentrant);
    timer_group_ = node_.create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    get_ = node_.create_client<Get>("mavros/setpoint_raw/get_parameters",
      rmw_qos_profile_services_default, clients_group_);
    set_ = node_.create_client<Set>("mavros/setpoint_raw/set_parameters",
      rmw_qos_profile_services_default, clients_group_);
    state_sub_ = node_.create_subscription<mavros_msgs::msg::State>("mavros/state", 10,
      [this](mavros_msgs::msg::State::SharedPtr message) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        state_ = *message; state_at_ = Clock::now();
        if (!initialized_ && message->armed) { unsafe_seen_ = true; }
      });
    ground_sub_ = node_.create_subscription<mavros_msgs::msg::ExtendedState>("mavros/extended_state", 10,
      [this](mavros_msgs::msg::ExtendedState::SharedPtr message) {
        std::lock_guard<std::mutex> lock(state_mutex_);
        landed_ = message->landed_state; ground_at_ = Clock::now();
        if (!initialized_ && landed_ == mavros_msgs::msg::ExtendedState::LANDED_STATE_IN_AIR) {
          unsafe_seen_ = true;
        }
      });
    ready_pub_ = node_.create_publisher<std_msgs::msg::Bool>("actuation_ready", 10);
    status_pub_ = node_.create_publisher<std_msgs::msg::String>("actuation_status", 10);
    timer_ = node_.create_wall_timer(std::chrono::milliseconds(200),
      [this]() { tick(); }, timer_group_);
  }

  bool ready() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    const bool result = initialized_ && verified_at_ != Clock::time_point{} &&
      Clock::now() - verified_at_ <= std::chrono::milliseconds(500);
    // R33_DIAG_BEGIN
    const auto age=verified_at_==Clock::time_point{}?-1:
      std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-verified_at_).count();
    const auto reason=result?ReadbackTrace::READY_ACCEPT:!initialized_?ReadbackTrace::NOT_INITIALIZED:
      verified_at_==Clock::time_point{}?ReadbackTrace::NEVER_VERIFIED:ReadbackTrace::STALE_VERIFICATION;
    trace_.mark(trace_.last_request(),reason,trace_now(),age,-1,-1,0,(initialized_?1:0)|(result?2:0),
      std::chrono::duration_cast<std::chrono::nanoseconds>(verified_at_.time_since_epoch()).count());
    // R33_DIAG_END
    return result;
  }

  bool admit() {
    if (!initialized_) {
      // R33_DIAG_BEGIN
      trace_.mark(0,ReadbackTrace::ADMIT_NOT_INITIALIZED,trace_now());
      // R33_DIAG_END
      return false;
    }
    std::unique_lock<std::timed_mutex> lock(query_mutex_, std::defer_lock);
    if (!lock.try_lock_for(std::chrono::milliseconds(100))) {
      // R33_DIAG_BEGIN
      trace_.mark(0,ReadbackTrace::ADMIT_LOCK_BUSY,trace_now());
      // R33_DIAG_END
      return false;
    }
    try {
      const bool result=readback();
      // R33_DIAG_BEGIN
      trace_.mark(trace_.last_request(),result?ReadbackTrace::ADMIT_ACCEPT:ReadbackTrace::ADMIT_REJECT,trace_now());
      // R33_DIAG_END
      return result;
    }
    catch (const std::exception &) {
      // R33_DIAG_BEGIN
      trace_.mark(trace_.last_request(),ReadbackTrace::ADMIT_EXCEPTION,trace_now());
      // R33_DIAG_END
      return false;
    }
  }
};
}  // namespace mavros_interface
