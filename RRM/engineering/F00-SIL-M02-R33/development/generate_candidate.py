from pathlib import Path
import difflib
root=Path.cwd();d=root/'RRM/engineering/F00-SIL-M02-R33/development';p=root/'robot/ros_ws/src/interface/mavros_interface/include/mavros_interface/px4_actuation_guard.hpp';s=p.read_text()
# DIAG_BEGIN/END markers permit exact control-source projection in qualification.
def diag(code):return '\n    // R33_DIAG_BEGIN\n'+code+'\n    // R33_DIAG_END\n'
s=s.replace('#include <mutex>','#include <mutex>\n#include <cstdlib>\n#include "readback_trace.hpp"')
needle='  template<class S>\n'
fields='''  ReadbackTrace trace_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr trace_pub_;
  rclcpp::CallbackGroup::SharedPtr trace_group_;
  rclcpp::TimerBase::SharedPtr trace_timer_;
  static int64_t trace_now() noexcept {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch()).count();
  }
'''
s=s.replace(needle,'  // R33_DIAG_FIELDS_BEGIN\n'+fields+'  // R33_DIAG_FIELDS_END\n\n'+needle)
# Optional diagnostic request ID; all Set calls retain default zero and original behavior.
s=s.replace('bool grounded_write = false) {','bool grounded_write = false, uint64_t trace_id = 0) {\n    // R33_DIAG_BEGIN\n    try {\n    // R33_DIAG_END')
s=s.replace('if (!client->wait_for_service(std::chrono::milliseconds(250))) { return nullptr; }','''if (!client->wait_for_service(std::chrono::milliseconds(250))) {
      // R33_DIAG_BEGIN
      if(trace_id)trace_.mark(trace_id,ReadbackTrace::SERVICE_UNAVAILABLE,trace_now());
      // R33_DIAG_END
      return nullptr;
    }
    // R33_DIAG_BEGIN
    if(trace_id)trace_.mark(trace_id,ReadbackTrace::SERVICE_AVAILABLE,trace_now());
    // R33_DIAG_END''')
s=s.replace('    auto future = client->async_send_request(request);', '''    auto future = client->async_send_request(request);
    // R33_DIAG_BEGIN
    if(trace_id)trace_.mark(trace_id,ReadbackTrace::REQUEST_SENT,trace_now());
    // R33_DIAG_END''')
s=s.replace('      client->remove_pending_request(future);','''      // R33_DIAG_BEGIN
      if(trace_id)trace_.mark(trace_id,ReadbackTrace::RESPONSE_TIMEOUT,trace_now());
      // R33_DIAG_END
      client->remove_pending_request(future);''')
s=s.replace('    return future.get();','''    // R33_DIAG_BEGIN
    if(trace_id)trace_.mark(trace_id,ReadbackTrace::RESPONSE_READY,trace_now());
    // R33_DIAG_END
    return future.get();
    // R33_DIAG_BEGIN
    } catch (...) {
      if(trace_id)trace_.mark(trace_id,ReadbackTrace::TRANSPORT_EXCEPTION,trace_now());
      throw;
    }
    // R33_DIAG_END''')
s=s.replace('    auto response = call<Get>(get_, request);', '''    // R33_DIAG_BEGIN
    const auto trace_id=trace_.begin(trace_now());
    // R33_DIAG_END
    auto response = call<Get>(get_, request, false, trace_id);''')
needle='    std::lock_guard<std::mutex> lock(state_mutex_);\n    verified_at_ = valid ? Clock::now() : Clock::time_point{};\n    return valid;'
replacement='''    // R33_DIAG_BEGIN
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
    return valid;'''
assert needle in s;s=s.replace(needle,replacement)
s=s.replace('if (!query_lock.owns_lock()) { publish_status("QUERY_BUSY"); return; }','''if (!query_lock.owns_lock()) {
        // R33_DIAG_BEGIN
        trace_.mark(0,ReadbackTrace::TICK_LOCK_BUSY,trace_now());
        // R33_DIAG_END
        publish_status("QUERY_BUSY"); return;
      }''')
# Preserve the exact original ready expression and evaluate it once.
needle='''    return initialized_ && verified_at_ != Clock::time_point{} &&
      Clock::now() - verified_at_ <= std::chrono::milliseconds(500);'''
replacement='''    const bool result = initialized_ && verified_at_ != Clock::time_point{} &&
      Clock::now() - verified_at_ <= std::chrono::milliseconds(500);
    // R33_DIAG_BEGIN
    const auto age=verified_at_==Clock::time_point{}?-1:
      std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now()-verified_at_).count();
    const auto reason=result?ReadbackTrace::READY_ACCEPT:!initialized_?ReadbackTrace::NOT_INITIALIZED:
      verified_at_==Clock::time_point{}?ReadbackTrace::NEVER_VERIFIED:ReadbackTrace::STALE_VERIFICATION;
    trace_.mark(trace_.last_request(),reason,trace_now(),age,-1,-1,0,(initialized_?1:0)|(result?2:0),
      std::chrono::duration_cast<std::chrono::nanoseconds>(verified_at_.time_since_epoch()).count());
    // R33_DIAG_END
    return result;'''
assert needle in s;s=s.replace(needle,replacement)
s=s.replace('    if (!initialized_) { return false; }','''    if (!initialized_) {
      // R33_DIAG_BEGIN
      trace_.mark(0,ReadbackTrace::ADMIT_NOT_INITIALIZED,trace_now());
      // R33_DIAG_END
      return false;
    }''')
s=s.replace('    if (!lock.try_lock_for(std::chrono::milliseconds(100))) { return false; }','''    if (!lock.try_lock_for(std::chrono::milliseconds(100))) {
      // R33_DIAG_BEGIN
      trace_.mark(0,ReadbackTrace::ADMIT_LOCK_BUSY,trace_now());
      // R33_DIAG_END
      return false;
    }''')
s=s.replace('    try { return readback(); }\n    catch (const std::exception &) { return false; }','''    try {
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
    }''')
# Default disabled. Separate group/publisher timer; no waits or I/O under query/state locks.
needle='''    clients_group_ = node_.create_callback_group'''
setup='''    // R33_DIAG_SETUP_BEGIN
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
'''
assert needle in s;s=s.replace(needle,setup+needle)
s=s.replace("'\\\\0'","'\\0'")
(d/'px4_actuation_guard.hpp').write_text(s)
old=p.read_text();(d.parent/'PROPOSED_ONLY_GUARD.patch').write_text(''.join(difflib.unified_diff(old.splitlines(True),s.splitlines(True),fromfile='a/robot/ros_ws/src/interface/mavros_interface/include/mavros_interface/px4_actuation_guard.hpp',tofile='b/robot/ros_ws/src/interface/mavros_interface/include/mavros_interface/px4_actuation_guard.hpp')))
print('Isolated candidate generated; operational header unchanged.')
