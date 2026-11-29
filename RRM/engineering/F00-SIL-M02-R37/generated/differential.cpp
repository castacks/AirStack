#include <cmath>

#include "readback_trace.hpp"
#include <cassert>
#include <chrono>
#include <future>
#include <memory>
#include <mutex>
#include <vector>
#include <string>
#include <iostream>
#include <stdexcept>
#include <limits>
#include <thread>
#include <condition_variable>
#include <atomic>
using mavros_interface::ReadbackTrace;
struct FakeClock {
 using rep=int64_t;using period=std::nano;using duration=std::chrono::nanoseconds;
 using time_point=std::chrono::time_point<FakeClock,duration>;
 static constexpr bool is_steady=true;
 static std::atomic<int64_t> ticks;
 static time_point now(){return time_point(duration(ticks.load()));}
 static void advance(int64_t ns){ticks+=ns;}
};
std::atomic<int64_t> FakeClock::ticks{1000000000};
namespace rcl_interfaces {namespace msg {struct ParameterType {static constexpr int PARAMETER_DOUBLE=3;};}}
struct Value {int type=3;double double_value=1.0;};
struct Get {
 struct Request {using SharedPtr=std::shared_ptr<Request>;std::vector<std::string> names;};
 struct Response {using SharedPtr=std::shared_ptr<Response>;std::vector<Value> values{{3,1.0}};};
};
struct Script {bool available=true,transport_error=false,null_response=false;int64_t service_ns=0,response_ns=0,wait_overrun_ns=0;std::vector<Value> values{{3,1.0}};};
struct Future {
 Script script;int64_t request_id=77;
 template<class D> std::future_status wait_for(D d){auto cap=std::chrono::duration_cast<std::chrono::nanoseconds>(d).count();FakeClock::advance(std::min(cap,script.response_ns)+script.wait_overrun_ns);return script.response_ns>cap?std::future_status::timeout:std::future_status::ready;}
 Get::Response::SharedPtr get(){if(script.transport_error)throw std::runtime_error("fixture_transport_error");if(script.null_response)return nullptr;auto r=std::make_shared<Get::Response>();r->values=script.values;return r;}
};
template<class S> struct FakeClient {
 using SharedPtr=std::shared_ptr<FakeClient<S>>;
 Script script;int removed=0,sent=0;
 template<class D> bool wait_for_service(D d){auto cap=std::chrono::duration_cast<std::chrono::nanoseconds>(d).count();FakeClock::advance(std::min(cap,script.service_ns));return script.available&&script.service_ns<=cap;}
 Future async_send_request(typename S::Request::SharedPtr request){assert(request->names==std::vector<std::string>{"thrust_scaling"});++sent;return {script};}
 bool remove_pending_request(Future &){++removed;return true;}
 std::shared_ptr<void> get_client_handle(){return std::shared_ptr<void>(this,[](void*){});}
};
namespace rclcpp {template<class S>using Client=FakeClient<S>;}

struct Original {

using Clock=FakeClock;using Get=::Get;
std::shared_ptr<FakeClient<Get>> get_=std::make_shared<FakeClient<Get>>();
std::mutex state_mutex_;std::timed_mutex query_mutex_;
Clock::time_point verified_at_{};std::atomic<bool> initialized_{true};
bool safe_to_configure(){return true;}
template<class S>
typename S::Response::SharedPtr call(
      const typename rclcpp::Client<S>::SharedPtr &client,
      const typename S::Request::SharedPtr &request, bool grounded_write = false) {
    if (!client->wait_for_service(std::chrono::milliseconds(250))) { return nullptr; }
    if (grounded_write && !safe_to_configure()) { return nullptr; }
    auto future = client->async_send_request(request);
    if (future.wait_for(std::chrono::milliseconds(250)) != std::future_status::ready) {
      client->remove_pending_request(future);
      return nullptr;
    }
    return future.get();
  }
bool readback() {
    auto request = std::make_shared<Get::Request>();
    request->names = {"thrust_scaling"};
    auto response = call<Get>(get_, request);
    const bool valid = response && response->values.size() == 1 &&
      response->values[0].type == rcl_interfaces::msg::ParameterType::PARAMETER_DOUBLE &&
      std::isfinite(response->values[0].double_value) && response->values[0].double_value == 1.0;
    std::lock_guard<std::mutex> lock(state_mutex_);
    verified_at_ = valid ? Clock::now() : Clock::time_point{};
    return valid;
  }
bool ready() {
    std::lock_guard<std::mutex> lock(state_mutex_);
    return initialized_ && verified_at_ != Clock::time_point{} &&
      Clock::now() - verified_at_ <= std::chrono::milliseconds(500);
  }
bool admit() {
    if (!initialized_) { return false; }
    std::unique_lock<std::timed_mutex> lock(query_mutex_, std::defer_lock);
    if (!lock.try_lock_for(std::chrono::milliseconds(100))) { return false; }
    try { return readback(); }
    catch (const std::exception &) { return false; }
  }
};
struct Instrumented {

using Clock=FakeClock;using Get=::Get;
std::shared_ptr<FakeClient<Get>> get_=std::make_shared<FakeClient<Get>>();
std::mutex state_mutex_;std::timed_mutex query_mutex_;
Clock::time_point verified_at_{};std::atomic<bool> initialized_{true};
bool safe_to_configure(){return true;}

ReadbackTrace trace_;
static int64_t trace_now(){return FakeClock::now().time_since_epoch().count();}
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
    // R37_DIAG_BEGIN
    const auto *rrm_handle=client->get_client_handle().get();
    rrm_native_event(RRM_ASYNC_RETURN,rrm_handle,future.request_id,trace_id,0,0,0,0);
    // R37_DIAG_END
    // R33_DIAG_BEGIN
    if(trace_id)trace_.mark(trace_id,ReadbackTrace::REQUEST_SENT,trace_now());
    // R33_DIAG_END
    // R37_DIAG_BEGIN
    rrm_native_event(RRM_WAIT_BEGIN,rrm_handle,future.request_id,trace_id,0,250000000,0,0);
    // R37_DIAG_END
    const auto rrm_wait_result=future.wait_for(std::chrono::milliseconds(250));
    // R37_DIAG_BEGIN
    rrm_native_event(RRM_WAIT_END,rrm_handle,future.request_id,trace_id,rrm_wait_result==std::future_status::ready?1:0,0,0,0);
    // R37_DIAG_END
    if (rrm_wait_result != std::future_status::ready) {
      // R33_DIAG_BEGIN
      if(trace_id)trace_.mark(trace_id,ReadbackTrace::RESPONSE_TIMEOUT,trace_now());
      // R33_DIAG_END
      const bool rrm_removed=client->remove_pending_request(future);
      // R37_DIAG_BEGIN
      rrm_native_event(RRM_REMOVE,rrm_handle,future.request_id,trace_id,rrm_removed?1:0,0,0,0);
      // R37_DIAG_END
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
struct Snapshot {bool read,ready,admit;int removed;int64_t verified;bool operator==(const Snapshot &o)const{return read==o.read&&ready==o.ready&&admit==o.admit&&removed==o.removed&&verified==o.verified;}};
template<class T> void enable(T &,bool){}
void enable(Instrumented &,bool){}
template<class T> void drain(T &,bool){}
void drain(Instrumented &,bool){}
template<class T> Snapshot run(const Script &script,int64_t age,bool initialized,bool fail_sink,bool enabled=true){
 FakeClock::ticks=1000000000;T g;enable(g,enabled);g.initialized_=initialized;g.get_->script=script;
 bool r=false;try{r=g.readback();}catch(const std::exception&){}
 drain(g,fail_sink);FakeClock::advance(age);bool ready=g.ready();drain(g,fail_sink);
 bool admit=g.admit();drain(g,fail_sink);
 return {r,ready,admit,g.get_->removed,g.verified_at_.time_since_epoch().count()};
}
int tests=0;
void compare(const char *name,const Script &s,int64_t age=0,bool initialized=true,bool sink=false){
 auto a=run<Original>(s,age,initialized,sink);auto b=run<Instrumented>(s,age,initialized,sink);
 auto disabled=run<Instrumented>(s,age,initialized,sink,false);
 assert(a==b&&a==disabled);++tests;std::cout<<"PASS differential "<<name<<" read="<<b.read<<" ready="<<b.ready<<" admit="<<b.admit<<" removed="<<b.removed<<"\n";
}

int main(){
 Script s;compare("valid",s);
 s.available=false;compare("service_unavailable",s);s=Script{};
 s.response_ns=260000000;compare("missing_response_timeout",s);s=Script{};
 s.response_ns=250000000;compare("exact_timeout_boundary_ready",s);s=Script{};
 s.values={{2,1.0}};compare("wrong_type",s);s=Script{};
 s.values={{3,0.5}};compare("wrong_value",s);s=Script{};
 s.values={{3,std::numeric_limits<double>::quiet_NaN()}};compare("nonfinite",s);s=Script{};
 s.values={};compare("wrong_count",s);s=Script{};
 s.null_response=true;compare("null_response",s);s=Script{};
 s.transport_error=true;compare("transport_exception",s);s=Script{};
 compare("stale_verification",s,500000001);compare("freshness_boundary",s,500000000);
 compare("not_initialized",s,0,false);compare("diagnostics_disabled",s,0,true);

std::cout<<"TOTAL "<<tests<<" PASS_CURRENT_NATIVE_CONTROL_DIFFERENTIAL\n";return 0;}
