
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
 Script script;
 template<class D> std::future_status wait_for(D d){auto cap=std::chrono::duration_cast<std::chrono::nanoseconds>(d).count();FakeClock::advance(std::min(cap,script.response_ns)+script.wait_overrun_ns);return script.response_ns>cap?std::future_status::timeout:std::future_status::ready;}
 Get::Response::SharedPtr get(){if(script.transport_error)throw std::runtime_error("fixture_transport_error");if(script.null_response)return nullptr;auto r=std::make_shared<Get::Response>();r->values=script.values;return r;}
};
template<class S> struct FakeClient {
 using SharedPtr=std::shared_ptr<FakeClient<S>>;
 Script script;int removed=0,sent=0;
 template<class D> bool wait_for_service(D d){auto cap=std::chrono::duration_cast<std::chrono::nanoseconds>(d).count();FakeClock::advance(std::min(cap,script.service_ns));return script.available&&script.service_ns<=cap;}
 Future async_send_request(typename S::Request::SharedPtr request){assert(request->names==std::vector<std::string>{"thrust_scaling"});++sent;return {script};}
 void remove_pending_request(Future &){++removed;}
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
void enable(Instrumented &g,bool on){if(on)g.trace_.arm(FakeClock::ticks);}
template<class T> void drain(T &,bool){}
void drain(Instrumented &g,bool fail){g.trace_.drain([&](const char*){if(fail)throw std::runtime_error("sink");},FakeClock::ticks);}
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
void diagnostic_reason(const char *name,Script s,ReadbackTrace::Code expected){
 FakeClock::ticks=1000000000;Instrumented g;g.trace_.arm(FakeClock::ticks);g.get_->script=s;
 try{g.readback();}catch(const std::exception&){}
 bool found=false;uint64_t previous=0;ReadbackTrace::Event e;
 while(g.trace_.pop(e)){assert(e.sequence==previous++);assert(e.request==1);if(e.code==expected)found=true;}
 assert(found);++tests;std::cout<<"PASS outcome "<<name<<" code="<<expected<<"\n";
}
void emit_fixture(const char *label,Script script,int64_t age=0){
 FakeClock::ticks=1000000000;Instrumented g;g.trace_.arm(FakeClock::ticks);g.get_->script=script;
 try{g.readback();}catch(const std::exception&){}
 FakeClock::advance(age);g.ready();
 for(int i=0;i<100;++i)g.trace_.drain([&](const char *text){std::cout<<"{\"offline_fixture\":true,\"case\":\""<<label<<"\",\"event\":"<<text<<"}\n";},10000000000LL);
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
 compare("not_initialized",s,0,false);compare("logging_sink_failure",s,0,true,true);
 // An interrupted provider clears verification; recovery does not require reinitializing.
 FakeClock::ticks=1000000000;Instrumented g;g.trace_.arm(FakeClock::ticks);
 assert(g.readback()&&g.ready());g.get_->script.available=false;assert(!g.readback()&&!g.ready());g.get_->script.available=true;assert(g.readback()&&g.ready());++tests;std::cout<<"PASS service_interruption_recovery\n";
 // Removed late future never mutates verified_at_; next accepted response owns the refresh.
 g.get_->script.response_ns=260000000;assert(!g.readback()&&g.get_->removed==1);assert(g.verified_at_==FakeClock::time_point{});
 g.get_->script.response_ns=0;assert(g.readback());auto verified=g.verified_at_;FakeClock::advance(1000000);assert(g.verified_at_==verified);++tests;std::cout<<"PASS late_reordered_removed_future\n";
 // Contention gives the unchanged original100ms admission timeout, without issuing a second request.
 for(int mode=0;mode<2;++mode){
  std::promise<void> held,release;auto f=release.get_future();
  if(mode==0){Original h;std::thread t([&]{h.query_mutex_.lock();held.set_value();f.wait();h.query_mutex_.unlock();});held.get_future().wait();assert(!h.admit()&&h.get_->sent==0);release.set_value();t.join();}
  else{Instrumented h;h.trace_.arm(FakeClock::ticks);std::thread t([&]{h.query_mutex_.lock();held.set_value();f.wait();h.query_mutex_.unlock();});held.get_future().wait();assert(!h.admit()&&h.get_->sent==0);release.set_value();t.join();}
 }++tests;std::cout<<"PASS concurrent_query_serialization\n";
 // Diagnostic stream bounds, concurrent recording and failure isolation.
 ReadbackTrace trace;trace.arm(1000000000);
 std::vector<std::thread> workers;
 for(int j=0;j<4;++j)workers.emplace_back([&]{for(int i=0;i<1000;++i){auto id=trace.begin(1000000000+i);trace.mark(id,ReadbackTrace::VALID,1000000000+i);}});
 for(auto &t:workers){t.join();}
 assert(trace.stats().captured<=ReadbackTrace::capacity&&trace.stats().dropped>0);
 size_t messages=0;for(int i=0;i<100;++i)trace.drain([&](const char *text){assert(std::string(text).size()<512);++messages;},10000000000LL);
 assert(messages<=ReadbackTrace::capacity+1);++tests;std::cout<<"PASS bounded_concurrent_trace\n";
 ReadbackTrace failed;failed.arm(1);failed.mark(1,ReadbackTrace::VALID,2);failed.drain([](const char*){throw 1;},3);assert(failed.stats().publish_failed==1);++tests;std::cout<<"PASS diagnostic_logging_failure\n";
 ReadbackTrace outside;outside.arm(100);assert(outside.begin(99)==0);assert(outside.begin(8000000101LL)==0);++tests;std::cout<<"PASS bounded_capture_window\n";
 s=Script{};diagnostic_reason("valid",s,ReadbackTrace::VALID);
 s.available=false;diagnostic_reason("service_unavailable",s,ReadbackTrace::SERVICE_UNAVAILABLE);
 s=Script{};s.response_ns=260000000;diagnostic_reason("native_timeout",s,ReadbackTrace::RESPONSE_TIMEOUT);
 s=Script{};s.values={{2,1}};diagnostic_reason("wrong_type",s,ReadbackTrace::WRONG_TYPE);
 s=Script{};s.values={{3,.5}};diagnostic_reason("wrong_value",s,ReadbackTrace::WRONG_VALUE);
 s=Script{};s.values={};diagnostic_reason("wrong_count",s,ReadbackTrace::WRONG_COUNT);
 s=Script{};s.transport_error=true;diagnostic_reason("transport_exception",s,ReadbackTrace::TRANSPORT_EXCEPTION);
 s=Script{};s.response_ns=240000000;s.wait_overrun_ns=30000000;compare("scheduler_late_ready_preserves_native_acceptance",s);
 FakeClock::ticks=1000000000;Instrumented aged;aged.trace_.arm(FakeClock::ticks);assert(aged.readback());FakeClock::advance(500000001);assert(!aged.ready());
 ReadbackTrace::Event age_event;bool age_found=false;
 while(aged.trace_.pop(age_event)){if(age_event.code==ReadbackTrace::STALE_VERIFICATION){assert(age_event.verified_ns==1000000000&&age_event.age_ns==500000001);age_found=true;}}
 assert(age_found);++tests;std::cout<<"PASS verification_timestamp_deadline_and_stale_reason\n";
 emit_fixture("valid",Script{});emit_fixture("stale_success",Script{},500000001);
 s=Script{};s.response_ns=260000000;emit_fixture("response_timeout",s);
 s=Script{};s.available=false;emit_fixture("service_unavailable",s);
 s=Script{};s.values={{2,1}};emit_fixture("wrong_type",s);
 s=Script{};s.values={{3,.5}};emit_fixture("wrong_value",s);
 s=Script{};s.transport_error=true;emit_fixture("transport_exception",s);
 std::cout<<"TOTAL "<<tests<<" PASS\n";
}
