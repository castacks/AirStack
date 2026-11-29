import re,json,hashlib
from pathlib import Path
ROOT=Path.cwd();D=ROOT/'RRM/engineering/F00-SIL-M02-R33/development'
original=(ROOT/'robot/ros_ws/src/interface/mavros_interface/include/mavros_interface/px4_actuation_guard.hpp').read_text();candidate=(D/'px4_actuation_guard.hpp').read_text()
# Exact token projection strips only marked diagnostics and single-evaluation result temporaries.
p=candidate
for tag in ['FIELDS','SETUP']:
 p=re.sub(r'\s*// R33_DIAG_'+tag+r'_BEGIN.*?// R33_DIAG_'+tag+r'_END','',p,flags=re.S)
p=re.sub(r'\s*// R33_DIAG_BEGIN.*?// R33_DIAG_END','',p,flags=re.S)
p=p.replace('#include <cstdlib>\n','').replace('#include "readback_trace.hpp"\n','').replace('bool grounded_write = false, uint64_t trace_id = 0)','bool grounded_write = false)')
p=p.replace('call<Get>(get_, request, false, trace_id)','call<Get>(get_, request)')
p=re.sub(r'const bool result = (initialized_.*?milliseconds\(500\));\s*return result;',r'return \1;',p,flags=re.S)
p=re.sub(r'const bool result=readback\(\);\s*return result;','return readback();',p)
def tokens(s):
 s=re.sub(r'//[^\n]*|/\*.*?\*/','',s,flags=re.S)
 return re.findall(r'"(?:\\.|[^"\\])*"|\w+|[^\s]',s)
assert tokens(p)==tokens(original),'CONTROL_SOURCE_PROJECTION_MISMATCH'
(D.parent/'CONTROL_SOURCE_PROJECTION.json').write_text(json.dumps(dict(result='EXACT_TOKEN_MATCH_AFTER_MARKED_DIAGNOSTIC_REMOVAL_AND_RESULT_TEMP_NORMALIZATION',original_sha256=hashlib.sha256(original.encode()).hexdigest(),candidate_sha256=hashlib.sha256(candidate.encode()).hexdigest(),scope='Unchanged original token sequence/predicates/timeouts/writes; not hard-real-time equivalence'),indent=2)+'\n')
def method(s,needle,template=False):
 start=s.index(needle);brace=s.index('{',start);depth=1;i=brace+1
 while depth:
  if s[i]=='{':depth+=1
  elif s[i]=='}':depth-=1
  i+=1
 out=s[start:i]
 if template:out='template<class S>\n'+out
 return out
parts=lambda s: '\n'.join([method(s,'typename S::Response::SharedPtr call(',True),method(s,'bool readback()'),method(s,'bool ready()'),method(s,'bool admit()')])
preamble=r'''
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
'''
fields=r'''
using Clock=FakeClock;using Get=::Get;
std::shared_ptr<FakeClient<Get>> get_=std::make_shared<FakeClient<Get>>();
std::mutex state_mutex_;std::timed_mutex query_mutex_;
Clock::time_point verified_at_{};std::atomic<bool> initialized_{true};
bool safe_to_configure(){return true;}
'''
extra=r'''
ReadbackTrace trace_;
static int64_t trace_now(){return FakeClock::now().time_since_epoch().count();}
'''
cpp=preamble+'\nstruct Original {\n'+fields+parts(original)+'\n};\nstruct Instrumented {\n'+fields+extra+parts(candidate)+'\n};\n'
cpp+=r'''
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
'''
(D/'differential_guard_test.cpp').write_text(cpp)
print('Control-source token projection PASS; native differential harness generated from exact methods.')
