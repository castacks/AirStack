// Guard-side adapter. No publisher, timer, allocation or independent executor.
#pragma once
#include "matched.h"
#include <atomic>
namespace mavros_interface {
class ReadbackTrace {
 std::atomic<uint64_t> last_{0};
public:
 enum Code { BEGIN=1,SERVICE_UNAVAILABLE,SERVICE_AVAILABLE,RESPONSE_TIMEOUT,RESPONSE_READY,
 TRANSPORT_EXCEPTION,NULL_RESPONSE,WRONG_COUNT,WRONG_TYPE,NONFINITE,WRONG_VALUE,VALID,
 READY_ACCEPT,NOT_INITIALIZED,NEVER_VERIFIED,STALE_VERIFICATION,TICK_LOCK_BUSY,
 ADMIT_NOT_INITIALIZED,ADMIT_LOCK_BUSY,ADMIT_ACCEPT,ADMIT_REJECT,ADMIT_EXCEPTION,REQUEST_SENT };
 uint64_t begin(int64_t,unsigned service=1) noexcept {auto id=rrm_next_id();last_=id;rrm_native_event(RRM_CREATE,nullptr,0,id,service,0,0,0);return id;}
 uint64_t last_request()const noexcept{return last_.load();}
 void completed(uint64_t) noexcept {}
 void mark(uint64_t id,Code code,int64_t,int64_t age=-1,int64_t count=-1,int type=-1,double value=0,unsigned flags=0,int64_t verified=0) noexcept {
  rrm_guard_event(id,code,age,count,type,value,flags,verified);
 }
};
}
