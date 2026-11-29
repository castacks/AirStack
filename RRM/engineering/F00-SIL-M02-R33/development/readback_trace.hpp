// Isolated R33 diagnostic candidate. No control, ROS, file, or actuation APIs.
#pragma once
#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>

namespace mavros_interface {
class ReadbackTrace {
public:
  enum Code { BEGIN=1, SERVICE_UNAVAILABLE, SERVICE_AVAILABLE, RESPONSE_TIMEOUT,
    RESPONSE_READY, TRANSPORT_EXCEPTION, NULL_RESPONSE, WRONG_COUNT, WRONG_TYPE,
    NONFINITE, WRONG_VALUE, VALID, READY_ACCEPT, NOT_INITIALIZED, NEVER_VERIFIED,
    STALE_VERIFICATION, TICK_LOCK_BUSY, ADMIT_NOT_INITIALIZED, ADMIT_LOCK_BUSY,
    ADMIT_ACCEPT, ADMIT_REJECT, ADMIT_EXCEPTION, REQUEST_SENT };
  struct Event {
    uint64_t sequence=0, request=0;
    int64_t monotonic_ns=0, age_ns=-1, count=-1, verified_ns=0;
    int code=0, type=-1;
    double value=0;
    unsigned flags=0;
  };
  struct Stats { uint64_t captured, dropped, sent, publish_failed; bool expired; };
  static constexpr size_t capacity=512;
  static constexpr int64_t duration_ns=8000000000LL;
private:
  std::array<Event,capacity> events_{};
  std::atomic_flag lock_=ATOMIC_FLAG_INIT;
  std::atomic<bool> enabled_{false}, expired_{false}, summary_attempted_{false};
  std::atomic<uint64_t> next_{0}, last_{0}, captured_{0}, dropped_{0}, sent_{0}, failed_{0};
  int64_t starts_=0;
  size_t read_=0,write_=0;
public:
  // One prospective capture per process; offset supplied only by reviewed startup wiring.
  void arm(int64_t start_ns) noexcept { starts_=start_ns;enabled_=true; }
  uint64_t begin(int64_t now) noexcept {
    if (!enabled_ || now<starts_ || now-starts_>duration_ns) return 0;
    const auto id=++next_; mark(id,BEGIN,now);return id;
  }
  uint64_t last_request() const noexcept { return next_.load(); }
  void completed(uint64_t id) noexcept { if(id)last_=id; }
  void mark(uint64_t id,Code code,int64_t now,int64_t age=-1,
            int64_t count=-1,int type=-1,double value=0,unsigned flags=0,int64_t verified=0) noexcept {
    if(!enabled_ || expired_ || now<starts_)return;
    if(now-starts_>duration_ns){expired_=true;return;}
    if(lock_.test_and_set(std::memory_order_acquire)){++dropped_;return;}
    if(expired_){lock_.clear(std::memory_order_release);return;}
    if(captured_>=capacity || write_-read_>=capacity){++dropped_;lock_.clear(std::memory_order_release);return;}
    Event e; e.sequence=captured_++; e.request=id;e.monotonic_ns=now;e.age_ns=age;
    e.code=code;e.count=count;e.type=type;e.value=std::isfinite(value)?value:0;
    e.flags=flags;e.verified_ns=verified;events_[write_++%capacity]=e;
    lock_.clear(std::memory_order_release);
  }
  bool pop(Event &e) noexcept {
    if(lock_.test_and_set(std::memory_order_acquire))return false;
    if(read_==write_){lock_.clear(std::memory_order_release);return false;}
    e=events_[read_++%capacity];lock_.clear(std::memory_order_release);return true;
  }
  Stats stats() const noexcept {return {captured_,dropped_,sent_,failed_,expired_};}
  template<class Sink> void drain(Sink sink,int64_t now) noexcept {
    if(!enabled_)return;
    if(now-starts_>duration_ns)expired_=true;
    // At most8 queued records per separate drain callback; no guard lock taken.
    Event e;
    for(int i=0;i<8 && pop(e);++i){
      char text[512];const auto s=stats();
      const int n=std::snprintf(text,sizeof(text),
        "{\"schema\":\"rrm-guard-readback/v1\",\"seq\":%llu,\"request\":%llu,"
        "\"mono_ns\":%lld,\"code\":%d,\"age_ns\":%lld,\"count\":%lld,"
        "\"type\":%d,\"double_value\":%.17g,\"flags\":%u,\"dropped\":%llu,\"publish_failed\":%llu,\"verified_ns\":%lld,\"freshness_deadline_ns\":%lld}",
        (unsigned long long)e.sequence,(unsigned long long)e.request,(long long)e.monotonic_ns,
        e.code,(long long)e.age_ns,(long long)e.count,e.type,e.value,e.flags,
        (unsigned long long)s.dropped,(unsigned long long)s.publish_failed,(long long)e.verified_ns,(long long)(e.verified_ns?e.verified_ns+500000000LL:-1));
      if(n<0 || static_cast<size_t>(n)>=sizeof(text)){++failed_;continue;}
      try{sink(text);++sent_;}catch(...){++failed_;}
    }
    // One bounded final summary; missing summary means incomplete diagnostics.
    if(expired_ && !lock_.test_and_set(std::memory_order_acquire)) {
      const bool finish=read_==write_ && !summary_attempted_.exchange(true);
      lock_.clear(std::memory_order_release);
      if(finish){
        char text[512];const auto s=stats();
        std::snprintf(text,sizeof(text),"{\"schema\":\"rrm-guard-readback-summary/v1\",\"captured\":%llu,\"dropped\":%llu,\"sent\":%llu,\"publish_failed\":%llu,\"last_started\":%llu,\"last_completed\":%llu}",
          (unsigned long long)s.captured,(unsigned long long)s.dropped,(unsigned long long)s.sent,(unsigned long long)s.publish_failed,(unsigned long long)next_.load(),(unsigned long long)last_.load());
        try{sink(text);}catch(...){++failed_;}
      }
    }
  }
};
} // namespace mavros_interface
