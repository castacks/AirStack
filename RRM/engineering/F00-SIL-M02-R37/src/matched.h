// RRM offline diagnostic instrumentation; no command/control APIs.
#ifndef RRM_MATCHED_V1_H
#define RRM_MATCHED_V1_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
// Fixed protocol. No arbitrary payload, parameter names or exception strings.
enum RrmKind { RRM_MAP_CLIENT=1,RRM_MAP_SERVICE,RRM_MAP_CALLBACK,RRM_WRITER_ALIAS,
 RRM_SEND_BEGIN=10,RRM_SEND_END,RRM_SERVER_TAKE,RRM_CALLBACK_BEGIN,RRM_CALLBACK_END,
 RRM_RESPONSE_BEGIN,RRM_RESPONSE_END,RRM_CLIENT_TAKE,
 RRM_CREATE=30,RRM_ASYNC_RETURN,RRM_WAIT_BEGIN,RRM_WAIT_END,RRM_REMOVE,
 RRM_HANDLE_ENTER=40,RRM_PENDING_FOUND,RRM_PROMISE_BEFORE,RRM_PROMISE_AFTER,
 RRM_UNMATCHED_RESPONSE,RRM_GUARD=50,RRM_STARTUP_RESULT };
// flags: bit0=GUID present; remaining flags are event-specific original results.
typedef struct RrmEvent {
 uint64_t index,mono_ns,tid,local_id,handle;
 int64_t wire_seq,code,a,b,source_ns,received_ns;
 uint32_t kind,service,flags,crc;
 uint8_t guid[16]; double scalar; uint64_t aux; uint8_t reserved[24];
} RrmEvent;
typedef struct RrmHeader {
 char magic[8]; uint32_t version,event_size,capacity,pid;
 uint64_t start_ns,duration_ns,wall_ns,mono_lo,mono_hi,start_ticks;
 uint64_t lock,captured,dropped,failures,exited,clock_errors,last_ns;
 char run[64],clock_ns[64];
} RrmHeader;
uint64_t rrm_now(void) noexcept;
uint64_t rrm_next_id(void) noexcept;
void rrm_native_event(uint32_t kind,const void *client,int64_t wire,uint64_t local,
 int64_t code,int64_t a,int64_t b,double value) noexcept;
void rrm_guard_event(uint64_t local,int64_t code,int64_t age,int64_t count,
 int64_t type,double value,unsigned flags,int64_t verified) noexcept;
void rrm_client_event(uint32_t kind,const void *client,int64_t wire,int64_t code) noexcept;
#ifdef __cplusplus
}
static_assert(sizeof(RrmHeader)==256);
static_assert(sizeof(RrmEvent)==160);
#endif

#endif
