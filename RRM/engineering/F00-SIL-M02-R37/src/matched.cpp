// RRM R37 observational interposer. Calls original ROS APIs once, unchanged.
#include "matched.h"
#include <rcl/client.h>
#include <rcl/service.h>
#include <rmw/rmw.h>
#include <rmw_fastrtps_shared_cpp/custom_client_info.hpp>
#include <dlfcn.h>
#include <unistd.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/syscall.h>
#include <fcntl.h>
#include <time.h>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <cstdio>
#include <cmath>
#include <atomic>
#include <limits.h>
#include <thread>
#include <chrono>

namespace {
RrmHeader *header=nullptr;RrmEvent *events=nullptr;uint64_t *committed=nullptr;size_t mapped_size=0;
static_assert(std::atomic<uint64_t>::is_always_lock_free);
static_assert(std::atomic<uintptr_t>::is_always_lock_free);
std::atomic<uint64_t> next_id{0};bool enabled=false;
int journal_fd=-1;std::thread *drainer=nullptr;std::atomic<bool> shutting_down{false};
struct Entry {std::atomic<uintptr_t> handle{0},callback{0};unsigned service=0;uint8_t guid[16]{};bool gid=false;};
Entry clients[32],servers[32];
thread_local struct Context {uintptr_t handle=0,callback=0;rmw_request_id_t id{};unsigned service=0;} context;
thread_local unsigned take_depth=0;
#define REAL(name) decltype(&name) real_##name=nullptr
REAL(rcl_client_init);REAL(rcl_service_init);REAL(rcl_client_fini);REAL(rcl_service_fini);
REAL(rcl_send_request);REAL(rcl_take_request_with_info);REAL(rcl_take_response_with_info);
REAL(rcl_take_request);REAL(rcl_take_response);REAL(rcl_send_response);
using AddCallback=void(*)(const void*,const void*);using StartCallback=void(*)(const void*,bool);using EndCallback=void(*)(const void*);
AddCallback real_added=nullptr;StartCallback real_start=nullptr;EndCallback real_end=nullptr;
uint64_t now(){timespec t{};if(clock_gettime(CLOCK_MONOTONIC,&t)!=0)return 0;return uint64_t(t.tv_sec)*1000000000+t.tv_nsec;}
uint32_t checksum(const RrmEvent &e){auto *p=reinterpret_cast<const unsigned char*>(&e);uint32_t h=2166136261u;for(size_t i=0;i<sizeof(e);++i)h=(h^p[i])*16777619u;return h;}
struct KeepErrno {int value=errno;~KeepErrno(){errno=value;}};
void emit(RrmEvent e) noexcept {
 KeepErrno keep;if(!header)return;
 auto t=now();if(!t){__atomic_fetch_add(&header->clock_errors,1,__ATOMIC_RELAXED);return;}
 if(t<header->start_ns || t-header->start_ns>header->duration_ns)return;
 __atomic_fetch_add(&header->lock,1,__ATOMIC_ACQ_REL);
 auto n=__atomic_fetch_add(&header->captured,1,__ATOMIC_RELAXED);
 if(n>=header->capacity){__atomic_fetch_add(&header->dropped,1,__ATOMIC_RELAXED);__atomic_fetch_sub(&header->lock,1,__ATOMIC_RELEASE);return;}
 t=now();static thread_local uint64_t previous=0;
 if(!t || t<previous || t<header->start_ns || t-header->start_ns>header->duration_ns){__atomic_fetch_add(&header->clock_errors,1,__ATOMIC_RELAXED);__atomic_fetch_sub(&header->lock,1,__ATOMIC_RELEASE);return;}
 previous=t;e.index=n;e.mono_ns=t;e.tid=syscall(SYS_gettid);e.crc=0;e.crc=checksum(e);
 events[n]=e;__atomic_store_n(&committed[n],1,__ATOMIC_RELEASE);
 __atomic_fetch_sub(&header->lock,1,__ATOMIC_RELEASE);
}
Entry *find(Entry *table,const void *h){for(unsigned i=0;i<32;++i)if(table[i].handle.load(std::memory_order_acquire)==reinterpret_cast<uintptr_t>(h) && h)return &table[i];return nullptr;}
unsigned service_id(const char *name){if(!name)return 0;const char *root="/robot_1/interface/mavros/setpoint_raw/";if(std::strncmp(name,root,std::strlen(root)))return 0;name+=std::strlen(root);return !std::strcmp(name,"get_parameters")?1:!std::strcmp(name,"set_parameters")?2:0;}
Entry *add(Entry *table,const void *h,unsigned service,const rmw_gid_t *gid=nullptr){
 if(!enabled || !service)return nullptr;
 for(unsigned i=0;i<32;++i){uintptr_t vacant=0;if(!table[i].handle.compare_exchange_strong(vacant,1,std::memory_order_acq_rel))continue;
  table[i].service=service;table[i].gid=gid!=nullptr;if(gid)std::memcpy(table[i].guid,gid->data,16);else std::memset(table[i].guid,0,16);
  table[i].callback=0;table[i].handle.store(reinterpret_cast<uintptr_t>(h),std::memory_order_release);return &table[i];
 }
 if(header){__atomic_fetch_add(&header->failures,1,__ATOMIC_RELAXED);}
 return nullptr;
}
void event(uint32_t kind,Entry *entry,const void *handle,int64_t seq=0,const rmw_request_id_t *id=nullptr,int64_t code=0,int64_t a=0,int64_t b=0,int64_t src=0,int64_t recv=0){
 if(!entry){return;}
 RrmEvent e{};e.kind=kind;e.service=entry->service;e.handle=reinterpret_cast<uintptr_t>(handle);e.wire_seq=seq;e.code=code;e.a=a;e.b=b;e.source_ns=src;e.received_ns=recv;
 if(id){e.wire_seq=id->sequence_number;std::memcpy(e.guid,id->writer_guid,16);e.flags|=1;}
 else if(entry->gid){std::memcpy(e.guid,entry->guid,16);e.flags|=1;}
 emit(e);
}
template<class T> void resolve(T &slot,const char *name){slot=reinterpret_cast<T>(dlsym(RTLD_NEXT,name));if(!slot)_exit(78);}
bool write_header(uint64_t count,uint64_t seal,uint64_t busy) {
 RrmHeader h{};std::memcpy(h.magic,header->magic,8);h.version=header->version;h.event_size=header->event_size;h.capacity=header->capacity;h.pid=header->pid;
 h.start_ns=header->start_ns;h.duration_ns=header->duration_ns;h.wall_ns=header->wall_ns;h.mono_lo=header->mono_lo;h.mono_hi=header->mono_hi;h.start_ticks=header->start_ticks;
 h.lock=busy;h.captured=count;h.dropped=__atomic_load_n(&header->dropped,__ATOMIC_RELAXED);h.failures=__atomic_load_n(&header->failures,__ATOMIC_RELAXED);h.clock_errors=__atomic_load_n(&header->clock_errors,__ATOMIC_RELAXED);h.last_ns=count?events[count-1].mono_ns:0;h.exited=seal;
 std::memcpy(h.run,header->run,64);std::memcpy(h.clock_ns,header->clock_ns,64);
 return pwrite(journal_fd,&h,sizeof(h),0)==sizeof(h);
}
void drain_file() noexcept {
 uint64_t written=0;
 for(unsigned iteration=0;iteration<7000;++iteration){ // <=70s including permitted start offset
  auto count=__atomic_load_n(&header->captured,__ATOMIC_ACQUIRE);if(count>header->capacity)count=header->capacity;
  if(count>written){
   if(!write_header(written,0,1))break;
   unsigned budget=16;
   while(written<count && budget--){
    if(!__atomic_load_n(&committed[written],__ATOMIC_ACQUIRE))break;
    if(pwrite(journal_fd,&events[written],sizeof(RrmEvent),sizeof(RrmHeader)+written*sizeof(RrmEvent))!=sizeof(RrmEvent))goto failure;
    ++written;
   }
  }
  {auto t=now();bool expired=t>=header->start_ns+header->duration_ns;bool stop=shutting_down.load();
   if((expired||stop) && __atomic_load_n(&header->lock,__ATOMIC_ACQUIRE)==0 && written==__atomic_load_n(&header->captured,__ATOMIC_ACQUIRE)){
    if(!write_header(written,t,0)){goto failure;}
    return;
   }
   if(!write_header(written,0,0))break;
   if(expired && t-header->start_ns-header->duration_ns>200000000ULL)break;
   if(stop){if(written<count && __atomic_load_n(&committed[written],__ATOMIC_ACQUIRE))continue;break;}
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(10));
 }
 failure:__atomic_fetch_add(&header->failures,1,__ATOMIC_RELAXED);write_header(written,0,1);
}
void initialize() {
 #define RES(name) resolve(real_##name,#name)
 RES(rcl_client_init);RES(rcl_service_init);RES(rcl_client_fini);RES(rcl_service_fini);RES(rcl_send_request);RES(rcl_take_request_with_info);RES(rcl_take_response_with_info);RES(rcl_take_request);RES(rcl_take_response);RES(rcl_send_response);
 resolve(real_added,"ros_trace_rclcpp_service_callback_added");resolve(real_start,"ros_trace_callback_start");resolve(real_end,"ros_trace_callback_end");
 const char *on=std::getenv("RRM_MATCHED_READBACK");if(!on || std::strcmp(on,"1"))return;
 const char *domain=std::getenv("ROS_DOMAIN_ID"),*test=std::getenv("RRM_MATCHED_OFFLINE_TEST");
 bool offline=test && !std::strcmp(test,"1");
 if(!domain || std::strcmp(domain,offline?"197":"1"))return;
 const char *file=std::getenv("RRM_MATCHED_FILE"),*run=std::getenv("RRM_MATCHED_RUN"),*role=std::getenv("RRM_MATCHED_ROLE");
 if(!file || !run || !role || std::strlen(run)>63 || file[0]!='/' || (std::strcmp(role,"native") && std::strcmp(role,"server")))return;
 if(!offline){
  const char *bind="/root/AirStack/robot/ros_ws/.rrm-diagnostics";
  char realbind[PATH_MAX]{},parent[PATH_MAX]{},realparent[PATH_MAX]{},wanted[16]{};
  const char *slash=std::strrchr(file,'/');size_t length=slash?size_t(slash-file):0;
  if(!slash || length>=PATH_MAX || !length)return;
  std::memcpy(parent,file,length);std::snprintf(wanted,sizeof(wanted),"%s.bin",role);
  if(std::strcmp(slash+1,wanted) || !realpath(bind,realbind) || !realpath(parent,realparent))return;
  size_t prefix=std::strlen(realbind);
  if(std::strncmp(realparent,realbind,prefix) || realparent[prefix]!='/' || std::strchr(realparent+prefix+1,'/') || std::strcmp(realparent+prefix+1,run))return;
 }
 for(const char *p=run;*p;++p)if(!((*p>='a'&&*p<='z')||(*p>='A'&&*p<='Z')||(*p>='0'&&*p<='9')||*p=='-'||*p=='_'))return;
 int fd=open(file,O_CREAT|O_EXCL|O_RDWR|O_NOFOLLOW|O_CLOEXEC,0600);if(fd<0)return;
 unsigned cap=!std::strcmp(role,"native")?1024:512;size_t journal_size=sizeof(RrmHeader)+cap*sizeof(RrmEvent);mapped_size=journal_size+cap*sizeof(uint64_t);
 if(ftruncate(fd,journal_size)!=0){close(fd);return;}
 auto *p=mmap(nullptr,mapped_size,PROT_READ|PROT_WRITE,MAP_PRIVATE|MAP_ANONYMOUS,-1,0);if(p==MAP_FAILED){close(fd);return;}journal_fd=fd;
 std::memset(p,0,mapped_size);if(mlock(p,mapped_size)!=0){close(fd);munmap(p,mapped_size);journal_fd=-1;return;}header=static_cast<RrmHeader*>(p);events=reinterpret_cast<RrmEvent*>(header+1);committed=reinterpret_cast<uint64_t*>(events+cap);
 std::memcpy(header->magic,"RRM37V1",8);header->version=1;header->event_size=sizeof(RrmEvent);header->capacity=cap;header->pid=getpid();header->duration_ns=8000000000ULL;
 header->mono_lo=now();timespec wall{};clock_gettime(CLOCK_REALTIME,&wall);header->wall_ns=uint64_t(wall.tv_sec)*1000000000+wall.tv_nsec;header->mono_hi=now();header->start_ns=header->mono_hi;
 const char *start=std::getenv("RRM_MATCHED_START_NS");if(start){char *end=nullptr;errno=0;auto v=std::strtoull(start,&end,10);if(errno || end==start || *end || (v>header->start_ns && v-header->start_ns>60000000000ULL)){header->failures=1;return;}header->start_ns=v;}
 std::strncpy(header->run,run,63);if(readlink("/proc/self/ns/time",header->clock_ns,63)<=0){header->failures=1;return;}
 // Parse kernel start ticks at startup only. No strings/files on record path.
 FILE *stat=std::fopen("/proc/self/stat","r");if(stat){char line[2048]{};if(std::fgets(line,sizeof(line),stat)){char *q=std::strrchr(line,')');if(q){q+=2;for(int i=3;i<22 && *q;++i){q=std::strchr(q,' ');if(!q)break;++q;}if(q)header->start_ticks=std::strtoull(q,nullptr,10);}}std::fclose(stat);}
 enabled=true;try{drainer=new std::thread(drain_file);}catch(...){enabled=false;header->failures=1;write_header(0,0,1);}
}
__attribute__((constructor)) void boot(){initialize();}
__attribute__((destructor)) void finish(){if(header){shutting_down=true;if(drainer){drainer->join();delete drainer;}if(journal_fd>=0)close(journal_fd);munlock(header,mapped_size);munmap(header,mapped_size);}}
}
extern "C" uint64_t rrm_now() noexcept {return now();}
extern "C" uint64_t rrm_next_id() noexcept {return enabled?++next_id:0;}
extern "C" void rrm_native_event(uint32_t kind,const void *client,int64_t wire,uint64_t local,int64_t code,int64_t a,int64_t b,double value) noexcept {
 if(!enabled){return;}
 auto *entry=find(clients,client);RrmEvent e{};e.kind=kind;e.local_id=local;e.handle=reinterpret_cast<uintptr_t>(client);e.wire_seq=wire;e.code=code;e.a=a;e.b=b;e.scalar=std::isfinite(value)?value:0;
 if(entry){e.service=entry->service;if(entry->gid){e.flags=1;std::memcpy(e.guid,entry->guid,16);}}emit(e);
}
extern "C" void rrm_guard_event(uint64_t local,int64_t code,int64_t age,int64_t count,int64_t type,double value,unsigned flags,int64_t verified) noexcept {
 if(!enabled){return;}
 RrmEvent e{};e.kind=RRM_GUARD;e.local_id=local;e.code=code;e.a=age;e.b=verified;e.source_ns=count;e.received_ns=type;e.scalar=std::isfinite(value)?value:0;e.flags=flags<<1;emit(e);
}
extern "C" void rrm_client_event(uint32_t kind,const void *client,int64_t wire,int64_t code) noexcept {if(enabled)event(kind,find(clients,client),client,wire,nullptr,code);}
extern "C" rcl_ret_t rcl_client_init(rcl_client_t *c,const rcl_node_t *n,const rosidl_service_type_support_t *ts,const char *name,const rcl_client_options_t *o){
 auto rc=real_rcl_client_init(c,n,ts,name,o);KeepErrno keep;if(rc==RCL_RET_OK && enabled){unsigned id=service_id(rcl_client_get_service_name(c));if(id){rmw_gid_t writer{},reader{};auto *rmw=rcl_client_get_rmw_handle(c);
 bool ok=rmw && rmw->implementation_identifier && !std::strcmp(rmw->implementation_identifier,"rmw_fastrtps_cpp") && rmw_get_gid_for_client(rmw,&writer)==RMW_RET_OK;
 if(ok){
  auto *info=static_cast<CustomClientInfo*>(rmw->data);uint8_t expected[16]{};
  std::memcpy(expected,info->writer_guid_.guidPrefix.value,12);std::memcpy(expected+12,info->writer_guid_.entityId.value,4);
  ok=!std::memcmp(expected,writer.data,16);
  if(ok){std::memcpy(reader.data,info->reader_guid_.guidPrefix.value,12);std::memcpy(reader.data+12,info->reader_guid_.entityId.value,4);}
 }
 auto *e=add(clients,c,id,ok?&reader:nullptr);event(RRM_MAP_CLIENT,e,c);
 if(ok){RrmEvent alias{};alias.kind=RRM_WRITER_ALIAS;alias.service=id;alias.handle=reinterpret_cast<uintptr_t>(c);alias.flags=1;std::memcpy(alias.guid,writer.data,16);emit(alias);}
 else if(header)__atomic_fetch_add(&header->failures,1,__ATOMIC_RELAXED);}}return rc;
}
extern "C" rcl_ret_t rcl_service_init(rcl_service_t *s,const rcl_node_t *n,const rosidl_service_type_support_t *ts,const char *name,const rcl_service_options_t *o){
 auto rc=real_rcl_service_init(s,n,ts,name,o);KeepErrno keep;if(rc==RCL_RET_OK && enabled){auto *e=add(servers,s,service_id(rcl_service_get_service_name(s)));event(RRM_MAP_SERVICE,e,s);}return rc;
}
extern "C" rcl_ret_t rcl_client_fini(rcl_client_t *c,rcl_node_t *n){auto *e=find(clients,c);auto rc=real_rcl_client_fini(c,n);if(rc==RCL_RET_OK&&e)e->handle=0;return rc;}
extern "C" rcl_ret_t rcl_service_fini(rcl_service_t *s,rcl_node_t *n){auto *e=find(servers,s);auto rc=real_rcl_service_fini(s,n);if(rc==RCL_RET_OK&&e)e->handle=0;return rc;}
extern "C" rcl_ret_t rcl_send_request(const rcl_client_t *c,const void *r,int64_t *seq){auto *e=find(clients,c);event(RRM_SEND_BEGIN,e,c);auto rc=real_rcl_send_request(c,r,seq);event(RRM_SEND_END,e,c,rc==RCL_RET_OK?*seq:0,nullptr,rc);return rc;}
extern "C" rcl_ret_t rcl_take_request_with_info(const rcl_service_t *s,rmw_service_info_t *info,void *r){
 auto depth=take_depth++;auto rc=real_rcl_take_request_with_info(s,info,r);--take_depth;auto *e=find(servers,s);if(!depth&&rc==RCL_RET_OK&&e){context={reinterpret_cast<uintptr_t>(s),0,info->request_id,e->service};event(RRM_SERVER_TAKE,e,s,0,&info->request_id,rc);}return rc;
}
extern "C" rcl_ret_t rcl_take_response_with_info(const rcl_client_t *c,rmw_service_info_t *info,void *r){
 auto depth=take_depth++;auto rc=real_rcl_take_response_with_info(c,info,r);--take_depth;auto *e=find(clients,c);if(!depth&&rc==RCL_RET_OK&&e)event(RRM_CLIENT_TAKE,e,c,info->request_id.sequence_number,nullptr,rc);return rc;
}
extern "C" rcl_ret_t rcl_take_request(const rcl_service_t *s,rmw_request_id_t *id,void *r){auto depth=take_depth++;auto rc=real_rcl_take_request(s,id,r);--take_depth;auto *e=find(servers,s);if(!depth&&rc==RCL_RET_OK&&e){context={reinterpret_cast<uintptr_t>(s),0,*id,e->service};event(RRM_SERVER_TAKE,e,s,0,id,rc);}return rc;}
extern "C" rcl_ret_t rcl_take_response(const rcl_client_t *c,rmw_request_id_t *id,void *r){auto depth=take_depth++;auto rc=real_rcl_take_response(c,id,r);--take_depth;auto *e=find(clients,c);if(!depth&&rc==RCL_RET_OK&&e)event(RRM_CLIENT_TAKE,e,c,id->sequence_number,nullptr,rc);return rc;}
extern "C" rcl_ret_t rcl_send_response(const rcl_service_t *s,rmw_request_id_t *id,void *r){auto *e=find(servers,s);event(RRM_RESPONSE_BEGIN,e,s,0,id);auto rc=real_rcl_send_response(s,id,r);event(RRM_RESPONSE_END,e,s,0,id,rc);return rc;}
extern "C" void ros_trace_rclcpp_service_callback_added(const void *s,const void *cb){auto *e=find(servers,s);if(e){e->callback=reinterpret_cast<uintptr_t>(cb);event(RRM_MAP_CALLBACK,e,s,0,nullptr,0,reinterpret_cast<uintptr_t>(cb));}real_added(s,cb);}
extern "C" void ros_trace_callback_start(const void *cb,bool intra){
 auto *e=find(servers,reinterpret_cast<void*>(context.handle));if(e && e->callback.load()==reinterpret_cast<uintptr_t>(cb)){context.callback=reinterpret_cast<uintptr_t>(cb);event(RRM_CALLBACK_BEGIN,e,reinterpret_cast<void*>(context.handle),0,&context.id);}real_start(cb,intra);
}
extern "C" void ros_trace_callback_end(const void *cb){auto *e=find(servers,reinterpret_cast<void*>(context.handle));if(e&&context.callback==reinterpret_cast<uintptr_t>(cb)){event(RRM_CALLBACK_END,e,reinterpret_cast<void*>(context.handle),0,&context.id);context={};}real_end(cb);}
