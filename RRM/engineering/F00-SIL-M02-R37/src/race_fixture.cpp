// Test-only preload. Never included in the deployment archive.
#include "matched.h"
#include <dlfcn.h>
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <chrono>
#include <thread>
extern "C" void rrm_client_event(uint32_t kind,const void *client,int64_t wire,int64_t code) noexcept {
 using F=void(*)(uint32_t,const void*,int64_t,int64_t) noexcept;
 static auto real=reinterpret_cast<F>(dlsym(RTLD_NEXT,"rrm_client_event"));real(kind,client,wire,code);
 using Name=const char*(*)(const void*);static auto name=reinterpret_cast<Name>(dlsym(RTLD_NEXT,"rcl_client_get_service_name"));
 static std::atomic<bool> done{false};
 if(kind==RRM_PENDING_FOUND && code==1 && name(client) && std::strstr(name(client),"/get_parameters") && std::getenv("FIXTURE_CASE") && !std::strcmp(std::getenv("FIXTURE_CASE"),"race") && !done.exchange(true))std::this_thread::sleep_for(std::chrono::milliseconds(330));
}

#include <unistd.h>
#include <cerrno>
extern "C" ssize_t pwrite(int fd,const void *buf,size_t size,off_t offset){
 using F=ssize_t(*)(int,const void*,size_t,off_t);static auto real=reinterpret_cast<F>(dlsym(RTLD_NEXT,"pwrite"));
 if(std::getenv("FIXTURE_CASE") && !std::strcmp(std::getenv("FIXTURE_CASE"),"sink_failure")){errno=EIO;return -1;}
 if(std::getenv("FIXTURE_CASE") && !std::strcmp(std::getenv("FIXTURE_CASE"),"interrupted_write") && size==160){real(fd,buf,size/2,offset);_exit(24);}
 return real(fd,buf,size,offset);
}
// Jazzy enables large-file ABI for the production DSO; exercise that symbol too.
extern "C" ssize_t pwrite64(int fd,const void *buf,size_t size,off64_t offset){
 using F=ssize_t(*)(int,const void*,size_t,off64_t);static auto real=reinterpret_cast<F>(dlsym(RTLD_NEXT,"pwrite64"));
 if(std::getenv("FIXTURE_CASE") && !std::strcmp(std::getenv("FIXTURE_CASE"),"sink_failure")){errno=EIO;return -1;}
 if(std::getenv("FIXTURE_CASE") && !std::strcmp(std::getenv("FIXTURE_CASE"),"interrupted_write") && size==160){real(fd,buf,size/2,offset);_exit(24);}
 return real(fd,buf,size,offset);
}
