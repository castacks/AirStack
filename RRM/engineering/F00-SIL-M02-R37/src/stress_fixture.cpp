// Offline-only hot-path/failure fixture. No ROS init.
#include "matched.h"
#include <atomic>
#include <thread>
#include <vector>
#include <chrono>
#include <iostream>
#include <cstring>
#include <cstdlib>
#include <dlfcn.h>
#include <unistd.h>
#include <time.h>
#include <sys/syscall.h>
static std::atomic<int> clock_mode{0},calls{0};
static std::atomic<long> main_tid{0};
extern "C" int clock_gettime(clockid_t clock,timespec *t) noexcept {
 using F=int(*)(clockid_t,timespec*);static auto real=reinterpret_cast<F>(dlsym(RTLD_NEXT,"clock_gettime"));int rc=real(clock,t);
 if(clock==CLOCK_MONOTONIC && syscall(SYS_gettid)==main_tid){if(clock_mode==2 && ++calls==2)_exit(23);if(clock_mode==1){t->tv_nsec+=100000000;if(t->tv_nsec>=1000000000){++t->tv_sec;t->tv_nsec-=1000000000;}}}return rc;
}
int main(int argc,char**argv){
 main_tid=syscall(SYS_gettid);std::string mode=argc>1?argv[1]:"healthy";auto begin=std::chrono::steady_clock::now();
 if(mode=="clock_regression"){rrm_guard_event(1,12,0,1,3,1,1,0);clock_mode=1;rrm_guard_event(1,12,0,1,3,1,1,0);clock_mode=0;rrm_guard_event(1,12,0,1,3,1,1,0);}
 else if(mode=="abrupt_acquisition"){clock_mode=2;rrm_guard_event(1,12,0,1,3,1,1,0);return 99;}
 else if(mode=="abrupt_exit"){rrm_guard_event(1,12,0,1,3,1,1,0);std::this_thread::sleep_for(std::chrono::milliseconds(30));_exit(25);}
 else if(mode=="concurrent" || mode=="concurrent_small"){std::atomic<int> work{0};std::vector<std::thread> threads;for(int i=0;i<8;++i)threads.emplace_back([&]{for(int j=0;j<(mode=="concurrent"?1000:50);++j){rrm_guard_event(j,12,0,1,3,1,1,0);++work;}});for(auto &t:threads)t.join();if(work!=(mode=="concurrent"?8000:400))return 96;}
 else {for(int i=0;i<(mode=="overflow"?2000:100);++i)rrm_guard_event(i,12,0,1,3,1,1,0);}
 std::cout<<"{\"mode\":\""<<mode<<"\",\"hot_path_us\":"<<std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now()-begin).count()<<"}\n";
 std::this_thread::sleep_for(std::chrono::milliseconds(50));return 0;
}
