#include "trace_sink.hpp"
#include <thread>
#include <cassert>
#include <iostream>
#include <fstream>
int main(){
  const char* dir="/tmp/go2_trace_thread_restart_check";
  setenv("GO2_MPPI_TRACE_DIR",dir,1);
  bool failed=false;
  auto record=[&](uint64_t stamp){try{go2_trace::sink.begin(stamp);go2_trace::sink.values("test",{1,2,3});go2_trace::sink.finish();}catch(...){failed=true;}};
  std::thread first(record,100000000ULL);first.join();
  std::thread second(record,200000000ULL);second.join();
  assert(!failed);
  // Independent expected number of records: one per completed observation,
  // even when the action server restarts its worker thread.
  std::size_t count=0;for(const auto& entry:std::filesystem::directory_iterator(dir))if(entry.is_regular_file())++count;
  assert(count==2);
  assert(std::filesystem::exists(std::filesystem::path(dir)/"cycle_1.bin.gz"));
  assert(std::filesystem::exists(std::filesystem::path(dir)/"cycle_2.bin.gz"));
  for(uint64_t i:{1ULL,2ULL}){
    auto path=std::filesystem::path(dir)/("cycle_"+std::to_string(i)+".bin.gz");
    auto file=gzopen(path.c_str(),"rb");assert(file);assert(gzseek(file,32,SEEK_SET)==32);
    uint64_t stamp=0;assert(gzread(file,&stamp,8)==8);gzclose(file);assert(stamp==i*100000000ULL);
  }
  const auto existing=std::filesystem::path(dir)/"cycle_3.bin.gz";
  {std::ofstream out(existing);out<<"protected";}
  std::thread third(record,300000000ULL);third.join();assert(failed);
  std::ifstream in(existing);std::string payload;in>>payload;assert(payload=="protected");
  std::cout<<"TWO_THREADS_DISTINCT_PAYLOADS_EXCLUSIVE_EXISTING_FILE_PASS\n";
}
