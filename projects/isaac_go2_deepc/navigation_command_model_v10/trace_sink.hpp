#pragma once
// Observation-only copies. No controller tensor, RNG, cost, or parameter is changed.
#include <chrono>
#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <filesystem>
#include <stdexcept>
#include <string>
#include <vector>
#include <zlib.h>
#include <fcntl.h>
#include <unistd.h>

namespace go2_trace {
inline std::atomic<uint64_t> next_record_id{0};
inline uint64_t monotonic_ns(){return std::chrono::duration_cast<std::chrono::nanoseconds>(
  std::chrono::steady_clock::now().time_since_epoch()).count();}
struct Array {std::string name;uint32_t rows,cols;std::vector<float> data;};
class Sink {
public:
  bool active=false;uint64_t id=0,start=0,stamp=0;std::vector<Array> arrays;
  void begin(uint64_t pose_stamp){
    active=std::getenv("GO2_MPPI_TRACE_DIR")!=nullptr;arrays.clear();stamp=pose_stamp;
    if(active){id=next_record_id.fetch_add(1,std::memory_order_relaxed)+1;start=monotonic_ns();}
  }
  template<class E>void one(const std::string& name,const E& x){
    if(!active)return;Array a{name,1,static_cast<uint32_t>(x.shape(0)),{}};
    for(std::size_t j=0;j<x.shape(0);++j)a.data.push_back(x(j));arrays.push_back(std::move(a));
  }
  template<class E>void two(const std::string& name,const E& x){
    if(!active)return;Array a{name,static_cast<uint32_t>(x.shape(0)),static_cast<uint32_t>(x.shape(1)),{}};
    a.data.reserve(a.rows*a.cols);
    for(std::size_t i=0;i<x.shape(0);++i)for(std::size_t j=0;j<x.shape(1);++j)a.data.push_back(x(i,j));
    arrays.push_back(std::move(a));
  }
  void values(const std::string& name,std::initializer_list<float> values){
    if(active)arrays.push_back({name,1,static_cast<uint32_t>(values.size()),values});
  }
  template<class S>void sequence(const std::string& name,const S& s){
    one(name+"_vx",s.vx);one(name+"_vy",s.vy);one(name+"_wz",s.wz);
  }
  template<class H>void history(const std::string& name,const H& h){
    if(!active)return;Array a{name,4,3,{}};
    for(const auto& c:h){a.data.push_back(c.vx);a.data.push_back(c.vy);a.data.push_back(c.wz);}arrays.push_back(std::move(a));
  }
  void finish(bool failed=false){
    if(!active)return;const auto end=monotonic_ns();
    std::filesystem::path dir(std::getenv("GO2_MPPI_TRACE_DIR"));std::filesystem::create_directories(dir);
    auto path=dir/("cycle_"+std::to_string(id)+".bin.gz");
    const int fd=::open(path.c_str(),O_WRONLY|O_CREAT|O_EXCL,0644);
    if(fd<0)throw std::runtime_error("Cannot exclusively create trace output: "+path.string());
    auto file=gzdopen(fd,"wb1");
    if(!file){::close(fd);throw std::runtime_error("Cannot open compressed trace output");}
    auto write=[&](const void* data,unsigned length){if(gzwrite(file,data,length)!=static_cast<int>(length))throw std::runtime_error("Trace write failed");};
    const char magic[8]={'G','O','2','M','P','P','I','1'};write(magic,8);
    for(uint64_t v:{id,start,end,stamp})write(&v,8);
    uint32_t n=arrays.size();write(&n,4);uint32_t flag=failed;write(&flag,4);
    for(const auto& a:arrays){uint32_t len=a.name.size();write(&len,4);write(a.name.data(),len);
      write(&a.rows,4);write(&a.cols,4);write(a.data.data(),a.data.size()*sizeof(float));}
    if(gzclose(file)!=Z_OK)throw std::runtime_error("Trace close failed");active=false;
  }
};
inline thread_local Sink sink;
}
