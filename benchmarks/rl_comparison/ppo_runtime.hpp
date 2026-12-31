#pragma once
// Use the path to an exported .bin file as the sim_runner --policy value.
// Weights are input-major for contiguous innermost loops.
#include <fstream>
#include <cstdint>
namespace racing {
namespace ppo {
struct Layer {
  int32_t in, out;
  std::vector<float> w,b;
};
struct Model {
  bool norm;
  std::array<float,20> mean,inv;
  std::vector<Layer> layers;
  explicit Model(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    f.exceptions(std::ios::badbit | std::ios::failbit);
    auto read=[&](auto *a,int n){f.read(reinterpret_cast<char*>(a),n*sizeof(*a));};
    int32_t tag,count;
    read(&tag,1); read(&count,1);
    norm=tag==0x314f5050;
    if((!norm && tag!=0x324f5050) || !(count==3||count==4))throw std::runtime_error("PPO file");
    read(mean.data(),20);read(inv.data(),20);
    int width=20;
    for(int i=0;i<count;++i){
      Layer m;
      read(&m.in,1);read(&m.out,1);
      if(m.in!=width || m.out<=0 || m.out>256)throw std::runtime_error("PPO shape");
      width=m.out;
      m.w.resize(m.in*m.out);m.b.resize(m.out);
      read(m.w.data(),m.w.size());read(m.b.data(),m.out);
      layers.push_back(std::move(m));
    }
    if(width!=4)throw std::runtime_error("PPO output");
  }
  Action infer(const Observation&o)const {
    alignas(64) float x[256],y[256];
    for(int j=0;j<20;j++)x[j]=norm?std::clamp((o[j]-mean[j])*inv[j],-10.f,10.f):o[j];
    for(auto &m:layers){
      std::copy(m.b.begin(),m.b.end(),y);
      for(int j=0;j<m.in;j++){
        const float *w=m.w.data()+j*m.out;
        for(int k=0;k<m.out;k++) y[k]+=x[j]*w[k];
      }
      if(m.out==4) for(int k=0;k<4;k++)x[k]=std::clamp(y[k],-1.f,1.f);
      else for(int k=0;k<m.out;k++)x[k]=std::tanh(y[k]);
    }
    return {x[0],x[1],x[2],x[3]};
  }
};
}
inline Actor makeActor(const std::string& path){
  static std::string cached;
  static std::shared_ptr<ppo::Model> model;
  if(!model||path!=cached){model=std::make_shared<ppo::Model>(path);cached=path;}
  return [ptr=model](const Observation&o){return ptr->infer(o);};
}
}
