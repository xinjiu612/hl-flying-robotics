#include "tape.hpp"
#ifdef __APPLE__
#include <CommonCrypto/CommonDigest.h>
#define SHA256 CC_SHA256
#else
#include <openssl/sha.h>
#endif
namespace target_tracking {
static_assert(sizeof(V)==24 && __BYTE_ORDER__==__ORDER_LITTLE_ENDIAN__);
std::string sha(const Tape& t){
 unsigned char digest[32];
 SHA256(reinterpret_cast<const unsigned char*>(t.data()),t.size()*24,digest);
 std::ostringstream s;
 for(auto c:digest) s<<std::hex<<std::setfill('0')<<std::setw(2)<<int(c);
 return s.str();
}
Tape loadTape(const Json&s,Path dir){
 Tape t;
 if(s.has("target_samples")){
  for(auto& v:s["target_samples"].arr()){Json::require(v.arr().size()==3); t.push_back(v.vec());}
 }else{
  Path p=s["target_file"].str();
  Json::require(p.is_relative()&&p.string().find("..")==std::string::npos);
  std::ifstream f(dir/p,std::ios::binary);
  t.resize(10001);
  Json::require(f.read(reinterpret_cast<char*>(t.data()),240024)&&f.peek()==EOF);
 }
 Json::require(t.size()==10001&&sha(t)==s["target_tape_hash"].str());
 for(auto& v:t) Json::require(v.allFinite());
 Json::require((t[0]-rotate(s["goal"].vec(),s["rotation_quarters"].num())).norm()<1e-8);
 return t;
}
V interpolate(const Tape&t,double seconds){
 const double i=std::clamp(seconds*500.,0.,double(t.size()-1));
 const size_t k=std::min(size_t(i),t.size()-2);
 return t[k]+(i-k)*(t[k+1]-t[k]);
}
V rotate(V v,int r){while(r<0)r+=4;while(r-->0)v=V(-v.y(),v.x(),v.z());return v;}
void rotateGrid(World&w,int r){
 if(!r)return;
 Json::require(std::abs(r)==1);
 auto& g=w.layers[0];Json::require(g.x==g.y);
 sim::Layer out(g.x,g.y,g.z);
 for(int k=0;k<g.z;++k)for(int j=0;j<g.y;++j)for(int i=0;i<g.x;++i)
 if(g.bits[g.index(i,j,k)]) out.bits[r==1?g.index(g.x-1-j,i,k):g.index(j,g.x-1-i,k)]=1;
 g=std::move(out);w.build();
}
World makeWorld(const Json&s){
 World w(s,TREE_FILE);
 Json::require(w.fingerprint==s["base_voxel_hash"].str());
 rotateGrid(w,s["rotation_quarters"].num());
 Json::require(w.fingerprint==s["voxel_hash"].str());return w;
}
}
