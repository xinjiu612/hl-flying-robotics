#include <bits/stdc++.h>
#include <Eigen/Dense>
using namespace std;using V=Eigen::Vector3d;using I=Eigen::Vector3i;
int main(int argc,char**argv){
 string root=string(argv[1])+"/";ifstream config(root+"params");
 V lo,hi,start;double r;for(V*p:{&lo,&hi,&start})for(int k=0;k<3;k++)config>>(*p)[k];config>>r;
 I d=((hi-lo)/r).array().ceil().cast<int>();for(int k=0;k<3;k++)d[k]=ceil((hi[k]-lo[k])/r-1e-8);
 int X=d[0],P=X*d[1],N=P*d[2];vector<unsigned char> g(N);
 auto index=[&](I i){return i[0]+X*i[1]+P*i[2];};
 ifstream f(root+"xyz",ios::binary);float pt[3];
 while(f.read((char*)pt,12)){
  V p=(Eigen::Map<Eigen::Vector3f>(pt).cast<double>()-lo)/r-V::Constant(.5);
  double R=.2/r;
  I a=(p.array()-R).ceil().cast<int>().matrix().cwiseMax(I::Zero()),b=(p.array()+R).floor().cast<int>().matrix().cwiseMin(d-I::Ones());
  for(int z=a[2];z<=b[2];z++)for(int y=a[1];y<=b[1];y++)for(int x=a[0];x<=b[0];x++){
   int u=x+y*X+z*P;if(!g[u]&&(V(x,y,z)-p).squaredNorm()<R*R)g[u]=2;
  }
 }
 for(int z=0;z<d[2];z++)for(int y=0;y<d[1];y++)for(int x=0;x<d[0];x++){
  if((x+.5)*r<.2||(y+.5)*r<.2||(z+.5)*r<.2||(x+.5)*r>hi.x()-lo.x()-.2||(y+.5)*r>hi.y()-lo.y()-.2||(z+.5)*r>hi.z()-lo.z()-.2)g[x+y*X+z*P]=2;
 }
 int s=index(((start-lo)/r).array().floor().cast<int>());if(g.at(s))throw runtime_error("blocked start");
 deque<int>q{s};g[s]=1;int count=1;
 while(q.size()){
  int i=q.front();q.pop_front();
  for(int j:{i+1,i-1,i+X,i-X,i+P,i-P})if(!g[j])g[j]=1,q.push_back(j),count++;
 }
 ofstream(root+"mask",ios::binary).write((char*)g.data(),N);cout<<count<<endl;
}
