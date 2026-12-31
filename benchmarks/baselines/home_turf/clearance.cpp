#include <bits/stdc++.h>
#include <Eigen/Core>
using namespace std;using V=Eigen::Vector3d;
struct Node{V lo,hi;};
vector<V> p;
vector<Node> tree;
vector<pair<double,double>> contact;
double best=1e100;
void build(int u,int a,int b){
 Node&n=tree[u];
 n.lo=n.hi=p[a];
 for(int i=a+1;i<=b;i++)n.lo=n.lo.cwiseMin(p[i]),n.hi=n.hi.cwiseMax(p[i]);
 if(b-a>8){int m=(a+b)/2;build(2*u,a,m);build(2*u+1,m,b);}
}
void query(int u,int a,int b,V pt){
 auto &n=tree[u];
 if((n.lo-pt).cwiseMax(pt-n.hi).cwiseMax(0.).squaredNorm()>max(.04,best)+1e-13)return;
 if(b-a>8){int m=(a+b)/2;query(2*u,a,m,pt);query(2*u+1,m,b,pt);return;}
 for(int i=a;i<b;i++){
  V w=pt-p[i],v=p[i+1]-p[i];double l=v.squaredNorm(),t=l?w.dot(v)/l:0;
  double dd=(w-v*clamp(t,0.,1.)).squaredNorm();
  best=min(best,dd);
  if(dd<.04){
   double h=l?sqrt(max(0.,.04-(w-t*v).squaredNorm())/l):1;
   contact.emplace_back(i+max(0.,t-h),i+min(1.,t+h));
  }
 }
}
int main(int argc,char**argv){
 ifstream traj(argv[1],ios::binary);V a;
 while(traj.read((char*)a.data(),24))p.push_back(a);
 if(p.size()<2)return 1;
 tree.resize(4*p.size());build(1,0,p.size()-1);
 ifstream src(argv[2],ios::binary);float f[3];
 while(src.read((char*)f,12))query(1,0,p.size()-1,V(f[0],f[1],f[2]));
 sort(contact.begin(),contact.end());double last=-1;int events=0;
 for(auto interval:contact){
  if(interval.first>last)events++;
  last=max(last,interval.second);
 }
 cout<<setprecision(16)<<sqrt(best)<<" "<<events<<endl;
}
