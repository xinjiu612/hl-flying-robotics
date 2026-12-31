#include "race.hpp"
#include <cstring>
#include <random>
#include <omp.h>
using namespace racing;
struct alignas(64) Lane {
    State s;
    int k=0, passed=0, reason=0;
    const Course *c;
    int offset=0, fixed=-1;
    std::mt19937 gen;
    float uniform=0;
    int n_uniform=0, n_reset=0;
    void reset(const std::vector<Course>&courses) {
        if(fixed<0)c=&courses[std::uniform_int_distribution<int>(0,int(courses.size())-1)(gen)];
        s=c->start;k=passed=reason=offset=0;
        ++n_reset;
        auto u=[&](float a,float b){return std::uniform_real_distribution<float>(a,b)(gen);};
        if(uniform<=0 || u(0,1)>=uniform)return;
        ++n_uniform;
        for(int j=0;j<2;++j)s.x[j]=u(c->lo[j],c->hi[j]);
        s.x.z()=u(-5,0);
        float best=1e30f;bool eligible=false;
        for(size_t i=0;i<c->gates.size();++i){
            auto &g=c->gates[i]; V d=s.x-g.x;
            bool front=g.local(d).x()<0;
            float dist=d.head<2>().squaredNorm();
            if((front&&!eligible)||(front==eligible&&dist<best)){
                best=dist;eligible=front;offset=i;
            }
        }
        for(int j=0;j<3;++j)s.v[j]=u(-.5f,.5f);
        float roll=u(-pi/9,pi/9),pitch=u(-pi/9,pi/9),yaw=u(-pi,pi);
        s.q=Eigen::AngleAxisf(yaw,V::UnitZ())*Eigen::AngleAxisf(pitch,V::UnitY())*Eigen::AngleAxisf(roll,V::UnitX());
        for(int j=0;j<3;++j)s.rates[j]=u(-.1f,.1f);
        for(auto &w:s.motors)w=u(-1,1);
    }
};
struct Batch {
    std::vector<Course> courses;
    std::vector<Lane> lanes;
    int n, dense, threads;
    Batch(const char *file,int size,int single,int reward,int nt): n(size),dense(reward),threads(nt){
        std::ifstream f(file);auto js=Json::parse(f);
        for(const auto &j: js["scenarios"].arr())courses.push_back(load(j));
        lanes.resize(n);
        for(int j=0;j<n;j++){
            lanes[j].c=&courses.at(single<0?j%courses.size():size_t(single));
            lanes[j].fixed=single<0?j%courses.size():single;
            lanes[j].reset(courses);
        }
    }
};
extern "C" Batch *create(const char *file,int size,int single,int dense,int nt,Observation *obs){
    auto b=new Batch(file,size,single,dense,nt);
    for(int j=0;j<size;j++){auto &l=b->lanes[j];obs[j]=observe(l.s,*l.c,0);}
    return b;
}
extern "C" void train_reset(Batch*b,Observation*obs,int single,float uniform,int seed){
    for(int j=0;j<b->n;++j){
        auto &l=b->lanes[j];l.gen.seed(seed+1009*j);
        l.fixed=single;l.uniform=uniform;l.n_reset=l.n_uniform=0;
        l.reset(b->courses);obs[j]=observe(l.s,*l.c,l.offset);
    }
}
extern "C" void reset_counts(Batch*b,int*counts){
    counts[0]=counts[1]=0;
    for(auto &l:b->lanes){counts[0]+=l.n_reset;counts[1]+=l.n_uniform;}
}
extern "C" void destroy(Batch*b){delete b;}
extern "C" void step(Batch*b,const Action*act,Observation*o,float*rew,int*reason,int*passed,float*state,int autoreset,int active){
    #pragma omp parallel for num_threads(b->threads) schedule(static) if(b->threads>1)
    for(int j=0;j<active;j++){
        auto &l=b->lanes[j];const auto &c=*l.c;
        if(l.reason)continue;
        auto &s=l.s;auto i=(l.offset+l.passed)%c.gates.size();
        ++l.k;
        if(!std::all_of(act[j].begin(),act[j].end(),[](float x){return std::isfinite(x)&&std::abs(x)<=1;})){
            l.reason=6;rew[j]=-10;
        }else{
            State next=advance(s,act[j],c.params);
            auto v=judge(c,i,s,next);
            l.passed+=v.pass;
            bool finish=l.passed==int(c.gates.size())*c.laps;
            l.reason=v.failure?(!strcmp(v.failure,"gate")?1:!strcmp(v.failure,"ground")?2:3):finish?4:l.k>=c.steps?5:0;
            // Upstream replacements are ordered: ordinary progress, pass override, crash override.
            if(b->dense)rew[j]=v.failure?-10.f:v.pass?1.f-v.error/.325f:
                std::min(.99f,(s.x-c.gates[i].x).norm()-v.error)-.001f*next.rates.norm();
            else rew[j]=v.failure?-10.f:float(v.pass)+(finish?10.f:0.f);
            if(!v.failure && l.k<c.steps)s=next;
        }
        if(state){
            float a[]={s.x.x(),s.x.y(),s.x.z(),s.v.x(),s.v.y(),s.v.z(),s.q.w(),s.q.x(),s.q.y(),s.q.z(),s.rates.x(),s.rates.y(),s.rates.z(),s.motors[0],s.motors[1],s.motors[2],s.motors[3]};
            memcpy(state+17*j,a,sizeof(a));
        }
        reason[j]=l.reason;passed[j]=l.passed;
        if(autoreset&&l.reason)l.reset(b->courses);
        o[j]=observe(l.s,*l.c,(l.offset+l.passed)%l.c->gates.size());
    }
}
extern "C" void gae(int steps,int n,float gamma,float lambda,float *rewards,int *reason,float *values,float *adv){
    for(int t=steps-1;t>=0;t--)for(int j=0;j<n;j++){
        int i=t*n+j;
        float boot=values[i+n]+(t+1==steps?0.f:lambda*adv[i+n]);
        adv[i]=(rewards[i]-values[i])+(reason[i]?0.f:gamma*boot);
    }
}
