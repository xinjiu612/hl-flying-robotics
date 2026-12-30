#include "layouts.hpp"
#include <algorithm>
#include <numeric>
#include <random>

namespace sim {
namespace {
// Match the reference RandomState uint32 stream, including rejection and
// Fisher-Yates draw order. std::shuffle is implementation-dependent.
struct Draw {
  std::mt19937 engine;
  int operator()(int n) {
    constexpr uint64_t range = uint64_t(1) << 32;
    uint32_t x;
    do { x = engine(); } while (x >= range - range % n);
    return x % n;
  }
  template<class T> void shuffle(std::vector<T>& a) {
    for (int i = int(a.size()) - 1; i > 0; --i)
      std::swap(a[i], a[(*this)(i + 1)]);
  }
  std::vector<int> sample(int n, int k) {
    std::vector<int> a(n);
    std::iota(a.begin(), a.end(), 0);
    shuffle(a);
    a.resize(k);
    return a;
  }
};

using Edge = std::pair<int,int>;
std::vector<Edge> graph(Draw& r, int n, int loops, int leaves) {
  for (;;) {
    std::vector<int> stack{r(n*n)}, seen(n*n), degree(n*n);
    seen[stack[0]] = 1;
    std::vector<Edge> tree, extra;
    while (!stack.empty()) {
      int i = stack.back();
      std::vector<int> choices;
      for (int j : {i+1, i-1, i+n, i-n})
        if (0 <= j && j < n*n && !seen[j] && (std::abs(i-j) == n || i/n == j/n))
          choices.push_back(j);
      if (choices.empty()) {
        stack.pop_back();
        continue;
      }
      int j = choices[r(choices.size())];
      seen[j] = 1;
      stack.push_back(j);
      tree.emplace_back(std::min(i,j), std::max(i,j));
    }
    for (int i = 0; i < n*n; ++i)
      for (int j : {i+1, i+n})
        if (j < n*n && (j == i+n || j%n) &&
            std::find(tree.begin(), tree.end(), Edge{i,j}) == tree.end())
          extra.emplace_back(i,j);
    r.shuffle(extra);
    tree.insert(tree.end(), extra.begin(), extra.begin()+loops);
    for (auto [a,b] : tree) { ++degree[a]; ++degree[b]; }
    if (std::count(degree.begin(), degree.end(), 1) >= leaves) {
      r.shuffle(tree);
      return tree;
    }
  }
}
} // namespace

Json generate(const std::string& family, uint32_t seed, int rotation, int retry) {
  static const std::map<std::string,std::array<int,4>> sizes{
    {"rooms",{200,200,40,180}}, {"office",{300,240,40,270}},
    {"pillar_hall",{400,400,60,360}}, {"maze3d",{300,300,60,420}},
    {"cave",{400,400,60,480}}};
  if (!sizes.count(family) || rotation < 0 || rotation > 3)
    throw std::invalid_argument("Unknown map_type or rotation_quarters outside 0..3");
  auto [X,Y,Z,horizon] = sizes.at(family);
  Draw r{std::mt19937(seed + 0x9e3779b9u * retry)};
  Json::Arr geometry, witnesses;
  std::vector<I> points;
  I start;
  auto primitive = [&](int kind, I a, I b, int value) {
    geometry.emplace_back(Json::Arr{kind, V(a.cast<double>()), V(b.cast<double>()), value});
  };
  auto box = [&](int x,int y,int z,int l,int w,int h,int value=1) {
    primitive(0, {x,y,z}, {x+l,y+w,z+h}, value);
  };
  if (family == "rooms" || family == "maze3d") {
    bool maze = family == "maze3d";
    int n = maze ? 10 : 4, pitch = X/n;
    for (int i=1; i<n; ++i) {
      box(i*pitch-1,0,0,2,Y,Z);
      box(0,i*pitch-1,0,X,2,Z);
    }
    int k = 0;
    for (auto [i,j] : graph(r,n,maze?4:2,maze?8:3)) {
      int x=i%n*pitch, y=i/n*pitch, offset=maze?15:15+20*r(2);
      int sill=maze?18*(k%3):0, w=maze?14:12, h=maze?21:24;
      if (j==i+1) box(x+pitch-1,y+offset-w/2,sill,2,w,h,0);
      else box(x+offset-w/2,y+pitch-1,sill,w,2,h,0);
      ++k;
    }
    for (int i=0; i<n*n; ++i) {
      int x=i%n*pitch, y=i/n*pitch;
      points.emplace_back(x+pitch/2,y+pitch/2,12);
      if (!maze && (i+i/n)%2==0) box(x+17,y+6,0,16,4,20);
    }
    start=points[r(points.size())];
  } else if (family == "office") {
    for (int y : {104,134}) box(0,y,0,X,2,Z);
    for (int side : {0,1}) {
      int y=135*side;
      for (int j=1; j<6; ++j) box(j*50-1,y,0,2,105,Z);
      for (int j=0; j<6; ++j) {
        int x=j*50, entrance=10+29*r(2);
        box(x+entrance-5,104+30*side,0,11,2,22,0);
        auto furniture = [&](int a,int b,int l,int w,int h) {
          box(x+a,y+(side?b:105-b-w),0,l,w,h);
        };
        furniture(entrance==10?3:18,22,29,2,20);
        furniture(entrance==10?30:18,24,2,15,20);
        furniture(5,57,15,8,8);
        furniture(29,82,15,8,8);
        points.emplace_back(x+24,y+52,12);
      }
    }
    for (int k : r.sample(10,3)) box((k%5+1)*50-1,k/5*135+40,0,2,11,22,0);
    start={25+r(6)*50,120,12};
  } else if (family == "pillar_hall") {
    int k=0;
    for (int i : r.sample(64,48)) {
      int x=i%8*50+19+r(13), y=i/8*50+19+r(13);
      int h=k%2==0?Z:20+r(21);
      primitive(1,{x,y,0},{x,y,h},4+r(6));
      ++k;
    }
    for (int i=0; i<4; ++i)
      box(60+200*(i%2),100+200*(i/2),i%2?15:0,80,3,i%2?45:40);
    for (int x : {50,150,250,350}) for (int y : {50,150,250,350})
      points.emplace_back(x,y,12);
    start=points[r(points.size())];
  } else {
    for (int i=0; i<25; ++i) {
      I p{60+i%5*70+r(15)-7,60+i/5*70+r(15)-7,16+r(3)*14};
      points.push_back(p);
      primitive(2,p,p,18+r(7));
    }
    for (auto [i,j] : graph(r,5,3,4)) {
      I mid=(points[i]+points[j])/2;
      mid[j==i+1] += r(23)-11;
      int radius=10+r(4);
      primitive(2,points[i],mid,radius);
      primitive(2,mid,points[j],radius);
    }
    start=points[r(points.size())];
  }
  auto world = [&](I p) -> V {
    int a=X, b=Y;
    for (int i=0; i<rotation; ++i) {
      p=I(b-1-p.y(),p.x(),p.z());
      std::swap(a,b);
    }
    return {(2*p.x()+1-a)/20., (2*p.y()+1-b)/20., (2*p.z()+1)/20.};
  };
  for (auto p : points) witnesses.emplace_back(world(p));
  V size(X/10., Y/10., Z/10.);
  if (rotation%2) std::swap(size.x(),size.y());
  // The rotated suite draws a quarter-turn before drawing the initial yaw.
  if (rotation) (void)r(3);
  return Json::Obj{{"map_type",family},{"map_size",size},{"seed",double(seed)},
                   {"rotation_quarters",rotation},{"start",world(start)},
                   {"start_yaw",std::remainder((r(4)+rotation)*M_PI/2,2*M_PI)},
                   {"max_time_s",horizon},{"geometry",geometry},{"witnesses",witnesses}};
}
} // namespace sim
