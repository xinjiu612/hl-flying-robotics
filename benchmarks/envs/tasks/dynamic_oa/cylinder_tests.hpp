#pragma once

// Independent geometric oracle: project onto the unit XY ray and subtract
// the half-chord. No angular culling or production quadratic is used here.
static double oracle(const Traffic &traffic, V p, V d, double time, double height) {
  double scale = d.head<2>().norm(), best = INFINITY;
  if (!scale) return best;
  XY axis = d.head<2>() / scale;
  for (const auto &m : traffic) {
    XY c = m.center(time) - p.head<2>();
    double lateral = axis.x()*c.y() - axis.y()*c.x();
    double r2 = m.radius*m.radius - lateral*lateral;
    if (r2 < 0) continue;
    double h = (c.dot(axis) - std::sqrt(r2)) / scale;
    double z = p.z() + h*d.z();
    if (h > 0 && z >= 0 && z <= height) best = std::min(best, h);
  }
  return best;
}

static void test() {
  obstacle_avoidance::selfTest();
  auto check = [](bool ok, const char *name) {
    if (!ok) throw std::runtime_error(std::string("Failed: ") + name);
  };
  World w({12,12,15});
  for (int y = 0; y < 120; ++y)
    for (int z = 0; z < 150; ++z)
      w.fill(90, y, z);
  w.build();
  Traffic movers{{XY(2,0), XY::UnitY(), 4, 0, 3, .4},
                 {XY(4,0), XY::UnitY(), 4, 0, 3, .4},
                 {XY(-1.2,1.3), XY::UnitX(), 3, .17, 1.5, .4}};
  Camera camera(1);
  std::vector<V> hits;
  check(beams().size() == 5220, "LiDAR ray count");
  for (double z : {.45, 12.}) {
    V p(0,0,z);
    auto central = [z](const V &x) { return x.y() == 0. && x.z() == z && x.x() > 0; };
    for (double time : {0., .73}) {
      lidar(w, movers, p, time, 5, hits);
      double expected = time == 0 ? 1.6 : 3.;
      auto front = std::find_if(hits.begin(), hits.end(), central);
      check(front != hits.end() && std::abs(front->x() - expected) < 1e-11 &&
            std::count_if(hits.begin(), hits.end(), central) == 1, "fresh central return");
      size_t n = 0;
      for (const V &d : beams()) {
        int id = -1;
        double a = ray(w,w.toGrid(p),d,5+2e-11,&id);
        double b = oracle(movers,p,d,time,w.size.z());
        if (id < 0 && b > 5) continue;
        check(n < hits.size() && (hits[n++] - (p + std::min(a,b)*d)).norm() < 1e-9,
              "panoramic first-hit parity");
      }
      check(n == hits.size(), "extra LiDAR return");
      for (double yaw : {0., .8, -1.1, 2.3}) {
        Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
        if (yaw != 0)
          R = (Eigen::AngleAxisd(yaw,V::UnitZ()) * Eigen::AngleAxisd(-.27,V::UnitY()) *
               Eigen::AngleAxisd(.31,V::UnitX())).toRotationMatrix();
        Frame img = camera.render(w,p,R), orig = img;
        depth(img, movers, p, R, time, w.size.z());
        if (!yaw) check(std::abs(img[45*160+80] - expected) < 1e-6, "central optical depth");
        for (int v = 0; v < 90; ++v)
          for (int u = 0; u < 160; ++u) {
            V d = R * V(1,(80-u)/80.,(45-v)/80.);
            int k = 160*v + u;
            double ref = std::min(double(orig[k]),oracle(movers,p,d,time,w.size.z()));
            check(std::abs(img[k] - ref) < 2e-6 && img[k] <= 20, "rotated FLU parity");
          }
      }
    }
    V q(1.35,0,z);
    check(std::string(judge(1., movers.front().swept(q,q,0,.002), .5)) == "collision_dynamic",
          "full-height contact and precedence");
    std::cout << "PASS z=" << z << " m moving occlusion, contact, 5220 beams and rotated FLU frames\n";
  }
  Cylinder cyl(XY(2,0), .4);
  check(!std::isfinite(cyl.hit({1,0,-1}, .45,15)) &&
        !std::isfinite(cyl.hit({1,0,1}, 14.55,15)) &&
        !std::isfinite(cyl.hit({0,0,1}, 2,15)), "finite vertical bounds");
  Patrol m{XY(0,-.003), XY::UnitY(), 1, 0, 3, .4};
  V q(.65,0,5);
  check((m.center(0)-q.head<2>()).norm() > .65 && (m.center(.002)-q.head<2>()).norm() > .65 &&
        std::abs(m.swept(q,q,0,.002) - .25) < 1e-12, "interior tangent");
  m = {XY(1.65,0), -XY::UnitX(), 1, .997, 3, .4};
  check(m.center(0).norm() > .65 && m.center(.002).norm() > .65 &&
        std::abs(m.swept({0,-.004,.45},{0,.004,12},0,.002) - .25) < 1e-12,
        "reversal tangent between clear endpoints");
  check(m.swept({0,1,0},{0,1,0},0,.002) > .25, "reversal miss");
  check(std::string(judge(1.,1.,.5)) == "success" &&
        std::string(judge(1.,1.,std::nextafter(.5,1.))) == "timeout" &&
        std::string(judge(.25,.25,.5)) == "collision_static", "inclusive arrival and ties");
  std::cout << "PASS swept XY and reversal, finite vertical clipping, collision precedence\n";
}
