#pragma once
#include "world/world.hpp"
#include <filesystem>
namespace target_tracking {
using sim::V;
using sim::World;
using Path=std::filesystem::path;
using Tape=std::vector<V>;
std::string sha(const Tape&);
Tape loadTape(const Json&, Path);
V interpolate(const Tape&, double);
V rotate(V,int);
void rotateGrid(World&, int);
World makeWorld(const Json&);
inline Json readJson(Path p){std::ifstream f(p);return Json::parse(f);}
}
