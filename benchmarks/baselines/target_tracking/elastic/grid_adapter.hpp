#pragma once
#include "interface.hpp"
namespace mapping {
struct OccGridMap {
 const GridMap* grid=nullptr;
 Vec origin;
 double resolution=.15;
 void bind(const GridMap* g){grid=g;origin=g->getOrigin();resolution=g->getResolution();}
 Idx pos2idx(Vec p) const{return grid->index(p);}
 Vec idx2pos(Idx i) const{return grid->center(i);}
 bool isOccupied(Idx i) const{return grid->isInflatedOccupied(idx2pos(i));}
};
}
