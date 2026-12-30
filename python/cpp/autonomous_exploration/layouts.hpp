#pragma once
#include "reachability.hpp"
namespace sim {
World layout(const Json&);
Json validate(const Json&);
void selfTest();
}
