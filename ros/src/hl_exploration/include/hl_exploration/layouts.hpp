#pragma once
#include "reachability.hpp"
namespace sim {
World layout(const Json&);
void validate(const Json&, const World&, const Reachable&);
Json generate(const std::string& family, uint32_t seed, int rotation, int retry);
}
