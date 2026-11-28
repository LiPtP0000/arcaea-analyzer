#pragma once
#include "arcaea/demands/rates.hpp"
namespace arcaea::strategies {
struct Chosen {
  execution::Conventional conventional, chosen;
  json chords = json::array(), jacks = json::array();
  rates::Burst burst;
};
json serialize(const Chosen &);
} // namespace arcaea::strategies
