#include "sparse_mapper/grid.hpp"

#include <cassert>
#include <stdexcept>
#include <vector>

using sparse_mapper::Config;
using sparse_mapper::Grid;

int main() {
  Config c;
  c.width = 10;
  c.height = 10;
  c.resolution = 1.0;
  c.range_meters = 20;
  c.max_z = 0.1;
  c.preserve_meters = 4;
  Grid legacy(c);
  legacy.set_robot(0, 0);
  assert(legacy.update({0, 0, 0, 0, 0, 0}, {255, 0}));
  const size_t center = 5 * 10 + 5;
  assert(legacy.cells()[center] == 0);  // Equal hit/miss cancel in legacy mode.

  c.average_per_cell = true;
  Grid averaged(c);
  averaged.set_robot(0, 0);
  assert(averaged.update({0, 0, 0, 0, 0, 0}, {255, 255}));
  assert(averaged.cells()[center] == 100);
  assert(averaged.update({0, 0, 0}, {0}));
  assert(averaged.cells()[center] == 0);

  averaged.set_robot(4, 0);
  averaged.relocate();
  assert(averaged.origin_x() == -1);
  assert(averaged.cells()[1 * 10 + 1] == -1);
  assert(!averaged.update({0, 0, 0}, {}));

  c.enable_relocation = false;
  Grid fixed(c);
  fixed.set_robot(0, 0);
  fixed.set_robot(20, 0);
  const double initial_origin = fixed.origin_x();
  assert(!fixed.update({20, 0, 0}, {255}));
  fixed.relocate();
  assert(fixed.origin_x() == initial_origin);

  bool rejected = false;
  try { c.resolution = 0; Grid invalid(c); }
  catch (const std::invalid_argument&) { rejected = true; }
  assert(rejected);
}
