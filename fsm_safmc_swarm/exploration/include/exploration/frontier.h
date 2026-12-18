// Frontiers and the candidate spots to view them from. As scripts/core/frontier.py.
#pragma once

#include <vector>

#include "map_env/grid.h"

namespace exploration {

using map_env::Grid;
using map_env::Mask;

// Unexplored, LiDAR-checked, free cells that touch an explored cell (4-neighbours).
Mask frontierCells(const Grid& grid, const Mask& occupied, const Mask& seen, const Mask& explored);

// Allowed cells inside `zone`, on a lattice `spacing` cells apart, at most about max_candidates.
// If the lattice misses every allowed cell (a narrow pocket), all of them are used.
std::vector<int> candidateCells(const Grid& grid, const Mask& allowed, const Mask& zone,
                                int spacing, int max_candidates);

}  // namespace exploration
