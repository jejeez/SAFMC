#include "exploration/frontier.h"

namespace exploration {

Mask frontierCells(const Grid& grid, const Mask& occupied, const Mask& seen,
                   const Mask& explored) {
  Mask out(grid.size(), 0);
  for (int iy = 0; iy < grid.height; ++iy) {
    for (int ix = 0; ix < grid.width; ++ix) {
      const int i = grid.index(ix, iy);
      if (!seen[i] || explored[i] || occupied[i]) continue;
      out[i] = (iy > 0 && explored[i - grid.width]) ||
               (iy + 1 < grid.height && explored[i + grid.width]) ||
               (ix > 0 && explored[i - 1]) || (ix + 1 < grid.width && explored[i + 1]);
    }
  }
  return out;
}

std::vector<int> candidateCells(const Grid& grid, const Mask& allowed, const Mask& zone,
                                int spacing, int max_candidates) {
  std::vector<int> cells, all;
  for (int iy = 0; iy < grid.height; ++iy) {
    for (int ix = 0; ix < grid.width; ++ix) {
      const int i = grid.index(ix, iy);
      if (!allowed[i] || !zone[i]) continue;
      all.push_back(i);
      if (ix % spacing == 0 && iy % spacing == 0) cells.push_back(i);
    }
  }
  if (cells.empty()) cells = all;
  if (static_cast<int>(cells.size()) > max_candidates) {
    const size_t every = (cells.size() + max_candidates - 1) / max_candidates;
    std::vector<int> thinned;
    for (size_t k = 0; k < cells.size(); k += every) thinned.push_back(cells[k]);
    return thinned;
  }
  return cells;
}

}  // namespace exploration
