#include "exploration/target_selector.h"

#include <algorithm>
#include <cmath>

#include "exploration/frontier.h"

namespace exploration {

bool betterEnough(double best, double current, double hysteresis) {
  return best - current > hysteresis * std::abs(current);
}

std::vector<int> countAround(const Grid& grid, const Mask& mask, int r) {
  const int w = grid.width + 1;
  std::vector<int> total(static_cast<size_t>(w) * (grid.height + 1), 0);
  for (int iy = 0; iy < grid.height; ++iy) {
    for (int ix = 0; ix < grid.width; ++ix) {
      total[(iy + 1) * w + ix + 1] = mask[grid.index(ix, iy)] + total[iy * w + ix + 1] +
                                     total[(iy + 1) * w + ix] - total[iy * w + ix];
    }
  }
  std::vector<int> out(grid.size());
  for (int iy = 0; iy < grid.height; ++iy) {
    const int y0 = std::max(iy - r, 0), y1 = std::min(iy + r + 1, grid.height);
    for (int ix = 0; ix < grid.width; ++ix) {
      const int x0 = std::max(ix - r, 0), x1 = std::min(ix + r + 1, grid.width);
      out[grid.index(ix, iy)] =
          total[y1 * w + x1] - total[y0 * w + x1] - total[y1 * w + x0] + total[y0 * w + x0];
    }
  }
  return out;
}

TargetSelector::TargetSelector(const Grid& grid, const map_env::Footprint& camera,
                               const Params& params)
    : grid_(grid), p_(params), templates_(grid, camera, params.yaw_bins) {}

Fields TargetSelector::fields(const Mask& occupied, const Mask& seen, double x, double y) const {
  Fields out;
  const Mask blocked = near(grid_, occupied, p_.path_clearance);
  out.traversable.resize(grid_.size());
  for (int i = 0; i < grid_.size(); ++i) out.traversable[i] = seen[i] && !blocked[i];
  const int ix = std::min(std::max(grid_.cellX(x), 0), grid_.width - 1);
  const int iy = std::min(std::max(grid_.cellY(y), 0), grid_.height - 1);
  // Let the drone leave the spot it is in even if something is now close to it.
  Mask start(grid_.size(), 0);
  start[grid_.index(ix, iy)] = 1;
  const Mask around = near(grid_, start, 0.5);
  for (int i = 0; i < grid_.size(); ++i) {
    if (around[i] && !occupied[i]) out.traversable[i] = 1;
  }
  const Mask close = near(grid_, occupied, p_.goal_clearance);
  out.paths = dijkstra(grid_, out.traversable, ix, iy, close, p_.near_obstacle_cost);
  out.goal_ok.resize(grid_.size());
  for (int i = 0; i < grid_.size(); ++i) {
    out.goal_ok[i] = out.traversable[i] && !close[i] && std::isfinite(out.paths.distance[i]);
  }
  return out;
}

Choice TargetSelector::choose(const Mask& occupied, const Mask& seen, const Mask& explored,
                              double x, double y, const Mask& blacklist, int current) const {
  Choice out;
  out.fields = fields(occupied, seen, x, y);
  const std::vector<double>& distance = out.fields.paths.distance;

  Mask unexplored(grid_.size()), allowed(grid_.size());
  for (int i = 0; i < grid_.size(); ++i) {
    unexplored[i] = seen[i] && !explored[i] && !occupied[i];
    allowed[i] = out.fields.goal_ok[i] && !blacklist[i];
  }
  const Mask occupied_p = templates_.padded(occupied);
  const Mask wanted_p = templates_.padded(unexplored);
  const int spacing = std::max(
      1, static_cast<int>(std::nearbyint(p_.candidate_spacing / grid_.resolution)));

  std::vector<int> gains(templates_.yawBins());
  auto evaluate = [&](int cell) -> std::optional<Target> {
    const int iy = cell / grid_.width, ix = cell % grid_.width;
    const auto sight = templates_.inSight(occupied_p, wanted_p, ix, iy);
    // No heading can see more than there is in sight.
    if (static_cast<int>(sight.cells.size()) < p_.min_gain) return std::nullopt;
    for (int bin = 0; bin < templates_.yawBins(); ++bin) {
      int n = 0;
      for (int k : sight.offsets) n += templates_.covers(bin, k);
      gains[bin] = n;
    }
    const int bin = static_cast<int>(std::max_element(gains.begin(), gains.end()) - gains.begin());
    if (gains[bin] < p_.min_gain) return std::nullopt;
    Target t;
    t.cell = cell;
    t.x = grid_.centerX(ix);
    t.y = grid_.centerY(iy);
    t.yaw = templates_.yaw(bin);
    t.gain = gains[bin];
    t.distance = distance[cell];
    t.score = t.gain * std::exp(-t.distance / p_.lambda);
    for (size_t j = 0; j < sight.cells.size(); ++j) {
      if (templates_.covers(bin, sight.offsets[j])) t.cells.push_back(sight.cells[j]);
    }
    return t;
  };
  auto consider = [&](int cell) {
    std::optional<Target> t = evaluate(cell);
    if (t && (!out.best || t->score > out.best->score)) out.best = std::move(t);
  };

  const Mask edge = frontierCells(grid_, occupied, seen, explored);
  if (std::find(edge.begin(), edge.end(), 1) != edge.end()) {
    const Mask zone = near(grid_, edge, p_.candidate_reach);
    std::vector<int> cells =
        candidateCells(grid_, allowed, zone, spacing, p_.max_candidates);
    // The drone's own cell: it may only need to turn.
    for (int i = 0; i < grid_.size(); ++i) {
      if (distance[i] == 0 && allowed[i]) cells.push_back(i);
    }
    std::sort(cells.begin(), cells.end());
    cells.erase(std::unique(cells.begin(), cells.end()), cells.end());
    for (int cell : cells) consider(cell);
    if (!out.best) {
      // Only a sample was tried. Before giving up, try every spot that has enough unexplored
      // floor around it at all.
      const std::vector<int> enough = countAround(grid_, unexplored, templates_.reach());
      for (int i = 0; i < grid_.size(); ++i) {
        if (allowed[i] && zone[i] && enough[i] >= p_.min_gain) consider(i);
      }
    }
  }
  if (current >= 0 && allowed[current]) out.current = evaluate(current);
  return out;
}

}  // namespace exploration
