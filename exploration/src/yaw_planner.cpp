#include "exploration/yaw_planner.h"

#include <algorithm>
#include <cmath>

namespace exploration {

namespace {

double radians(double d) { return d * (M_PI / 180.0); }
double degrees(double r) { return r * (180.0 / M_PI); }

double interp(double x, const std::vector<double>& xp, const std::vector<double>& fp) {
  if (x >= xp.back()) return fp.back();
  if (x <= xp.front()) return fp.front();
  const size_t j = std::upper_bound(xp.begin(), xp.end(), x) - xp.begin() - 1;
  if (xp[j] == x) return fp[j];
  return (fp[j + 1] - fp[j]) / (xp[j + 1] - xp[j]) * (x - xp[j]) + fp[j];
}

struct Beam {
  double score;
  int fresh;                        // new cells covered
  double heading;
  double off_forward;               // how far `heading` is from the direction of travel
  std::vector<uint8_t> claimed;     // cells already counted
  std::vector<double> sequence;
};

}  // namespace

std::vector<RouteNode> routeNodes(const Route& route, double step, int steps, double smoothing) {
  std::vector<double> px, py, along{0.0};
  for (size_t i = 0; i < route.size(); ++i) {
    if (i > 0) {
      const double seg = std::hypot(route[i].first - route[i - 1].first,
                                    route[i].second - route[i - 1].second);
      if (!(seg > 1e-6)) continue;
      along.push_back(along.back() + seg);
    }
    px.push_back(route[i].first);
    py.push_back(route[i].second);
  }
  const double length = along.back();
  std::vector<RouteNode> nodes;
  if (length < 1e-6) return nodes;
  const int count = std::min(steps, static_cast<int>(std::ceil(length / step - 1e-9)));
  for (int k = 1; k <= count; ++k) {
    const double s = std::min(k * step, length);
    const double start = std::max(std::min(s, length - smoothing), 0.0);
    const double end = std::min(start + smoothing, length);
    const double dx = interp(end, along, px) - interp(start, along, px);
    const double dy = interp(end, along, py) - interp(start, along, py);
    nodes.push_back({s, interp(s, along, px), interp(s, along, py), std::atan2(dy, dx)});
  }
  return nodes;
}

std::vector<Heading> planHeadings(const map_env::ViewTemplates& templates,
                                  const map_env::Mask& occupied_p, const map_env::Mask& wanted_p,
                                  const Route& route, double yaw, const Params& p,
                                  std::optional<double> target_yaw) {
  const map_env::Grid& grid = templates.grid();
  const std::vector<RouteNode> nodes =
      routeNodes(route, p.lookahead_step, p.lookahead_steps, p.heading_smoothing);
  if (nodes.empty()) return {};
  const double limit = radians(p.max_yaw_from_travel);
  std::vector<double> offsets;
  const int n_offsets = static_cast<int>(
      std::ceil((2 * p.max_yaw_from_travel + 1e-9) / p.heading_step));
  for (int i = 0; i < n_offsets; ++i) {
    offsets.push_back(radians(-p.max_yaw_from_travel + i * p.heading_step));
  }
  const double max_turn = radians(p.max_turn_per_step) + 1e-6;
  if (target_yaw && std::abs(wrapAngle(*target_yaw - nodes.back().travel)) > limit) {
    target_yaw.reset();   // it needs a stop and a turn anyway
  }

  // What each node can see, and every cell any of them can see.
  std::vector<map_env::ViewTemplates::Sight> views;
  std::vector<int> cells;
  for (const RouteNode& node : nodes) {
    const int ix = std::min(std::max(grid.cellX(node.x), 0), grid.width - 1);
    const int iy = std::min(std::max(grid.cellY(node.y), 0), grid.height - 1);
    views.push_back(templates.inSight(occupied_p, wanted_p, ix, iy));
    cells.insert(cells.end(), views.back().cells.begin(), views.back().cells.end());
  }
  std::sort(cells.begin(), cells.end());
  cells.erase(std::unique(cells.begin(), cells.end()), cells.end());

  std::vector<Beam> beams{{0.0, 0, yaw, 0.0, std::vector<uint8_t>(cells.size(), 0), {}}};
  for (size_t k = 0; k < nodes.size(); ++k) {
    const double travel = nodes[k].travel;
    const auto& view = views[k];
    std::vector<int> index;
    for (int cell : view.cells) {
      index.push_back(std::lower_bound(cells.begin(), cells.end(), cell) - cells.begin());
    }
    std::vector<double> headings;
    std::vector<std::vector<int>> covered(offsets.size());   // per heading, indices into `cells`
    for (size_t i = 0; i < offsets.size(); ++i) {
      headings.push_back(wrapAngle(travel + offsets[i]));
      const double angle = travel + offsets[i];
      const double c = std::cos(angle), s = std::sin(angle);
      for (size_t j = 0; j < view.offsets.size(); ++j) {
        if (templates.covers(c, s, view.offsets[j])) covered[i].push_back(index[j]);
      }
    }

    std::vector<Beam> grown;
    for (const Beam& beam : beams) {
      std::vector<double> turn;
      std::vector<size_t> allowed;
      for (size_t i = 0; i < offsets.size(); ++i) {
        turn.push_back(std::abs(wrapAngle(headings[i] - beam.heading)));
        if (turn[i] <= max_turn) allowed.push_back(i);
      }
      if (allowed.empty()) {   // e.g. just after a full turn: head back into range
        allowed.push_back(std::min_element(turn.begin(), turn.end()) - turn.begin());
      }
      if (target_yaw) {        // stay able to end on the target's heading
        const double slack =
            (nodes.size() - 1 - k) * max_turn + radians(p.heading_step) / 2;
        std::vector<size_t> reachable;
        for (size_t i : allowed) {
          if (std::abs(wrapAngle(headings[i] - *target_yaw)) <= slack) reachable.push_back(i);
        }
        if (!reachable.empty()) allowed = reachable;
      }
      for (size_t i : allowed) {
        Beam next{0.0, beam.fresh, headings[i], std::abs(wrapAngle(headings[i] - travel)),
                  beam.claimed, beam.sequence};
        int added = 0;
        for (int cell : covered[i]) {
          added += !next.claimed[cell];
          next.claimed[cell] = 1;
        }
        next.fresh += added;
        next.score = beam.score + added - p.turn_cost * degrees(turn[i]) -
                     p.away_cost * degrees(std::abs(offsets[i]));
        next.sequence.push_back(headings[i]);
        grown.push_back(std::move(next));
      }
    }
    // Best first; equal scores go to the heading nearer forward.
    std::stable_sort(grown.begin(), grown.end(), [](const Beam& a, const Beam& b) {
      if (a.score != b.score) return a.score > b.score;
      return a.off_forward < b.off_forward;
    });
    if (static_cast<int>(grown.size()) > p.beam_width) grown.resize(p.beam_width);
    beams = std::move(grown);
  }

  std::vector<Heading> out;
  const bool nothing = beams.front().fresh == 0 && !target_yaw;   // face forward then
  for (size_t k = 0; k < nodes.size(); ++k) {
    out.push_back({nodes[k].s, nothing ? nodes[k].travel : beams.front().sequence[k]});
  }
  return out;
}

}  // namespace exploration
