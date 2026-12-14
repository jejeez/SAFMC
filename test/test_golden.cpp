// The C++ core against what the Python version did (files written by scripts/sim/golden.py).
// FSM_GOLDEN_DIR=dir checks the files in another directory instead of test/golden.
#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <numeric>

#include "explore_manage/explorer_fsm.h"
#include "exploration/frontier.h"
#include "map_env/coverage_map.h"

using exploration::Params;
using map_env::Grid;
using map_env::Mask;

namespace {

std::string goldenDir() {
  const char* dir = std::getenv("FSM_GOLDEN_DIR");
  return dir ? dir : GOLDEN_DIR;
}

class Reader {
 public:
  explicit Reader(const std::string& path) : in_(path, std::ios::binary) {
    if (!in_) throw std::runtime_error("cannot open " + path);
  }

  template <class T>
  std::vector<T> get(const std::string& name, const std::string& kind) {
    std::string got_name, got_kind;
    size_t count = 0;
    in_ >> got_name >> got_kind >> count;
    in_.get();
    if (!in_ || got_name != name || got_kind != kind) {
      throw std::runtime_error("expected " + name + " " + kind + ", found " + got_name);
    }
    std::vector<T> out(count);
    in_.read(reinterpret_cast<char*>(out.data()), count * sizeof(T));
    return out;
  }
  std::vector<double> reals(const std::string& n) { return get<double>(n, "f8"); }
  std::vector<float> floats(const std::string& n) { return get<float>(n, "f4"); }
  std::vector<int> ints(const std::string& n) { return get<int>(n, "i4"); }
  Mask mask(const std::string& n) { return get<uint8_t>(n, "u1"); }
  int number(const std::string& n) { return ints(n).at(0); }

 private:
  std::ifstream in_;
};

Params readParams(Reader& in) {
  const std::vector<double> v = in.reals("params");
  Params p;
  size_t i = 0;
  auto next = [&](auto& field) {
    field = static_cast<std::remove_reference_t<decltype(field)>>(v.at(i++));
  };
  next(p.lambda); next(p.hysteresis); next(p.dwell); next(p.reselect_period); next(p.check_period);
  next(p.yaw_bins); next(p.min_gain); next(p.candidate_spacing); next(p.candidate_reach);
  next(p.max_candidates); next(p.path_clearance); next(p.goal_clearance);
  next(p.near_obstacle_cost); next(p.reached_distance); next(p.reached_yaw); next(p.stagnation);
  next(p.max_failures); next(p.blacklist_radius); next(p.waypoint_distance);
  next(p.waypoint_switch); next(p.waypoint_advance); next(p.resend_after);
  next(p.max_yaw_from_travel); next(p.lookahead); next(p.lookahead_step); next(p.lookahead_steps);
  next(p.lookahead_period); next(p.beam_width); next(p.heading_step); next(p.max_turn_per_step);
  next(p.heading_smoothing); next(p.turn_cost); next(p.away_cost);
  EXPECT_EQ(i, v.size());
  return p;
}

struct Config {
  Grid grid;
  map_env::LidarMapParams lidar;
  map_env::Footprint footprint;
  Params params;
};

Config readConfig(Reader& in) {
  Config c;
  const auto g = in.reals("grid");
  c.grid = Grid::fromSize(g[0], g[1], g[2], g[3], g[4]);
  const auto l = in.reals("lidar");
  c.lidar = {l[0], l[1], l[2], static_cast<int>(l[3]), l[4], l[5]};
  const auto f = in.reals("footprint");
  c.footprint = {f[0], f[1], f[2], f[3], f[4], f[5]};
  c.params = readParams(in);
  return c;
}

// The same CRC-32 as Python's zlib.crc32.
int crc(std::initializer_list<const Mask*> layers) {
  static const std::vector<uint32_t> table = [] {
    std::vector<uint32_t> t(256);
    for (uint32_t n = 0; n < 256; ++n) {
      uint32_t c = n;
      for (int k = 0; k < 8; ++k) c = c & 1 ? 0xedb88320u ^ (c >> 1) : c >> 1;
      t[n] = c;
    }
    return t;
  }();
  uint32_t c = 0xffffffffu;
  for (const Mask* layer : layers) {
    for (uint8_t byte : *layer) c = table[(c ^ byte) & 0xff] ^ (c >> 8);
  }
  return static_cast<int>(c ^ 0xffffffffu);
}

std::vector<map_env::Point> toPoints(const std::vector<float>& xyz) {
  std::vector<map_env::Point> out;
  for (size_t i = 0; i + 2 < xyz.size(); i += 3) out.push_back({xyz[i], xyz[i + 1], xyz[i + 2]});
  return out;
}

struct Timer {
  std::vector<double> ms;
  template <class F>
  auto operator()(F&& f) {
    const auto start = std::chrono::steady_clock::now();
    struct Stop {
      Timer* timer;
      std::chrono::steady_clock::time_point start;
      ~Stop() {
        timer->ms.push_back(std::chrono::duration<double, std::milli>(
                                std::chrono::steady_clock::now() - start).count());
      }
    } stop{this, start};
    return f();
  }
  double total() const { return std::accumulate(ms.begin(), ms.end(), 0.0); }
  void report(const char* what) {
    if (ms.empty()) return;
    std::sort(ms.begin(), ms.end());
    double sum = 0;
    for (double v : ms) sum += v;
    std::printf("  %-34s %6zu calls  mean %7.3f  99%% %7.3f  max %7.3f ms\n", what, ms.size(),
                sum / ms.size(), ms[ms.size() * 99 / 100], ms.back());
  }
};

void expectTarget(Reader& in, const std::optional<exploration::Target>& got) {
  const bool has = in.number("has");
  ASSERT_EQ(got.has_value(), has);
  if (!has) return;
  const auto cell = in.ints("cell");
  const auto pose = in.reals("pose");
  const auto cells = in.ints("cells");
  EXPECT_EQ(got->cell, cell[0]);
  EXPECT_EQ(got->gain, cell[1]);
  EXPECT_NEAR(got->x, pose[0], 1e-9);
  EXPECT_NEAR(got->y, pose[1], 1e-9);
  EXPECT_NEAR(got->yaw, pose[2], 1e-9);
  EXPECT_NEAR(got->distance, pose[3], 1e-9);
  EXPECT_NEAR(got->score, pose[4], 1e-9);
  EXPECT_EQ(got->cells, cells);
}

}  // namespace

TEST(Golden, Functions) {
  Reader in(goldenDir() + "/units.bin");
  const Config cfg = readConfig(in);
  const Grid& grid = cfg.grid;

  const auto segments = in.reals("segments");
  for (size_t i = 0; i < segments.size(); i += 4) {
    std::vector<int> ray;
    map_env::traverse(grid, segments[i], segments[i + 1], segments[i + 2], segments[i + 3],
                      [&](int ix, int iy, bool) {
                        ray.push_back(ix);
                        ray.push_back(iy);
                        return true;
                      });
    ASSERT_EQ(ray, in.ints("ray")) << "segment " << i / 4;
  }

  map_env::CoverageMap map(grid, cfg.lidar);
  const int clouds = in.number("clouds");
  for (int k = 0; k < clouds; ++k) {
    const auto o = in.reals("origin");
    map.addCloud(toPoints(in.floats("cloud")), {o[0], o[1], o[2]});
    if (in.number("apply")) map.applyWindow();
    const auto pose = in.reals("look");
    map.markExplored(map_env::visibleCells(grid, map.occupied(), pose[0], pose[1], pose[2],
                                           cfg.footprint));
    ASSERT_EQ(crc({&map.occupied(), &map.seen(), &map.explored()}), in.number("crc"))
        << "cloud " << k;
  }

  const Mask clutter = in.mask("clutter");
  const int views = in.number("views");
  for (int k = 0; k < views; ++k) {
    const auto pose = in.reals("pose");
    ASSERT_EQ(map_env::visibleCells(grid, clutter, pose[0], pose[1], pose[2], cfg.footprint),
              in.ints("cells"))
        << "view " << k;
  }

  const map_env::ViewTemplates templates(grid, cfg.footprint, cfg.params.yaw_bins);
  Mask wanted = in.mask("wanted");
  for (int i = 0; i < grid.size(); ++i) wanted[i] = wanted[i] && !clutter[i];
  const Mask occupied_p = templates.padded(clutter), wanted_p = templates.padded(wanted);
  const int template_views = in.number("template_views");
  for (int k = 0; k < template_views; ++k) {
    const auto at = in.ints("at");
    const auto yaws = in.reals("yaws");
    const auto sight = templates.inSight(occupied_p, wanted_p, at[0], at[1]);
    ASSERT_EQ(sight.cells, in.ints("cells")) << "template view " << k;
    Mask by_bin, by_yaw;
    for (int bin = 0; bin < templates.yawBins(); ++bin) {
      for (int j : sight.offsets) by_bin.push_back(templates.covers(bin, j));
    }
    for (double yaw : yaws) {
      for (int j : sight.offsets) by_yaw.push_back(templates.covers(std::cos(yaw), std::sin(yaw), j));
    }
    EXPECT_EQ(by_bin, in.mask("by_bin"));
    EXPECT_EQ(by_yaw, in.mask("by_yaw"));
  }

  const Mask sparse = in.mask("sparse");
  for (int k = 0; k < 5; ++k) {
    const double radius = in.reals("radius")[0];
    ASSERT_EQ(exploration::near(grid, sparse, radius), in.mask("near")) << radius;
    const auto cells = in.ints("cells");
    Mask got;
    for (int cell : cells) got.push_back(exploration::isNear(grid, sparse, cell, radius));
    EXPECT_EQ(got, in.mask("is_near")) << radius;
  }
  const Mask free = in.mask("free"), costly = in.mask("costly");
  const int searches = in.number("searches");
  for (int k = 0; k < searches; ++k) {
    const auto start = in.ints("start");
    const auto paths = exploration::dijkstra(grid, free, start[0], start[1], costly, 3.0);
    const auto distance = in.reals("distance");
    for (int i = 0; i < grid.size(); ++i) {
      if (std::isfinite(distance[i])) {
        ASSERT_NEAR(paths.distance[i], distance[i], 1e-9) << i;
      } else {
        ASSERT_FALSE(std::isfinite(paths.distance[i])) << i;
      }
    }
    ASSERT_EQ(paths.parent, in.ints("parent")) << "search " << k;
  }
  const Mask seen = in.mask("seen"), explored = in.mask("explored");
  EXPECT_EQ(exploration::frontierCells(grid, sparse, seen, explored), in.mask("frontier"));
  for (int k = 0; k < 4; ++k) {
    const auto lattice = in.ints("lattice");
    const Mask allowed = in.mask("allowed"), zone = in.mask("zone");
    EXPECT_EQ(exploration::candidateCells(grid, allowed, zone, lattice[0], lattice[1]),
              in.ints("candidates"));
  }

  Timer choose;
  const int choices = in.number("choices");
  for (int k = 0; k < choices; ++k) {
    SCOPED_TRACE("choice " + std::to_string(k));
    const Params p = readParams(in);
    const Mask occupied = in.mask("occupied"), seen_k = in.mask("seen"),
               explored_k = in.mask("explored");
    const auto drone = in.reals("drone");
    const Mask blacklist = in.mask("blacklist");
    const int current = in.number("current");
    const exploration::TargetSelector selector(grid, cfg.footprint, p);
    const auto choice = choose([&] {
      return selector.choose(occupied, seen_k, explored_k, drone[0], drone[1], blacklist, current);
    });
    expectTarget(in, choice.best);
    expectTarget(in, choice.current);
    EXPECT_EQ(crc({&choice.fields.traversable, &choice.fields.goal_ok}), in.number("crc"));
  }

  std::vector<Mask> occupied_maps, wanted_maps;
  const int maps = in.number("maps");
  for (int k = 0; k < maps; ++k) {
    occupied_maps.push_back(in.mask("occupied"));
    wanted_maps.push_back(in.mask("wanted"));
  }
  Timer plan_time;
  const int plans = in.number("plans");
  for (int k = 0; k < plans; ++k) {
    SCOPED_TRACE("plan " + std::to_string(k));
    const auto which = in.ints("map");
    const auto flat = in.reals("route");
    exploration::Route route;
    for (size_t i = 0; i < flat.size(); i += 2) route.emplace_back(flat[i], flat[i + 1]);
    const double yaw = in.reals("yaw")[0];
    const auto target_yaw = in.reals("target_yaw");
    const Mask wanted_k = which[1] ? Mask(grid.size(), 0) : wanted_maps[which[0]];

    const Params& p = cfg.params;
    const auto nodes = exploration::routeNodes(route, p.lookahead_step, p.lookahead_steps,
                                               p.heading_smoothing);
    const auto plan = plan_time([&] {
      return exploration::planHeadings(
          templates, templates.padded(occupied_maps[which[0]]), templates.padded(wanted_k), route,
          yaw, p, target_yaw.empty() ? std::nullopt : std::optional<double>(target_yaw[0]));
    });
    const auto want_nodes = in.reals("nodes");
    const auto want_plan = in.reals("plan");
    ASSERT_EQ(nodes.size() * 4, want_nodes.size());
    for (size_t i = 0; i < nodes.size(); ++i) {
      EXPECT_NEAR(nodes[i].s, want_nodes[4 * i], 1e-9);
      EXPECT_NEAR(nodes[i].x, want_nodes[4 * i + 1], 1e-9);
      EXPECT_NEAR(nodes[i].y, want_nodes[4 * i + 2], 1e-9);
      EXPECT_NEAR(nodes[i].travel, want_nodes[4 * i + 3], 1e-9);
    }
    ASSERT_EQ(plan.size() * 2, want_plan.size());
    for (size_t i = 0; i < plan.size(); ++i) {
      EXPECT_NEAR(plan[i].s, want_plan[2 * i], 1e-9);
      EXPECT_NEAR(exploration::wrapAngle(plan[i].yaw - want_plan[2 * i + 1]), 0.0, 1e-9);
    }
  }
}

// Every recorded flight: the same clouds and poses in, the same map and commands out, every step.
TEST(Golden, Flights) {
  std::vector<std::string> files;
  for (const auto& entry : std::filesystem::directory_iterator(goldenDir())) {
    if (entry.path().filename().string().rfind("flight_", 0) == 0) {
      files.push_back(entry.path().string());
    }
  }
  std::sort(files.begin(), files.end());
  ASSERT_FALSE(files.empty());

  Timer add_cloud, apply, camera, update_all, update_slow;
  for (const std::string& file : files) {
    SCOPED_TRACE(file);
    Reader in(file);
    const Config cfg = readConfig(in);
    const Params flown = readParams(in);
    map_env::CoverageMap map(cfg.grid, cfg.lidar);
    explore_manage::Explorer explorer(cfg.grid, cfg.footprint, flown);
    int step = 0;
    const double before = add_cloud.total() + apply.total() + camera.total() + update_all.total();
    for (int event = in.number("event"); event != 0; event = in.number("event")) {
      if (event == 1 || event == 4) {   // 4: more clouds follow in the same window
        const auto o = in.reals("origin");
        const auto points = toPoints(in.floats("cloud"));
        add_cloud([&] { map.addCloud(points, {o[0], o[1], o[2]}); });
        if (event == 1) apply([&] { map.applyWindow(); });
      } else if (event == 2) {
        const auto pose = in.reals("pose");
        camera([&] {
          map.markExplored(map_env::visibleCells(cfg.grid, map.occupied(), pose[0], pose[1],
                                                 pose[2], cfg.footprint));
        });
      } else {
        const auto o = in.reals("obs");
        const explore_manage::Observation obs{o[0], o[1], o[2], o[3], o[4], map.occupied(),
                                              map.seen(), map.explored()};
        const auto start = std::chrono::steady_clock::now();
        const auto cmd = explorer.update(obs);
        const double ms = std::chrono::duration<double, std::milli>(
                              std::chrono::steady_clock::now() - start).count();
        update_all.ms.push_back(ms);
        if (ms > 1.0) update_slow.ms.push_back(ms);

        const auto state = in.ints("state");
        const auto goal = in.reals("goal");
        const auto yaw = in.reals("yaw");
        const int map_crc = in.number("crc");
        ASSERT_EQ(crc({&map.occupied(), &map.seen(), &map.explored()}), map_crc)
            << "map, step " << step;
        ASSERT_EQ(static_cast<int>(explorer.state()), state[0]) << "state, step " << step;
        ASSERT_EQ(explorer.target() ? explorer.target()->cell : -1, state[1])
            << "target, step " << step;
        ASSERT_EQ(cmd.goal.has_value(), !goal.empty()) << "goal, step " << step;
        if (cmd.goal) {
          ASSERT_NEAR(cmd.goal->first, goal[0], 1e-9) << "step " << step;
          ASSERT_NEAR(cmd.goal->second, goal[1], 1e-9) << "step " << step;
        }
        ASSERT_EQ(cmd.yaw.has_value(), !yaw.empty()) << "yaw, step " << step;
        if (cmd.yaw) {
          ASSERT_NEAR(exploration::wrapAngle(*cmd.yaw - yaw[0]), 0.0, 1e-9) << "step " << step;
        }
        ++step;
      }
    }
    const double used = add_cloud.total() + apply.total() + camera.total() + update_all.total() - before;
    std::printf("  %s: %d steps match; %.2f s of computing for %.0f s flown = %.2f %% of one core\n",
                std::filesystem::path(file).filename().c_str(), step, used / 1000, step * 0.1,
                used / 1000 / (step * 0.1) * 100);
  }
  add_cloud.report("add a LiDAR cloud");
  apply.report("apply the 200 ms window");
  camera.report("mark what the camera covers");
  update_all.report("explorer update, every step");
  update_slow.report("explorer update, steps over 1 ms");
}

// Not part of the recordings: the simulator always marks.
TEST(MarkingAllowed, NeedsFlightHeightAndCamera) {
  using map_env::markingAllowed;
  EXPECT_TRUE(markingAllowed(1.1, 10.0, 9.8, 1.0, 0.2, 0.5));
  EXPECT_FALSE(markingAllowed(0.5, 10.0, 9.8, 1.0, 0.2, 0.5));            // too low
  EXPECT_FALSE(markingAllowed(1.0, 10.0, 9.0, 1.0, 0.2, 0.5));            // camera silent
  EXPECT_FALSE(markingAllowed(1.0, 10.0, std::nullopt, 1.0, 0.2, 0.5));   // never heard
}
