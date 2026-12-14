// bbs_2d.h
// ---------------------------------------------------------------------------
// 2D global scan matcher for gravity-aligned LiDAR relocalization against a
// gravity-aligned prior map: recovers (x, y, yaw) of the local frame M in the
// prior-map frame P, with z and roll/pitch pinned by gravity and refined by
// the downstream 3D ICP.
//
// Method: two-stage coarse-to-fine EXHAUSTIVE search.
//   Stage A: score every (x, y, yaw) pose on a coarse grid (coarse_cells x
//            resolution, stage_a_yaw_step_deg) with a decimated query against
//            a max-pooled (slightly optimistic) coarse map grid. Keep top-M.
//   Stage B: refine each survivor over a local fine-grid window (+- half a
//            coarse cell in x,y; +- half an A-step in yaw) with the full query
//            against the exact blurred likelihood grid.
//   Then: SE(2) non-max suppression (nms_radius, yaw_nms) -> top_k distinct
//   modes, so rotationally symmetric scenes surface every heading hypothesis.
//
// Why not branch-and-bound: in cluttered indoor maps the max-pool UPPER BOUNDS
// saturate (every query point independently finds some structure inside a
// coarse window), forming enormous tie plateaus with no guidance — measured on
// a real map, B&B burned a 300k-expansion budget on every query while a wrong
// incumbent led low-budget runs astray. Coarse EXACT scores discriminate where
// bounds cannot, and the exhaustive sweep has deterministic cost.
//
// Self-contained: Eigen + STL (+ OpenMP when MP_EN is defined). The caller does
// the gravity-frame z-band filtering and (x, y) projection of map and query.
// ---------------------------------------------------------------------------
#ifndef FAST_LIO_BBS_2D_H
#define FAST_LIO_BBS_2D_H

#include <Eigen/Core>
#include <vector>
#include <utility>
#include <cmath>
#include <cstddef>
#include <algorithm>
#include <limits>

#ifdef MP_EN
#include <omp.h>
#endif

namespace bbs2d {

struct Pose2D {
    float x = 0.f;
    float y = 0.f;
    float yaw = 0.f;  // radians
};

struct Match {
    Pose2D pose;
    float  score = 0.f;  // normalized [0,1]
};

struct Params {
    float resolution   = 0.10f;   // fine grid cell size (m)
    float blur_sigma   = 1.0f;    // likelihood falloff sigma in CELLS (<=0 => hard 0/1)
    float min_score    = 0.55f;   // normalized-score acceptance threshold [0,1]
    float nms_radius   = 1.0f;    // distinct-mode suppression radius (m) between modes
    float yaw_nms      = 0.5235988f; // distinct-mode yaw separation (rad, ~30 deg). A mode at the
                                  // SAME (x,y) but yaw farther than this is kept (symmetric scenes).
    int   top_k        = 1;       // number of distinct modes to return (>=1)
    float yaw_min      = -static_cast<float>(M_PI);
    float yaw_max      =  static_cast<float>(M_PI);  // exclusive
    int   max_rotations = 2048;   // safety cap on stage-A yaw bins
    // Stage shaping (defaults are sensible; rarely need tuning):
    int   coarse_cells = 5;       // stage-A cell = this many fine cells (5 x 0.1m = 0.5m)
    float stage_a_yaw_step_deg = 2.5f;  // stage-A yaw step
    int   stage_a_points = 220;   // query decimation target for stage A
    int   top_m        = 20000;   // stage-A survivors fully refined in stage B. Wide on purpose:
                                  // coarse scores saturate over dense structure and can outrank a
                                  // thin-coverage true pose by thousands of places (measured on a
                                  // real map: true-pose rank was between 3k and 20k). Cheaper
                                  // screens (center-pose fine scoring) proved too brittle to the
                                  // stage-A pose quantization to rank candidates fairly.
    int   per_rot_quota = 10;     // per-yaw-bin guaranteed survivors: stops one well-covered
                                  // region from crowding every other rotation (and the true
                                  // pose in a thinly-mapped area) out of stage B entirely
};

struct Result {
    bool   valid = false;          // at least one mode >= min_score
    Pose2D pose;                   // convenience: best mode pose (== modes[0].pose)
    float  best_score = 0.f;       // normalized [0,1] (== modes[0].score)
    float  second_score = 0.f;     // best DISTINCT runner-up (0 if none)
    std::vector<Match> modes;      // up to top_k distinct modes, best first
    // Diagnostics: the best refined pose examined even when below min_score.
    // On failure this tells the caller whether the best the map offers is a
    // near miss (~0.5: thin coverage) or hopeless (~0.1: scene not in map).
    float  best_leaf_score = 0.f;
    Pose2D best_leaf_pose;
    long   expansions = 0;         // total poses scored (stage A + stage B)
};

class Matcher2D {
public:
    // Build the likelihood grids from prior-map points already projected to the
    // 2D (x,y) plane in the map frame P.
    bool build(const std::vector<Eigen::Vector2f> &map_xy, const Params &p) {
        ready_ = false;
        grid_.clear();
        cgrid_.clear();
        if (map_xy.size() < 50 || p.resolution <= 1e-4f) {
            return false;
        }
        res_ = p.resolution;
        S_   = std::max(2, p.coarse_cells);
        cres_ = res_ * S_;

        float min_x = std::numeric_limits<float>::max();
        float min_y = std::numeric_limits<float>::max();
        float max_x = -std::numeric_limits<float>::max();
        float max_y = -std::numeric_limits<float>::max();
        for (const auto &q : map_xy) {
            min_x = std::min(min_x, q.x());
            min_y = std::min(min_y, q.y());
            max_x = std::max(max_x, q.x());
            max_y = std::max(max_y, q.y());
        }

        const int pad = 2 * S_;
        min_x_ = min_x - pad * res_;
        min_y_ = min_y - pad * res_;
        width_  = static_cast<int>((max_x - min_x) / res_) + 2 * pad + 1;
        height_ = static_cast<int>((max_y - min_y) / res_) + 2 * pad + 1;
        if (width_ <= 0 || height_ <= 0) return false;
        const long long cells = static_cast<long long>(width_) * height_;
        if (cells > 200000000LL) return false;  // refuse absurd grids (~800 MB)

        // Fine grid: hits -> 1.0, then a likelihood falloff via distance transform.
        grid_.assign(static_cast<size_t>(cells), 0.f);
        for (const auto &q : map_xy) {
            const int ix = static_cast<int>((q.x() - min_x_) / res_);
            const int iy = static_cast<int>((q.y() - min_y_) / res_);
            if (ix >= 0 && iy >= 0 && ix < width_ && iy < height_) {
                grid_[static_cast<size_t>(iy) * width_ + ix] = 1.0f;
            }
        }
        if (p.blur_sigma > 1e-3f) {
            applyDistanceFalloff(grid_, p.blur_sigma);
        }

        // Coarse grid: max-pool of the fine grid over S x S blocks, then dilated
        // by one coarse cell in EVERY direction (3x3 max): stage-A poses are
        // quantized to +-half a cell by lround in both signs, so an asymmetric
        // dilation would systematically depress true-pose scores.
        cw_ = (width_  + S_ - 1) / S_;
        ch_ = (height_ + S_ - 1) / S_;
        std::vector<float> pool(static_cast<size_t>(cw_) * ch_, 0.f);
        for (int y = 0; y < height_; ++y) {
            const int cy = y / S_;
            for (int x = 0; x < width_; ++x) {
                float &c = pool[static_cast<size_t>(cy) * cw_ + x / S_];
                c = std::max(c, grid_[static_cast<size_t>(y) * width_ + x]);
            }
        }
        cgrid_.assign(pool.size(), 0.f);
        for (int cy = 0; cy < ch_; ++cy) {
            for (int cx = 0; cx < cw_; ++cx) {
                float m = 0.f;
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        const int nx = cx + dx, ny = cy + dy;
                        if (nx >= 0 && ny >= 0 && nx < cw_ && ny < ch_)
                            m = std::max(m, pool[static_cast<size_t>(ny) * cw_ + nx]);
                    }
                }
                cgrid_[static_cast<size_t>(cy) * cw_ + cx] = m;
            }
        }

        // Tie-break grids. The dilated max-pool saturates to exactly 1.0 over
        // structure-rich regions, producing float-exact stage-A score ties that
        // an unstable sort would order arbitrarily (and could drop the true
        // pose from stage B). Two additional keys resolve ties meaningfully:
        // - hgrid_: the UNDILATED max-pool. The true pose maximizes it by
        //   construction (every query point's own block holds the map point it
        //   was measured from); an impostor ties only if every point happens to
        //   sit in an occupied block. Separates thin-coverage true poses from
        //   saturated impostors elsewhere.
        // - mgrid_: mean fine likelihood per block. Separates poses ON structure
        //   from poses merely inside the dilation halo in dense clutter, where
        //   hgrid_ also saturates.
        hgrid_ = pool;
        mgrid_.assign(pool.size(), 0.f);
        for (int y = 0; y < height_; ++y) {
            const int cy = y / S_;
            for (int x = 0; x < width_; ++x) {
                mgrid_[static_cast<size_t>(cy) * cw_ + x / S_] += grid_[static_cast<size_t>(y) * width_ + x];
            }
        }
        const float inv_block = 1.0f / static_cast<float>(S_ * S_);
        for (auto &v : mgrid_) v *= inv_block;

        ready_ = true;
        return true;
    }

    bool ready()  const { return ready_; }
    int  width()  const { return width_; }
    int  height() const { return height_; }

    // Search query points (2D, in the gravity frame M, origin at the sensor)
    // over the full map window and [yaw_min, yaw_max).
    Result match(const std::vector<Eigen::Vector2f> &query_xy, const Params &p) const {
        Result out;
        if (!ready_ || query_xy.size() < 10) return out;

        // ---- Stage A: exhaustive coarse sweep ----
        float dthA = std::max(0.2f, p.stage_a_yaw_step_deg) * static_cast<float>(M_PI) / 180.f;
        int n_rot = static_cast<int>(std::ceil((p.yaw_max - p.yaw_min) / dthA));
        n_rot = std::max(1, std::min(n_rot, p.max_rotations));
        dthA = (p.yaw_max - p.yaw_min) / n_rot;

        std::vector<Eigen::Vector2f> qa;  // decimated stage-A query
        {
            const int stride = std::max<size_t>(1, query_xy.size() / std::max(1, p.stage_a_points));
            for (size_t i = 0; i < query_xy.size(); i += stride) qa.push_back(query_xy[i]);
        }
        const float NA = static_cast<float>(qa.size());

        // Floor for keeping a stage-A candidate at all (well below min_score:
        // coarse scores are optimistic but thin-coverage true poses can sit low).
        const float keep_a = 0.4f * p.min_score * NA;
        const int quota = std::max(1, p.per_rot_quota);

        // Per-rotation candidate lists, each sorted best-first. Ranking is
        // lexicographic: dilated-max score, then mean-pool score, then a spatial
        // key for full determinism — never an arbitrary order among exact ties.
        auto better = [](const Cand &a, const Cand &b) {
            if (a.score_a != b.score_a) return a.score_a > b.score_a;
            if (a.score_hit != b.score_hit) return a.score_hit > b.score_hit;
            if (a.score_mean != b.score_mean) return a.score_mean > b.score_mean;
            if (a.cy != b.cy) return a.cy < b.cy;
            return a.cx < b.cx;
        };
        std::vector<std::vector<Cand>> per_rot(n_rot);
#ifdef MP_EN
        #pragma omp parallel for schedule(dynamic)
#endif
        for (int r = 0; r < n_rot; ++r) {
            scanRotationA(qa, p.yaw_min + r * dthA, r, keep_a, per_rot[r]);
            std::sort(per_rot[r].begin(), per_rot[r].end(), better);
        }
        out.expansions += static_cast<long>(n_rot) * cw_ * ch_;

        // Selection: guarantee each rotation its quota of survivors (so one
        // densely-mapped region cannot crowd a thinly-mapped true pose out of
        // stage B). Within the quota, require >=2 coarse cells of separation so
        // the picks sample distinct regions of a saturated plateau instead of
        // one contiguous strip; then fill the remaining budget by GLOBAL rank
        // under the same total order (the lexicographic comparator resolves
        // saturated ties meaningfully, so a global fill is no longer biased the
        // way a score-only tie would be).
        std::vector<Cand> cands, rest;
        for (int r = 0; r < n_rot; ++r) {
            auto &v = per_rot[r];
            size_t taken = 0;
            std::vector<std::pair<int, int>> picked;
            for (size_t i = 0; i < v.size() && taken < static_cast<size_t>(quota); ++i) {
                bool close = false;
                for (const auto &pc : picked) {
                    if (std::abs(v[i].cx - pc.first) < 2 && std::abs(v[i].cy - pc.second) < 2) {
                        close = true;
                        break;
                    }
                }
                if (close) continue;
                picked.emplace_back(v[i].cx, v[i].cy);
                cands.push_back(v[i]);
                std::swap(v[i], v[taken]);  // keep consumed prefix compact
                ++taken;
            }
            rest.insert(rest.end(), v.begin() + taken, v.end());
        }
        if (cands.empty() && rest.empty()) return out;
        if (static_cast<int>(cands.size()) < p.top_m && !rest.empty()) {
            const size_t fill = std::min<size_t>(p.top_m - cands.size(), rest.size());
            std::partial_sort(rest.begin(), rest.begin() + fill, rest.end(), better);
            cands.insert(cands.end(), rest.begin(), rest.begin() + fill);
        }
        const int M = static_cast<int>(cands.size());

        // ---- Stage B: local fine refinement of each survivor ----
        const float N = static_cast<float>(query_xy.size());
        const int half = S_ / 2 + 2;                  // fine-cell offsets: a bit past +- half a
                                                      // coarse cell (dilation can shift the
                                                      // winning coarse cell by one neighbor)
        const float yaw_off[3] = {-0.5f * dthA, 0.f, 0.5f * dthA};

        struct Leaf { float score; Pose2D pose; };
        std::vector<Leaf> leaves(M);

#ifdef MP_EN
        #pragma omp parallel for schedule(dynamic)
#endif
        for (int i = 0; i < M; ++i) {
            const Cand &c = cands[i];
            Leaf best{-1.f, Pose2D()};
            for (int t = 0; t < 3; ++t) {
                const float yaw = p.yaw_min + c.rot * dthA + yaw_off[t];
                const float co = std::cos(yaw), si = std::sin(yaw);
                // Pre-rotate full query into fine cell offsets for this yaw.
                rot_buf_t cellsq;
                cellsq.reserve(query_xy.size());
                for (const auto &q : query_xy) {
                    cellsq.emplace_back(
                        static_cast<int>(std::lround((co * q.x() - si * q.y()) / res_)),
                        static_cast<int>(std::lround((si * q.x() + co * q.y()) / res_)));
                }
                // Fine-translation window around the coarse cell center.
                const int bx = c.cx * S_ + S_ / 2;
                const int by = c.cy * S_ + S_ / 2;
                for (int dy = -half; dy <= half; ++dy) {
                    for (int dx = -half; dx <= half; ++dx) {
                        const int ox = bx + dx, oy = by + dy;
                        float sum = 0.f;
                        for (const auto &pc : cellsq) {
                            const int ix = pc.first + ox, iy = pc.second + oy;
                            if (ix < 0 || iy < 0 || ix >= width_ || iy >= height_) continue;
                            sum += grid_[static_cast<size_t>(iy) * width_ + ix];
                        }
                        if (sum > best.score) {
                            best.score = sum;
                            best.pose.x = min_x_ + ox * res_;
                            best.pose.y = min_y_ + oy * res_;
                            best.pose.yaw = yaw;
                        }
                    }
                }
            }
            best.score /= N;
            leaves[i] = best;
        }
        out.expansions += static_cast<long>(M) * 3 * (2 * half + 1) * (2 * half + 1);

        // ---- SE(2) non-max suppression -> distinct modes ----
        std::sort(leaves.begin(), leaves.end(),
                  [](const Leaf &a, const Leaf &b) { return a.score > b.score; });
        out.best_leaf_score = leaves.front().score;
        out.best_leaf_pose = leaves.front().pose;

        const int K = std::max(1, p.top_k);
        for (const Leaf &lf : leaves) {
            if (static_cast<int>(out.modes.size()) >= K) break;
            if (lf.score < p.min_score) break;  // sorted: nothing below clears the gate
            bool dup = false;
            for (const Match &m : out.modes) {
                const float dxy = std::hypot(lf.pose.x - m.pose.x, lf.pose.y - m.pose.y);
                float dyaw = lf.pose.yaw - m.pose.yaw;
                while (dyaw >  static_cast<float>(M_PI)) dyaw -= 2.f * static_cast<float>(M_PI);
                while (dyaw < -static_cast<float>(M_PI)) dyaw += 2.f * static_cast<float>(M_PI);
                if (dxy < p.nms_radius && std::abs(dyaw) < p.yaw_nms) { dup = true; break; }
            }
            if (dup) continue;
            Match m;
            m.pose = lf.pose;
            m.score = lf.score;
            out.modes.push_back(m);
        }

        if (!out.modes.empty()) {
            out.valid = true;
            out.pose = out.modes[0].pose;
            out.best_score = out.modes[0].score;
            out.second_score = (out.modes.size() > 1) ? out.modes[1].score : 0.f;
        }
        return out;
    }

private:
    typedef std::vector<std::pair<int, int>> rot_buf_t;
    struct Cand { float score_a; float score_hit; float score_mean; int cx, cy, rot; };

    // Stage A: score one rotation exhaustively over the coarse grid, appending
    // candidates above the keep floor. score_mean (mean-pool sum) is only
    // computed for candidates that pass the floor — it is a tie-break key.
    void scanRotationA(const std::vector<Eigen::Vector2f> &qa, float yaw, int rot,
                       float keep_a, std::vector<Cand> &sink) const {
        const float co = std::cos(yaw), si = std::sin(yaw);
        rot_buf_t cells;
        cells.reserve(qa.size());
        for (const auto &q : qa) {
            cells.emplace_back(
                static_cast<int>(std::lround((co * q.x() - si * q.y()) / cres_)),
                static_cast<int>(std::lround((si * q.x() + co * q.y()) / cres_)));
        }
        for (int oy = 0; oy < ch_; ++oy) {
            for (int ox = 0; ox < cw_; ++ox) {
                float sum = 0.f;
                for (const auto &pc : cells) {
                    const int ix = pc.first + ox, iy = pc.second + oy;
                    if (ix < 0 || iy < 0 || ix >= cw_ || iy >= ch_) continue;
                    sum += cgrid_[static_cast<size_t>(iy) * cw_ + ix];
                }
                if (sum >= keep_a) {
                    float hit_sum = 0.f, mean_sum = 0.f;
                    for (const auto &pc : cells) {
                        const int ix = pc.first + ox, iy = pc.second + oy;
                        if (ix < 0 || iy < 0 || ix >= cw_ || iy >= ch_) continue;
                        const size_t idx = static_cast<size_t>(iy) * cw_ + ix;
                        hit_sum += hgrid_[idx];
                        mean_sum += mgrid_[idx];
                    }
                    sink.push_back({sum, hit_sum, mean_sum, ox, oy, rot});
                }
            }
        }
    }

    // Two-pass chamfer distance transform, then Gaussian falloff in [0,1].
    void applyDistanceFalloff(std::vector<float> &grid, float sigma_cells) const {
        const float INF = 1e9f;
        std::vector<float> d(grid.size(), INF);
        for (size_t i = 0; i < grid.size(); ++i) if (grid[i] > 0.5f) d[i] = 0.f;
        const float D1 = 1.0f, D2 = 1.41421356f;
        auto at = [&](int x, int y) -> float & { return d[static_cast<size_t>(y) * width_ + x]; };
        for (int y = 0; y < height_; ++y) {
            for (int x = 0; x < width_; ++x) {
                float v = at(x, y);
                if (x > 0)               v = std::min(v, at(x - 1, y)     + D1);
                if (y > 0)               v = std::min(v, at(x,     y - 1) + D1);
                if (x > 0 && y > 0)      v = std::min(v, at(x - 1, y - 1) + D2);
                if (x + 1 < width_ && y > 0) v = std::min(v, at(x + 1, y - 1) + D2);
                at(x, y) = v;
            }
        }
        for (int y = height_ - 1; y >= 0; --y) {
            for (int x = width_ - 1; x >= 0; --x) {
                float v = at(x, y);
                if (x + 1 < width_)                 v = std::min(v, at(x + 1, y)     + D1);
                if (y + 1 < height_)                v = std::min(v, at(x,     y + 1) + D1);
                if (x + 1 < width_ && y + 1 < height_) v = std::min(v, at(x + 1, y + 1) + D2);
                if (x > 0 && y + 1 < height_)       v = std::min(v, at(x - 1, y + 1) + D2);
                at(x, y) = v;
            }
        }
        const float inv2s2 = 1.0f / (2.0f * sigma_cells * sigma_cells);
        for (size_t i = 0; i < grid.size(); ++i) {
            grid[i] = (d[i] >= INF) ? 0.f : std::exp(-d[i] * d[i] * inv2s2);
        }
    }

    bool  ready_ = false;
    int   width_ = 0, height_ = 0;   // fine grid dims
    int   cw_ = 0, ch_ = 0, S_ = 5;  // coarse grid dims / block size
    float res_ = 0.1f, cres_ = 0.5f;
    float min_x_ = 0.f, min_y_ = 0.f;  // world (x,y) of fine cell (0,0) lower corner
    std::vector<float> grid_;   // fine blurred likelihood, width_*height_, [0,1]
    std::vector<float> cgrid_;  // coarse dilated max-pool, cw_*ch_, [0,1]
    std::vector<float> hgrid_;  // coarse UNDILATED max-pool (tie-break key 1)
    std::vector<float> mgrid_;  // coarse mean-pool (tie-break key 2), cw_*ch_, [0,1]
};

}  // namespace bbs2d

#endif  // FAST_LIO_BBS_2D_H
