// The flight box: no target position is ever outside it (swarm_ws noetic, SAFMC).
// The box is fsm_safmc_swarm's grid (config/fsm_safmc.yaml, loaded under /safmc by run_ctrl.launch),
// pulled in by fence/margin on every side, in the map frame. Horizontal only.
#ifndef PX4CTRL_FENCE_H_
#define PX4CTRL_FENCE_H_

#include <algorithm>

struct Fence
{
    // How far back towards the box the target may be from a drone that is already outside it, m:
    // it is led back in small steps, not with one large position error.
    static constexpr double RETURN_STEP = 0.3;

    bool enabled = false;
    double x_min = 0, x_max = 0, y_min = 0, y_max = 0;

    // One axis: the target position p stays in [lo, hi]; on a limit, velocity, acceleration and jerk
    // may only point back inside. at = where the drone is. Returns true if p was moved.
    static bool clampAxis(double lo, double hi, double at, double &p, double &v, double &a, double &j)
    {
        bool moved = false;
        if (p >= hi || at > hi)
        {
            const double want = std::max(std::min(p, hi), at - RETURN_STEP);
            moved = want != p;
            p = want;
            v = std::min(v, 0.0);
            a = std::min(a, 0.0);
            j = std::min(j, 0.0);
        }
        else if (p <= lo || at < lo)
        {
            const double want = std::min(std::max(p, lo), at + RETURN_STEP);
            moved = want != p;
            p = want;
            v = std::max(v, 0.0);
            a = std::max(a, 0.0);
            j = std::max(j, 0.0);
        }
        return moved;
    }

    template <class V>
    bool clamp(const V &at, V &p, V &v, V &a, V &j) const
    {
        if (!enabled)
            return false;
        const bool x = clampAxis(x_min, x_max, at(0), p(0), v(0), a(0), j(0));
        const bool y = clampAxis(y_min, y_max, at(1), p(1), v(1), a(1), j(1));
        return x || y;
    }
};

#endif
