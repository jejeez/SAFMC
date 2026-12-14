#ifndef _FORMATION_H_
#define _FORMATION_H_

/*
 * Formation flight add-on, ported from EGO-Planner-v2 (swarm-playground/formation_ws:
 * EGOReplanFSM::planNextWaypoint and PolyTrajOptimizer::formationGradCostP).
 *
 * It is off unless the parameter formation/enable is true -- launch/formation/formation_param.xml
 * sets it -- and with it off the planner behaves exactly as before.
 *
 * How it works, as upstream:
 *  - A virtual formation center travels the CENTER waypoints. Each leg (center waypoint k-1 -> k)
 *    carries the formation frame: x along the leg, y to its left, z up. Slot offsets are fixed in
 *    that frame, so the formation turns with the path.
 *  - A drone's own waypoint k is center waypoint k plus its slot offset in leg k's frame.
 *  - While flying, a soft cost pulls the drone to its slot around where the formation center is
 *    at that instant. The center's progress along the leg is the average, over the teammates, of
 *    their predicted position (from their broadcast trajectories, at the same instant) projected
 *    onto the leg minus their own along-leg offset. The cost covers the first 2/3 of the
 *    trajectory and is weighted far below obstacle and inter-drone avoidance, so the formation
 *    gives way in tight spots and re-forms after.
 *
 * Deviations from upstream, all of which reduce to it on level legs with every teammate heard:
 *  - The leg direction is horizontal. Upstream rotates the offsets with the x,y components of the
 *    3-D leg direction, which squashes the formation on a climbing leg; here a climbing leg tilts
 *    the slots along the climb instead.
 *  - The center's progress averages the teammates actually heard, not a fixed num-1.
 *  - Teammate states follow swarmGradCostP's conventions (relative time, start position before a
 *    trajectory begins, stale after 2 s past its end).
 */

#include <Eigen/Eigen>
#include <ros/ros.h>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

namespace ego_planner
{
  namespace formation
  {
    constexpr int kMaxDrones = 6;

    /* One leg of the formation center's path: from O to the center waypoint F. */
    struct Leg
    {
      Eigen::Vector3d O = Eigen::Vector3d::Zero();
      Eigen::Vector3d F = Eigen::Vector3d::Zero();
      Eigen::Vector3d dir = Eigen::Vector3d::UnitX();  // horizontal unit direction of travel
      Eigen::Vector3d left = Eigen::Vector3d::UnitY(); // horizontal unit vector to its left
      double slope = 0.0;                              // climb per metre of horizontal travel
      double len = 0.0;                                // horizontal length
      bool valid = false;

      static Leg make(const Eigen::Vector3d &O, const Eigen::Vector3d &F, const Eigen::Vector3d &fallback_dir)
      {
        Leg leg;
        leg.O = O;
        leg.F = F;
        const Eigen::Vector3d d(F.x() - O.x(), F.y() - O.y(), 0.0);
        leg.len = d.norm();
        if (leg.len > 1e-3)
        {
          leg.dir = d / leg.len;
          leg.slope = (F.z() - O.z()) / leg.len;
        }
        else // no horizontal travel (repeated or purely vertical waypoint): keep the previous heading
        {
          leg.dir = fallback_dir;
          leg.slope = 0.0;
        }
        leg.left = Eigen::Vector3d(-leg.dir.y(), leg.dir.x(), 0.0);
        leg.valid = true;
        return leg;
      }

      double heading() const { return std::atan2(dir.y(), dir.x()); }

      /* How the formation center moves per metre of horizontal progress. */
      Eigen::Vector3d tangent() const { return dir + slope * Eigen::Vector3d::UnitZ(); }

      /* Horizontal progress of a point along the leg, from O. */
      double progress(const Eigen::Vector3d &p) const { return (p - O).dot(dir); }

      /* Slot position once the formation center has progressed l along the leg. */
      Eigen::Vector3d slot(const double l, const Eigen::Vector3d &off) const
      {
        return O + (l + off.x()) * tangent() + off.y() * left + off.z() * Eigen::Vector3d::UnitZ();
      }

      /* Slot position with the formation center on the leg's end waypoint F. */
      Eigen::Vector3d slotAtEnd(const Eigen::Vector3d &off) const
      {
        return F + off.x() * tangent() + off.y() * left + off.z() * Eigen::Vector3d::UnitZ();
      }
    };

    struct Config
    {
      bool enable = false;
      std::string shape = "column";
      double spacing = 1.8;
      double weight = 100.0;
      std::vector<int> members;                // drone id in each slot
      std::vector<Eigen::Vector3d> offsets;    // slot offsets around the center (x fwd, y left, z up)
      Eigen::Vector3d start = Eigen::Vector3d::Zero(); // formation center at takeoff
      std::vector<Eigen::Vector3d> waypoints;  // center waypoints

      int num() const { return (int)members.size(); }

      int slotOf(const int drone_id) const
      {
        for (size_t k = 0; k < members.size(); ++k)
          if (members[k] == drone_id)
            return (int)k;
        return -1;
      }
    };

    /* Slot offsets of a named shape for n drones at spacing s: slot 0 in front (column, wedge,
       grid2) or leftmost (line), centered on their centroid, which is the formation center.
       Every pair of slots is at least s apart. */
    inline bool shapeOffsets(const std::string &shape, const int n, const double s, std::vector<Eigen::Vector3d> &out)
    {
      const double h = s * std::sqrt(3.0) / 2.0; // row step of a 60-degree V
      out.assign(n, Eigen::Vector3d::Zero());
      for (int k = 0; k < n; ++k)
      {
        if (shape == "column") // single file along the leg
        {
          out[k] = Eigen::Vector3d(-k * s, 0.0, 0.0);
        }
        else if (shape == "line") // abreast, across the leg
        {
          out[k] = Eigen::Vector3d(0.0, -k * s, 0.0);
        }
        else if (shape == "wedge") // 60-degree V: slot 0 at the tip, then a left/right pair per row
        {
          const int row = (k + 1) / 2;
          if (k == 0)
            out[k].setZero();
          else if (n % 2 == 0 && k == n - 1) // an even count leaves one: it closes the V on its axis
            out[k] = Eigen::Vector3d(row == 1 ? -s : -row * h, 0.0, 0.0);
          else
            out[k] = Eigen::Vector3d(-row * h, (k % 2 == 1 ? 1.0 : -1.0) * row * s / 2.0, 0.0);
        }
        else if (shape == "grid2") // two files side by side; an odd count leaves one, centered at the back
        {
          const int row = k / 2;
          const double y = (n % 2 == 1 && k == n - 1) ? 0.0 : (k % 2 == 0 ? s / 2.0 : -s / 2.0);
          out[k] = Eigen::Vector3d(-row * s, y, 0.0);
        }
        else
        {
          return false;
        }
      }
      Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
      for (const auto &o : out)
        centroid += o;
      centroid /= n;
      for (auto &o : out)
        o -= centroid;
      return true;
    }

    inline double minPairDistance(const std::vector<Eigen::Vector3d> &offsets)
    {
      double d = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < offsets.size(); ++i)
        for (size_t j = i + 1; j < offsets.size(); ++j)
          d = std::min(d, (offsets[i] - offsets[j]).norm());
      return d;
    }

    /* Legs of one lap of the center path: leg k ends at center waypoint k, leg 0 starts at the
       takeoff center. */
    inline std::vector<Leg> buildLegs(const Config &c)
    {
      std::vector<Leg> legs;
      Eigen::Vector3d from = c.start, heading = Eigen::Vector3d::UnitX();
      for (const auto &w : c.waypoints)
      {
        legs.push_back(Leg::make(from, w, heading));
        heading = legs.back().dir;
        from = w;
      }
      return legs;
    }

    /* XmlRpc keeps 1 and 1.0 apart; accept both. */
    inline bool xmlNumber(XmlRpc::XmlRpcValue &v, double &out)
    {
      if (v.getType() == XmlRpc::XmlRpcValue::TypeDouble)
        out = static_cast<double>(v);
      else if (v.getType() == XmlRpc::XmlRpcValue::TypeInt)
        out = static_cast<int>(v);
      else
        return false;
      return true;
    }

    inline bool xmlPoint(XmlRpc::XmlRpcValue &v, Eigen::Vector3d &p)
    {
      if (v.getType() != XmlRpc::XmlRpcValue::TypeArray || v.size() != 3)
        return false;
      for (int j = 0; j < 3; ++j)
        if (!xmlNumber(v[j], p(j)))
          return false;
      return true;
    }

    /* Reads the formation parameters (formation/..., optimization/weight_formation). Returns
       enable=false when formation is off or the parameters are unusable, in which case the
       planner runs as without it. verbose: log the reason (the FSM loads verbosely, the optimizer
       quietly). */
    inline Config load(ros::NodeHandle &nh, const bool verbose)
    {
      Config c;
      nh.param("formation/enable", c.enable, false);
      if (!c.enable)
        return c;

      auto fail = [&](const std::string &why) {
        if (verbose)
          ROS_ERROR("[Formation] %s -> formation DISABLED, flying as without it", why.c_str());
        c.enable = false;
        return c;
      };

      int num = 0;
      nh.param("formation/num", num, 0);
      XmlRpc::XmlRpcValue v;
      if (nh.getParam("formation/members", v))
      {
        if (v.getType() != XmlRpc::XmlRpcValue::TypeArray)
          return fail("formation/members must be a list of drone ids");
        for (int k = 0; k < v.size(); ++k)
        {
          if (v[k].getType() != XmlRpc::XmlRpcValue::TypeInt)
            return fail("formation/members must hold integer drone ids");
          c.members.push_back(static_cast<int>(v[k]));
        }
        if (verbose && num > 0 && num != c.num())
          ROS_WARN("[Formation] formation/num=%d ignored: formation/members lists %d drones", num, c.num());
      }
      else
      {
        for (int k = 0; k < num; ++k)
          c.members.push_back(k);
      }
      if (c.num() < 1 || c.num() > kMaxDrones)
        return fail("formation/num (or the length of formation/members) must be 1-" + std::to_string(kMaxDrones));
      for (int k = 0; k < c.num(); ++k)
      {
        if (c.members[k] < 0 || c.members[k] >= kMaxDrones)
          return fail("drone id " + std::to_string(c.members[k]) + " in formation/members is out of 0-" + std::to_string(kMaxDrones - 1));
        if (c.slotOf(c.members[k]) != k)
          return fail("drone id " + std::to_string(c.members[k]) + " appears twice in formation/members");
      }

      nh.param("formation/shape", c.shape, std::string("column"));
      nh.param("formation/spacing", c.spacing, 1.8);
      nh.param("optimization/weight_formation", c.weight, 100.0);
      if (c.spacing <= 0.0)
        return fail("formation/spacing must be > 0");
      // Optional explicit slots, used instead of formation/shape and formation/spacing:
      // formation/offsets = [[fwd, left, up], ...], one per slot in formation/members order, in the
      // formation frame (x along the leg, y to its left, z up). They are re-centered on their
      // centroid, which is the formation center, exactly like the named shapes.
      if (nh.getParam("formation/offsets", v))
      {
        if (v.getType() != XmlRpc::XmlRpcValue::TypeArray || v.size() != c.num())
          return fail("formation/offsets must list one [fwd, left, up] per slot (" + std::to_string(c.num()) + ")");
        c.offsets.assign(c.num(), Eigen::Vector3d::Zero());
        Eigen::Vector3d centroid = Eigen::Vector3d::Zero();
        for (int k = 0; k < c.num(); ++k)
        {
          if (!xmlPoint(v[k], c.offsets[k]))
            return fail("formation/offsets entry " + std::to_string(k) + " is not [fwd, left, up]");
          centroid += c.offsets[k];
        }
        centroid /= c.num();
        for (auto &o : c.offsets)
          o -= centroid;
        c.shape = "custom";
      }
      else if (!shapeOffsets(c.shape, c.num(), c.spacing, c.offsets))
        return fail("unknown formation/shape '" + c.shape + "' (column | line | wedge | grid2)");

      if (!nh.getParam("formation/start", v) || !xmlPoint(v, c.start))
        return fail("formation/start must be [x, y, z]");
      if (!nh.getParam("formation/waypoints", v) || v.getType() != XmlRpc::XmlRpcValue::TypeArray || v.size() < 1)
        return fail("formation/waypoints must be a non-empty list of [x, y, z]");
      for (int k = 0; k < v.size(); ++k)
      {
        Eigen::Vector3d p;
        if (!xmlPoint(v[k], p))
          return fail("formation/waypoints entry " + std::to_string(k) + " is not [x, y, z]");
        c.waypoints.push_back(p);
      }
      return c;
    }

  } // namespace formation
} // namespace ego_planner

#endif
