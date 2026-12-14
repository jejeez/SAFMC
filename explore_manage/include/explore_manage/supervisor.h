// The states around the explorer (plan.md section 9): BOOT, WAIT_HOVER, EXPLORE (the explorer's own
// SELECT / NAVIGATE / ... run inside it), HOLD and FAULT. No ROS and no clock of its own.
#pragma once

namespace explore_manage {

enum class Mode { BOOT, WAIT_HOVER, EXPLORE, HOLD, FAULT };

inline const char* modeName(Mode mode) {
  switch (mode) {
    case Mode::BOOT: return "BOOT";
    case Mode::WAIT_HOVER: return "WAIT_HOVER";
    case Mode::EXPLORE: return "EXPLORE";
    case Mode::HOLD: return "HOLD";
    case Mode::FAULT: return "FAULT";
  }
  return "?";
}

struct SupervisorParams {
  double flight_height = 0.5;       // m above where FAST-LIO started
  double height_tolerance = 0.2;    // m
  double still_speed = 0.1;         // m/s
  double still_yaw_rate = 5.0;      // deg/s
  double still_time = 2.0;          // s
  double camera_fresh = 0.5;        // s, a detector message this recent = camera running
  double camera_timeout = 2.0;      // s without one while exploring = HOLD (P9)
};

struct Health {
  double t = 0.0;                   // s
  bool odom = false, map = false;   // recently received
  double camera_age = 1e9;          // s since the last detector message
  double z = 0.0, speed = 0.0, yaw_rate = 0.0;   // m, m/s, deg/s
};

class Supervisor {
 public:
  explicit Supervisor(const SupervisorParams& params) : p_(params) {}

  // The operator's "start" and "stop". Exploring needs a start as well as a stable hover (P6).
  void start() { wanted_ = true; }
  void stop() {
    wanted_ = false;
    if (mode_ != Mode::BOOT) mode_ = (mode_ == Mode::FAULT) ? Mode::BOOT : Mode::WAIT_HOVER;
    still_since_ = -1.0;
  }

  Mode update(const Health& h) {
    switch (mode_) {
      case Mode::BOOT: mode_ = boot(h); break;
      case Mode::WAIT_HOVER: mode_ = waitHover(h); break;
      case Mode::EXPLORE: mode_ = explore(h); break;
      case Mode::HOLD: mode_ = hold(h); break;
      case Mode::FAULT: break;      // stays, until "stop"
    }
    return mode_;
  }

  Mode mode() const { return mode_; }
  bool startRequested() const { return wanted_; }

 private:
  Mode boot(const Health& h) {
    return (h.odom && h.map && h.camera_age <= p_.camera_fresh) ? Mode::WAIT_HOVER : Mode::BOOT;
  }

  // Nothing has been sent yet, so losing an input only goes back to BOOT.
  Mode waitHover(const Health& h) {
    if (!h.odom || !h.map) {
      still_since_ = -1.0;
      return Mode::BOOT;
    }
    const bool still = h.speed <= p_.still_speed && h.yaw_rate <= p_.still_yaw_rate &&
                       h.z >= p_.flight_height - p_.height_tolerance &&
                       h.z <= p_.flight_height + p_.height_tolerance && h.camera_age <= p_.camera_fresh;
    if (!still) {
      still_since_ = -1.0;
    } else if (still_since_ < 0.0) {
      still_since_ = h.t;
    }
    const bool stable = still_since_ >= 0.0 && h.t - still_since_ >= p_.still_time;
    return (stable && wanted_) ? Mode::EXPLORE : Mode::WAIT_HOVER;
  }

  Mode explore(const Health& h) {
    if (!h.odom || !h.map) return Mode::FAULT;
    return h.camera_age > p_.camera_timeout ? Mode::HOLD : Mode::EXPLORE;
  }

  Mode hold(const Health& h) {
    if (!h.odom || !h.map) return Mode::FAULT;
    return h.camera_age <= p_.camera_fresh ? Mode::EXPLORE : Mode::HOLD;
  }

  SupervisorParams p_;
  Mode mode_ = Mode::BOOT;
  bool wanted_ = false;
  double still_since_ = -1.0;
};

}  // namespace explore_manage
