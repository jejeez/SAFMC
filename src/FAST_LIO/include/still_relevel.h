#ifndef STILL_RELEVEL_H
#define STILL_RELEVEL_H
// Relocalization helper: tell from a short IMU window that the drone is still, and
// pin the IMU-only ESEKF state back to what stillness implies.
//
// While the prior-map lock is pending there are no lidar updates, so the filter
// free-runs on the IMU and its velocity and roll/pitch errors grow without bound.
// Kept free of ROS and of laserMapping's globals so the math can be tested alone.

#include <cmath>
#include <deque>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <omp.h>          // esekfom.hpp (via use-ikfom.hpp) calls omp_get_wtime without including it
#include "use-ikfom.hpp"

namespace still_relevel {

struct ImuSample
{
    double t;
    Eigen::Vector3d acc;   // specific force, already scaled to m/s^2
    Eigen::Vector3d gyr;   // rad/s, bias NOT removed
};

// True if the window spans at least min_span_s, every bias-corrected rate is below
// gyr_thresh, the specific force barely varies (std <= acc_std_thresh) and its mean
// has gravity's magnitude. The magnitude check refuses to level onto a specific
// force that is not gravity (sustained acceleration, or an accel scale IMU init got
// wrong). On success acc_mean holds the window's mean specific force.
inline bool window_is_still(const std::deque<ImuSample> &win, const Eigen::Vector3d &bg,
                            double min_span_s, double gyr_thresh, double acc_std_thresh,
                            double gravity, Eigen::Vector3d &acc_mean)
{
    if (win.size() < 10 || win.back().t - win.front().t < min_span_s)
        return false;
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    for (const auto &s : win)
    {
        if ((s.gyr - bg).norm() > gyr_thresh) return false;
        sum += s.acc;
    }
    const Eigen::Vector3d mean = sum / static_cast<double>(win.size());
    double var = 0.0;
    for (const auto &s : win) var += (s.acc - mean).squaredNorm();
    var /= static_cast<double>(win.size());
    if (std::sqrt(var) > acc_std_thresh) return false;
    if (std::fabs(mean.norm() - gravity) > 0.05 * gravity) return false;
    acc_mean = mean;
    return true;
}

// Pin a still drone's state: zero the velocity, and rotate the attitude by the
// minimal rotation that makes the filter's own model of a still IMU hold, i.e.
// R * (f - ba) points straight against its gravity estimate. Gravity is left alone:
// IMU init estimated it once, while the world frame still coincided with the body
// frame, and it is not what drifts -- the integrated-gyro attitude is. The rotation
// axis is horizontal, so it corrects roll/pitch; heading moves only at second order
// (0.05 deg for a 3.6 deg re-level, nothing measurable for the per-frame ones).
// tilt_rad / removed_vel report how much had drifted.
inline void relevel(state_ikfom &x, const Eigen::Vector3d &acc_mean,
                    double &tilt_rad, double &removed_vel)
{
    const Eigen::Matrix3d R = x.rot.toRotationMatrix();
    const Eigen::Vector3d ba(x.ba[0], x.ba[1], x.ba[2]);
    const Eigen::Vector3d g(x.grav[0], x.grav[1], x.grav[2]);
    const Eigen::Vector3d up_est  = (R * (acc_mean - ba)).normalized();
    const Eigen::Vector3d up_true = (-g).normalized();
    const Eigen::Vector3d axis = up_est.cross(up_true);
    tilt_rad = std::atan2(axis.norm(), up_est.dot(up_true));
    if (axis.norm() > 1e-12)
    {
        const Eigen::Matrix3d R_new =
            Eigen::AngleAxisd(tilt_rad, axis.normalized()).toRotationMatrix() * R;
        x.rot = SO3(Eigen::Quaterniond(R_new).normalized());
    }
    removed_vel = Eigen::Vector3d(x.vel[0], x.vel[1], x.vel[2]).norm();
    x.vel.setZero();
}

}  // namespace still_relevel

#endif  // STILL_RELEVEL_H
