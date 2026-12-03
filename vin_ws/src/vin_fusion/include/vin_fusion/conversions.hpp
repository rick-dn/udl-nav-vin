#pragma once
#include <cmath>
#include <Eigen/Geometry>
#include <algorithm>

inline double pressure_to_height(double p, double p0) {
    return 44330.0 * (1.0 - std::pow(p / p0, 1.0 / 5.255));
}

// Roll from a quaternion, ZYX Euler order (yaw, then pitch, then roll; the ROS convention).
//
// The orientation as a rotation matrix is R = Rz(yaw) * Ry(pitch) * Rx(roll).
// Its bottom row doesn't depend on yaw (yaw spins about z, which leaves the
// z row alone):
//
//     R[2][0] = -sin(pitch)
//     R[2][1] =  cos(pitch) * sin(roll)
//     R[2][2] =  cos(pitch) * cos(roll)
//
// Dividing R[2][1] by R[2][2] cancels cos(pitch), leaving tan(roll), so
//
//     roll = atan2(R[2][1], R[2][2])
//
// The same two entries written with the quaternion (w, x, y, z) are
//
//     R[2][1] = 2 * (w*x + y*z)
//     R[2][2] = 1 - 2 * (x*x + y*y)
//
// which gives the formula below without building the matrix. atan2 (rather
// than atan of the ratio) keeps the sign of both, so roll comes out in the
// full -pi..pi range, and it doesn't divide by zero at roll = 90 deg.
inline double quat_to_roll(const Eigen::Quaterniond& q){
    return std::atan2(2.0 * (q.w() * q.x() + q.y() * q.z()),
                      1.0 - 2.0 * (q.x() * q.x() + q.y() * q.y()));
}

inline double quat_to_pitch(const Eigen::Quaterniond q) {
    return std::asin(std::clamp(2.0 * (q.w() * q.y() - q.z() * q.x()), -1.0, 1.0));
}