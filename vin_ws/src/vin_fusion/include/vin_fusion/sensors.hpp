#pragma once

#include <Eigen/Dense>

struct ImuSample {
    double t;
    Eigen::Vector3d gyro; // [wx, wy, wz] rad/s body frame (x fwd, y left z up)
    Eigen::Vector3d accel; // [ax, ay, az] m/s^2, body frame
};

struct VioPose {
    double t; //sim time seconds
    Eigen::Vector3d p;  //[x, y, z] openVINS global frame
    Eigen::Quaterniond q; //[w, x, y, z]orientation, OpenVINS global frame
    Eigen::Matrix<double, 6, 6> cov; //[x, y, z, rx, ry, rz] covariance
};

struct RangeSample {
    double t; //sim time seconds
    double range; //meters along the beam
    double min_range; // sensors limits meters
    double max_range; 
    bool valid; //false if out of range 

};

struct BaroSample {
    double t; //s
    double pressure; //Pa
    double variance; //Pa^2
};

struct MagSample {
    double t;             // s
    Eigen::Vector3d field; // body frame, direction only (see below)
};

struct GpsFix {
    double t; //s
    double lat; //deg
    double lon; //deg
    double alt; //m, ellipsoidal (use relative to start)
    Eigen::Matrix3d cov; //m^2, ENU
    bool valid; //status.status >= 0
};

struct GpsVel {
    double t;  //s
    Eigen::Vector3d v; // m/s ENU world frame (east, north, up)
};