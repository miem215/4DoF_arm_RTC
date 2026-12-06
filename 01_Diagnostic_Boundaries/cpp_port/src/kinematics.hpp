#pragma once

#include <Eigen/Dense>
#include <array>

class KinematicsEngine {
public:
    Eigen::Matrix<double, 3, 4> computeJacobian(const Eigen::Vector4d& q) const;
    Eigen::Vector3d forwardKinematics(const Eigen::Vector4d& q) const;

private:
    // Fixed physical link lengths [m]
    static constexpr double L1_z = 0.2;
    static constexpr double L2_z = 1.0;
    static constexpr double L3_z = 1.0;
    static constexpr double L4_z = 1.0;
    static constexpr double EE_z = 1.0;

    // Internal homogeneous transformation helpers
    static Eigen::Matrix4d rotZ(double theta);
    static Eigen::Matrix4d rotY(double theta);
    static Eigen::Matrix4d translateZ(double z);

    std::array<Eigen::Matrix4d,5> computetransforms(const Eigen::Vector4d& q) const;
};