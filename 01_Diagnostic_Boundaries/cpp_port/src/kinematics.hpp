#pragma once

#include <Eigen/Dense>

class KinematicsEngine {
public:
    Eigen::Matrix<double, 3, 4> computeJacobian(const Eigen::Vector4d& q) const;
    Eigen::Vector3d forwardKinematics(const Eigen::Vector4d& q) const;

    // Fused closed-form FK + analytical Jacobian in a single trig pass
    void forwardKinematicsAndJacobian(
        const Eigen::Vector4d& q,
        Eigen::Vector3d& ee_pos,
        Eigen::Matrix<double, 3, 4>& J
    ) const;

private:
    // Fixed physical link lengths [m]
    static constexpr double L1_z = 0.2;
    static constexpr double L2_z = 1.0;
    static constexpr double L3_z = 1.0;
    static constexpr double L4_z = 1.0;
    static constexpr double EE_z = 1.0;
};