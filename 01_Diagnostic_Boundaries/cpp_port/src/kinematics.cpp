#include "kinematics.hpp"
#include <cmath>

void KinematicsEngine::forwardKinematicsAndJacobian(
    const Eigen::Vector4d& q,
    Eigen::Vector3d& ee_pos,
    Eigen::Matrix<double, 3, 4>& J
) const {
    // Chain: Tz(L1)*Rz(q0) * Tz(L2)*Ry(q1) * Tz(L3)*Ry(q2) * Tz(L4)*Ry(q3) * Tz(EE)
    // Joints 2-4 are coplanar Ry rotations in the vertical plane rotated by q0 around Z.
    const double c1 = std::cos(q[0]);
    const double s1 = std::sin(q[0]);

    const double phi2 = q[1];
    const double phi3 = phi2 + q[2];
    const double phi4 = phi3 + q[3];

    // Cumulative radial (r) and vertical (z) offsets from each pitch joint to EE
    const double r4 = EE_z * std::sin(phi4);
    const double z4 = EE_z * std::cos(phi4);

    const double r3 = L4_z * std::sin(phi3) + r4;
    const double z3 = L4_z * std::cos(phi3) + z4;

    const double r2 = L3_z * std::sin(phi2) + r3;
    const double z2 = L3_z * std::cos(phi2) + z3;

    ee_pos(0) = r2 * c1;
    ee_pos(1) = r2 * s1;
    ee_pos(2) = (L1_z + L2_z) + z2;

    J(0, 0) = -r2 * s1;
    J(1, 0) =  r2 * c1;
    J(2, 0) =  0.0;

    J(0, 1) =  z2 * c1;
    J(1, 1) =  z2 * s1;
    J(2, 1) = -r2;

    J(0, 2) =  z3 * c1;
    J(1, 2) =  z3 * s1;
    J(2, 2) = -r3;

    J(0, 3) =  z4 * c1;
    J(1, 3) =  z4 * s1;
    J(2, 3) = -r4;
}

Eigen::Vector3d KinematicsEngine::forwardKinematics(const Eigen::Vector4d& q) const {
    const double c1 = std::cos(q[0]);
    const double s1 = std::sin(q[0]);

    const double phi2 = q[1];
    const double phi3 = phi2 + q[2];
    const double phi4 = phi3 + q[3];

    const double r2 = L3_z * std::sin(phi2) + L4_z * std::sin(phi3) + EE_z * std::sin(phi4);
    const double z2 = L3_z * std::cos(phi2) + L4_z * std::cos(phi3) + EE_z * std::cos(phi4);

    return Eigen::Vector3d(r2 * c1, r2 * s1, (L1_z + L2_z) + z2);
}

Eigen::Matrix<double, 3, 4> KinematicsEngine::computeJacobian(const Eigen::Vector4d& q) const {
    Eigen::Vector3d ee_pos;
    Eigen::Matrix<double, 3, 4> J;
    forwardKinematicsAndJacobian(q, ee_pos, J);
    return J;
}