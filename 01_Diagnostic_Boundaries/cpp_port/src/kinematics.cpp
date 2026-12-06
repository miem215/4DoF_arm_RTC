#include "kinematics.hpp"
#include <cmath>

Eigen::Matrix4d KinematicsEngine::rotZ(double theta) {
    const double c = std::cos(theta);
    const double s = std::sin(theta);

    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T(0, 0) = c;  T(0, 1) = -s;
    T(1, 0) = s;  T(1, 1) =  c;
    return T;
}

Eigen::Matrix4d KinematicsEngine::rotY(double theta) {
    const double c = std::cos(theta);
    const double s = std::sin(theta);

    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T(0, 0) =  c;  T(0, 2) = s;
    T(2, 0) = -s;  T(2, 2) = c;
    return T;
}

Eigen::Matrix4d KinematicsEngine::translateZ(double z) {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T(2, 3) = z;
    return T;
}

std::array<Eigen::Matrix4d,5> KinematicsEngine::computetransforms(const Eigen::Vector4d& q) const {
    // TODO: Implement the transform chain from Kinematic.py
    // 1. Extract q(0) through q(3)
        const double theta1 = q[0];
        const double theta2 = q[1];
        const double theta3 = q[2];
        const double theta4 = q[3];
    // 2. Build T01, T12, T23, T34, T4_EE using translateZ, rotZ, rotY
  
        const Eigen::Matrix4d T01 = translateZ(L1_z) * rotZ(theta1);
        
        
        const Eigen::Matrix4d T12 = translateZ(L2_z) *rotY(theta2);
        
       
        const Eigen::Matrix4d T23 = translateZ(L3_z) *rotY(theta3);

        
        const Eigen::Matrix4d T34 = translateZ(L4_z) *rotY(theta4);
        
        
        const Eigen::Matrix4d T4_EE = translateZ(EE_z);

       return {T01, T12, T23, T34, T4_EE};
}
Eigen::Vector3d KinematicsEngine::forwardKinematics(const Eigen::Vector4d& q) const {
        const auto [T01, T12, T23, T34, T4_EE] = computetransforms(q);
        const Eigen::Matrix4d T0_EE = T01 * T12 * T23 * T34 *T4_EE;
    // 4. Return the (x, y, z) translation vector
    return T0_EE.block<3, 1>(0, 3);
}

Eigen::Matrix<double, 3, 4> KinematicsEngine::computeJacobian(const Eigen::Vector4d& q) const {
        const auto [T01, T12, T23, T34, T4_EE] = computetransforms(q);
    // 2. Build T01, T12, T23, T34, T4_EE using translateZ, rotZ, rotY
  


        const Eigen::Matrix4d T02 =T01 * T12; 
        const Eigen::Matrix4d T03 =T02 * T23; 
        const Eigen::Matrix4d T04 =T03 * T34; 
        const Eigen::Matrix4d T0_EE =T04 * T4_EE; 

    // 1. Build cumulative transforms: T01, T02, T03, T04, and T0_EE
    //    (e.g., const Eigen::Matrix4d T02 = T01 * translateZ(L2_z) * rotY(q(1));)

    // 2. Extract joint origins p1..p4 and p_ee using .block<3, 1>(0, 3)
        const Eigen::Vector3d p1 = T01.block<3, 1>(0, 3);
        const Eigen::Vector3d p2 = T02.block<3, 1>(0, 3);
        const Eigen::Vector3d p3 = T03.block<3, 1>(0, 3);
        const Eigen::Vector3d p4 = T04.block<3, 1>(0, 3);
        const Eigen::Vector3d p_ee = T0_EE.block<3, 1>(0, 3);

    // 3. Extract joint rotation axes in the world frame:
    //    - Joint 1 (rotZ): Z-axis -> T01.block<3, 1>(0, 2)
        const Eigen::Vector3d a1 = T01.block<3, 1>(0, 2);
        const Eigen::Vector3d a2 = T02.block<3, 1>(0, 1);
        const Eigen::Vector3d a3 = T03.block<3, 1>(0, 1);
        const Eigen::Vector3d a4 = T04.block<3, 1>(0, 1);

    //    - Joints 2-4 (rotY): Y-axis -> T02..T04.block<3, 1>(0, 1)

    // 4. Fill each column of J using: a_i.cross(p_ee - p_i)
    Eigen::Matrix<double, 3, 4> J;
    J.col(0) = a1.cross(p_ee -p1);
    J.col(1) = a2.cross(p_ee -p2);
    J.col(2) = a3.cross(p_ee -p3); 
    J.col(3) = a4.cross(p_ee -p4);

    return J;
}