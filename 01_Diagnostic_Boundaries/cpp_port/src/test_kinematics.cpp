#include "kinematics.hpp"
#include <iostream>

int main() {
    KinematicsEngine kin;

    // Test 1: Zero configuration (arm pointing straight up along +Z)
    // Expected: (0, 0, 0.2 + 1.0 + 1.0 + 1.0 + 1.0) = (0, 0, 4.2)
    Eigen::Vector4d q_zero = Eigen::Vector4d::Zero();
    std::cout << "q = [0, 0, 0, 0] -> EE pos:\n"
              << kin.forwardKinematics(q_zero).transpose() << "\n\n";

    // Test 2: Non-zero angles to check rotations
    //Eigen::Vector4d q_test(0.5, 0.3, -0.4, 0.2);
    //std::cout << "q = [0.5, 0.3, -0.4, 0.2] -> EE pos:\n"
     //         << kin.forwardKinematics(q_test).transpose() << "\n";

    Eigen::Vector4d q_test(0.5, 0.3, -0.4, 0.2);
    Eigen::Matrix<double, 3, 4> J_ana = kin.computeJacobian(q_test);
    Eigen::Matrix<double, 3, 4> J_num;

    constexpr double eps = 1e-6;
    for (int i = 0; i < 4; ++i) {
        Eigen::Vector4d q_plus = q_test;
        Eigen::Vector4d q_minus = q_test;
        q_plus[i] += eps;
        q_minus[i] -= eps;
        J_num.col(i) = (kin.forwardKinematics(q_plus) - kin.forwardKinematics(q_minus)) / (2.0 * eps);
    }

    double max_err = (J_ana - J_num).cwiseAbs().maxCoeff();
    std::cout << "Jacobian max error: " << max_err << "\n";

    return 0;
}