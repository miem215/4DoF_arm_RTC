#include "filter.hpp"

#include <Eigen/Cholesky>

UnscentedKalmanFilter::UnscentedKalmanFilter(double dt)
    : dt_(dt),
      x_(Vec8::Zero()),
      P_(Mat8::Identity() * 0.1),
      Q_(Mat8::Identity() * 1e-4),
      R_(Mat8::Zero()),
      Wm_(Vec17::Zero()),
      Wc_(Vec17::Zero()),
      Xsig_(Mat8x17::Zero()),
      Xsig_pred_(Mat8x17::Zero()) {
    // Measurement noise covariance matching filter.py:
    // pos std = 0.005 rad, vel std = 0.02 rad/s
    constexpr double pos_var = 0.005 * 0.005;
    constexpr double vel_var = 0.02  * 0.02;
    R_.diagonal() << pos_var, pos_var, pos_var, pos_var,
                     vel_var, vel_var, vel_var, vel_var;

    computeWeights();
}

void UnscentedKalmanFilter::computeWeights() {
    Wm_(0) = LAMBDA / SCALE;
    Wc_(0) = (LAMBDA / SCALE) + (1.0 - ALPHA * ALPHA + BETA);

    const double w = 1.0 / (2.0 * SCALE);
    Wm_.tail<2 * N_X>().setConstant(w);
    Wc_.tail<2 * N_X>().setConstant(w);
}

void UnscentedKalmanFilter::generateSigmaPoints() {
    // Ensure strict symmetry before Cholesky factorization
    Mat8 scaled_P = (0.5 * SCALE) * (P_ + P_.transpose());

    Eigen::LLT<Mat8> llt(scaled_P);
    if (llt.info() != Eigen::Success) {
        // Minimal diagonal regularization fallback if numerical drift occurs
        scaled_P.diagonal().array() += 1e-12;
        llt.compute(scaled_P);
    }

    const Mat8 A = llt.matrixL();

    Xsig_.col(0) = x_;
    for (int i = 0; i < N_X; ++i) {
        Xsig_.col(i + 1)       = x_ + A.col(i);
        Xsig_.col(i + 1 + N_X) = x_ - A.col(i);
    }
}

void UnscentedKalmanFilter::predict(const Eigen::Vector4d& u) {
    // 1. Generate 17 deterministic sigma points around (x_, P_)
    generateSigmaPoints();

    // 2. Propagate each sigma point through Euler integration:
    //      q_next  = q  + dq * dt
    //      dq_next = dq + u  * dt
    const Eigen::Vector4d u_dt = u * dt_;
    for (int i = 0; i < N_SIG; ++i) {
        const auto q  = Xsig_.block<4, 1>(0, i);
        const auto dq = Xsig_.block<4, 1>(4, i);
        Xsig_pred_.block<4, 1>(0, i) = q + dq * dt_;
        Xsig_pred_.block<4, 1>(4, i) = dq + u_dt;
    }

    // 3. Predicted state mean
    x_.noalias() = Xsig_pred_ * Wm_;

    // 4. Predicted state covariance
    P_ = Q_;
    for (int i = 0; i < N_SIG; ++i) {
        const Vec8 x_diff = Xsig_pred_.col(i) - x_;
        P_.noalias() += Wc_(i) * (x_diff * x_diff.transpose());
    }
}

std::pair<Eigen::Vector4d, Eigen::Vector4d> UnscentedKalmanFilter::update(const Vec8& z) {
    // Sensors directly measure full state (H = I_8), so Zsig == Xsig_pred_ and z_prior == x_.
    // Consequently, the weighted sigma-point scatter equals both T and (S - R_).
    const Vec8 z_prior = x_;

    Mat8 T = Mat8::Zero();
    for (int i = 0; i < N_SIG; ++i) {
        const Vec8 diff = Xsig_pred_.col(i) - z_prior;
        T.noalias() += Wc_(i) * (diff * diff.transpose());
    }

    const Mat8 S = R_ + T;

    // Kalman gain K = T * S^{-1}, solved via SPD LDLT instead of explicit inverse:
    //   S * K^T = T^T  =>  K = (S^{-1} * T^T)^T
    const Eigen::LDLT<Mat8> S_ldlt(S);
    const Mat8 K = S_ldlt.solve(T.transpose()).transpose();

    // State mean & covariance update
    x_.noalias() += K * (z - z_prior);
    P_.noalias() -= K * S * K.transpose();
    P_ = 0.5 * (P_ + P_.transpose());

    return {x_.head<4>(), x_.tail<4>()};
}
