#pragma once

#include <Eigen/Dense>
#include <utility>

class UnscentedKalmanFilter {
public:
    static constexpr int N_X   = 8;              // State: [q1..q4, dq1..dq4]
    static constexpr int N_Z   = 8;              // Measurement: [enc_pos1..4, enc_vel1..4]
    static constexpr int N_SIG = 2 * N_X + 1;    // 17 Van der Merwe sigma points

    using Vec8    = Eigen::Matrix<double, N_X, 1>;
    using Mat8    = Eigen::Matrix<double, N_X, N_X>;
    using Mat8x17 = Eigen::Matrix<double, N_X, N_SIG>;
    using Vec17   = Eigen::Matrix<double, N_SIG, 1>;

    explicit UnscentedKalmanFilter(double dt = 0.02);

    // Phase 1: Propagate sigma points through rigid-body Euler dynamics
    void predict(const Eigen::Vector4d& u);

    // Phase 2: Correct predicted state with noisy joint encoder measurements
    // Returns {q_est, dq_est}
    std::pair<Eigen::Vector4d, Eigen::Vector4d> update(const Vec8& z);

    const Vec8& state() const { return x_; }
    const Mat8& covariance() const { return P_; }

private:
    // Van der Merwe scaled sigma-point tuning parameters (matching filter.py)
    static constexpr double ALPHA  = 1e-3;
    static constexpr double BETA   = 2.0;
    static constexpr double KAPPA  = 0.0;
    static constexpr double LAMBDA = ALPHA * ALPHA * (N_X + KAPPA) - N_X;
    static constexpr double SCALE  = N_X + LAMBDA; // = ALPHA^2 * (N_X + KAPPA)

    double dt_;

    Vec8 x_;
    Mat8 P_;
    Mat8 Q_;
    Mat8 R_;

    Vec17 Wm_;
    Vec17 Wc_;

    Mat8x17 Xsig_;
    Mat8x17 Xsig_pred_;

    void computeWeights();
    void generateSigmaPoints();
};
