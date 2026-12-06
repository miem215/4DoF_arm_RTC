#include "nmpc_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <vector>

NMPCController::NMPCController(double dt, int horizon)
    : dt_(dt),
      N_(horizon),
      n_vars_(8 * (horizon + 1) + 4 * horizon),
      n_constraints_(8 + 8 * horizon + 4 * horizon),
      A_(n_constraints_, n_vars_),
      P_(n_vars_, n_vars_),
      c_(Eigen::Matrix<OSQPFloat, Eigen::Dynamic, 1>::Zero(n_vars_)),
      l_(Eigen::Matrix<OSQPFloat, Eigen::Dynamic, 1>::Zero(n_constraints_)),
      u_(Eigen::Matrix<OSQPFloat, Eigen::Dynamic, 1>::Zero(n_constraints_)),
      prev_X_(8, horizon + 1),
      prev_U_(4, horizon) {
    buildConstraintMatrix();
}

void NMPCController::buildConstraintMatrix() {
    std::vector<Triplet> triplets;
    triplets.reserve(8 + 20 * N_ + 4 * N_);

    // Block 1: Initial state equality (rows 0..7) -> I_8 * x_0 = x_curr
    for (int i = 0; i < 8; ++i) {
        triplets.emplace_back(i, i, 1.0);
    }

    // Block 2: Dynamics equalities (rows 8 .. 8 + 8*N - 1)
    //   q_{k+1}  - q_k  - dt * dq_k = 0
    //   dq_{k+1} - dq_k - dt * u_k  = 0
    const int u_offset = 8 * (N_ + 1);
    for (int k = 0; k < N_; ++k) {
        const int row_q  = 8 + 8 * k;
        const int row_dq = row_q + 4;
        const int col_xk = 8 * k;
        const int col_x1 = 8 * (k + 1);
        const int col_uk = u_offset + 4 * k;

        for (int j = 0; j < 4; ++j) {
            // Position integration
            triplets.emplace_back(row_q + j, col_xk + j,     -1.0);
            triplets.emplace_back(row_q + j, col_xk + 4 + j, -dt_);
            triplets.emplace_back(row_q + j, col_x1 + j,      1.0);

            // Velocity integration
            triplets.emplace_back(row_dq + j, col_xk + 4 + j, -1.0);
            triplets.emplace_back(row_dq + j, col_x1 + 4 + j,  1.0);
            triplets.emplace_back(row_dq + j, col_uk + j,     -dt_);
        }
    }

    // Block 3: Joint position bounds (rows 8 + 8*N .. n_constraints_ - 1)
    //   -3.14 <= q_k <= 3.14 for k = 0 .. N-1
    const int bound_row_offset = 8 + 8 * N_;
    for (int k = 0; k < N_; ++k) {
        const int row_base = bound_row_offset + 4 * k;
        const int col_qk   = 8 * k;
        for (int j = 0; j < 4; ++j) {
            triplets.emplace_back(row_base + j, col_qk + j, 1.0);
            l_(row_base + j) = -Q_BOUND;
            u_(row_base + j) =  Q_BOUND;
        }
    }

    A_.setFromTriplets(triplets.begin(), triplets.end());
    A_.makeCompressed();
}

void NMPCController::buildCostMatrices(
    const Eigen::MatrixXd& X_lin,
    const Eigen::Vector3d& target_pos,
    double kstiff_est
) {
    c_.setZero();
    std::vector<Triplet> P_triplets;
    // Upper-triangular 4x4 has 10 entries per stage + 4 dq + 4 u
    P_triplets.reserve(10 * (N_ + 1) + 8 * N_);

    const double stiffness_ratio = std::max(kstiff_est / KSTIFF_NOMINAL, 0.05);
    const double u_hess_diag     = 2.0 * W_CONTROL / (stiffness_ratio * stiffness_ratio);
    const double dq_hess_diag    = 2.0 * W_VELOCITY;
    const int u_offset           = 8 * (N_ + 1);

    // Stage costs: k = 0 .. N-1
    for (int k = 0; k < N_; ++k) {
        const Eigen::Vector4d q_bar = X_lin.block<4, 1>(0, k);
        const Eigen::Vector3d p_bar = kin_.forwardKinematics(q_bar);
        const Eigen::Matrix<double, 3, 4> J = kin_.computeJacobian(q_bar);

        // Linearized tracking residual: p(q) - target ~= J*q + r
        const Eigen::Vector3d err_bar = p_bar - target_pos;
        const Eigen::Vector3d r = err_bar - J * q_bar;

        // Dynamic posture weighting evaluated at p_bar (frozen for this RTI step)
        const double dist_to_target   = std::sqrt(err_bar.squaredNorm() + 1e-4);
        const double dist_ratio       = std::tanh(dist_to_target / MAX_DIST);
        const double distal_penalty   = 0.05 + 0.95 * dist_ratio;
        const double shoulder_penalty = 0.5  - 0.49 * dist_ratio;

        Eigen::Vector4d w_posture(0.01, shoulder_penalty, distal_penalty, distal_penalty);

        // 4x4 Hessian block for q_k: 2*w_track*(J^T J) + 2*W_posture
        Eigen::Matrix4d H_q = (2.0 * W_TRACK_STAGE) * (J.transpose() * J);
        H_q.diagonal() += 2.0 * w_posture;

        const int col_q  = 8 * k;
        const int col_dq = col_q + 4;
        const int col_u  = u_offset + 4 * k;

        // OSQP requires ONLY the upper triangle of P (row <= col)
        for (int col = 0; col < 4; ++col) {
            for (int row = 0; row <= col; ++row) {
                P_triplets.emplace_back(col_q + row, col_q + col, H_q(row, col));
            }
        }

        // Gradient for q_k: 2*w_track * J^T * r
        c_.segment<4>(col_q) = (2.0 * W_TRACK_STAGE) * (J.transpose() * r);

        // Velocity & control diagonal Hessian entries
        for (int j = 0; j < 4; ++j) {
            P_triplets.emplace_back(col_dq + j, col_dq + j, dq_hess_diag);
            P_triplets.emplace_back(col_u  + j, col_u  + j, u_hess_diag);
        }
    }

    // Terminal cost: k = N
    {
        const Eigen::Vector4d q_bar = X_lin.block<4, 1>(0, N_);
        const Eigen::Vector3d p_bar = kin_.forwardKinematics(q_bar);
        const Eigen::Matrix<double, 3, 4> J = kin_.computeJacobian(q_bar);

        const Eigen::Vector3d r = (p_bar - target_pos) - J * q_bar;
        const Eigen::Matrix4d H_q = (2.0 * W_TRACK_TERMINAL) * (J.transpose() * J);

        const int col_qN = 8 * N_;
        for (int col = 0; col < 4; ++col) {
            for (int row = 0; row <= col; ++row) {
                P_triplets.emplace_back(col_qN + row, col_qN + col, H_q(row, col));
            }
        }
        c_.segment<4>(col_qN) = (2.0 * W_TRACK_TERMINAL) * (J.transpose() * r);
    }

    P_.setFromTriplets(P_triplets.begin(), P_triplets.end());
    P_.makeCompressed();
}

Eigen::Vector4d NMPCController::computeFallbackPD(
    const Eigen::Vector4d& q_curr,
    const Eigen::Vector4d& dq_curr
) const {
    return 20.0 * (-q_curr) - 5.0 * dq_curr;
}

Eigen::Vector4d NMPCController::solve(
    const Eigen::Vector4d& q_curr,
    const Eigen::Vector4d& dq_curr,
    const Eigen::Vector3d& target_pos,
    double kstiff_est
) {
    // 1. Update initial-state equality bounds (rows 0..7)
    l_.segment<4>(0) = q_curr;
    l_.segment<4>(4) = dq_curr;
    u_.segment<4>(0) = q_curr;
    u_.segment<4>(4) = dq_curr;

    // 2. Build linearization trajectory X_lin (shifted warm-start or current state)
    Eigen::MatrixXd X_lin(8, N_ + 1);
    if (has_warm_start_) {
        X_lin.leftCols(N_) = prev_X_.rightCols(N_);
        X_lin.col(N_)      = prev_X_.col(N_);
    } else {
        Eigen::Matrix<double, 8, 1> x0;
        x0 << q_curr, dq_curr;
        X_lin.colwise() = x0;
    }

    // 3. Linearize cost around X_lin
    buildCostMatrices(X_lin, target_pos, kstiff_est);

    // 4. Wrap Eigen CSC buffers into OSQP v1.0.0 views (zero-copy)
    OSQPCscMatrix P_csc;
    OSQPCscMatrix_set_data(
        &P_csc,
        static_cast<OSQPInt>(n_vars_),
        static_cast<OSQPInt>(n_vars_),
        static_cast<OSQPInt>(P_.nonZeros()),
        P_.valuePtr(),
        P_.innerIndexPtr(),
        P_.outerIndexPtr()
    );

    OSQPCscMatrix A_csc;
    OSQPCscMatrix_set_data(
        &A_csc,
        static_cast<OSQPInt>(n_constraints_),
        static_cast<OSQPInt>(n_vars_),
        static_cast<OSQPInt>(A_.nonZeros()),
        A_.valuePtr(),
        A_.innerIndexPtr(),
        A_.outerIndexPtr()
    );

    OSQPSettings* settings = static_cast<OSQPSettings*>(std::malloc(sizeof(OSQPSettings)));
    osqp_set_default_settings(settings);
    settings->verbose       = 0;
    settings->warm_starting = 1;
    settings->eps_abs       = 1e-3;
    settings->eps_rel       = 1e-3;
    settings->max_iter      = 400;

    OSQPSolver* solver = nullptr;
    OSQPInt exitflag = osqp_setup(
        &solver, &P_csc, c_.data(), &A_csc, l_.data(), u_.data(),
        static_cast<OSQPInt>(n_constraints_),
        static_cast<OSQPInt>(n_vars_),
        settings
    );

    Eigen::Vector4d u0_out = computeFallbackPD(q_curr, dq_curr);

    if (exitflag == 0 && solver != nullptr) {
        osqp_solve(solver);

        const OSQPInt status = solver->info->status_val;
        if (status == OSQP_SOLVED || status == OSQP_SOLVED_INACCURATE) {
            const Eigen::Map<const Eigen::Matrix<OSQPFloat, Eigen::Dynamic, 1>> z_sol(
                solver->solution->x, n_vars_
            );

            // Unpack z_sol into prev_X_ (8 x N+1) and prev_U_ (4 x N)
            for (int k = 0; k <= N_; ++k) {
                prev_X_.col(k) = z_sol.segment<8>(8 * k);
            }
            const int u_offset = 8 * (N_ + 1);
            for (int k = 0; k < N_; ++k) {
                prev_U_.col(k) = z_sol.segment<4>(u_offset + 4 * k);
            }
            has_warm_start_ = true;
            u0_out = prev_U_.col(0);
        }
    }

    if (solver != nullptr) {
        osqp_cleanup(solver);
    }
    std::free(settings);

    return u0_out;
}

NMPCController::~NMPCController() {
    if (solver_ != nullptr) {
        osqp_cleanup(solver_);
    }
}