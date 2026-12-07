#include "nmpc_controller.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <type_traits>
#include <vector>

static_assert(std::is_same_v<OSQPFloat, double>,
              "NMPCController assumes double-precision OSQP (OSQPFloat == double)");

NMPCController::NMPCController(double dt, int horizon, int max_iter)
    : dt_(dt),
      N_(horizon),
      max_iter_(max_iter),
      n_vars_(8 * (horizon + 1) + 4 * horizon),
      n_constraints_(8 + 8 * horizon + 4 * horizon),
      A_(n_constraints_, n_vars_),
      P_(n_vars_, n_vars_),
      c_(VecOSQP::Zero(n_vars_)),
      l_(VecOSQP::Zero(n_constraints_)),
      u_(VecOSQP::Zero(n_constraints_)),
      X_lin_(8, horizon + 1),
      prev_X_(8, horizon + 1),
      prev_U_(4, horizon),
      z_warm_(VecOSQP::Zero(n_vars_)),
      y_warm_(VecOSQP::Zero(n_constraints_)),
      prev_y_(VecOSQP::Zero(n_constraints_)) {
    buildConstraintMatrix();
    initCostMatrixPattern();
    initSolver();
}

NMPCController::~NMPCController() {
    if (solver_ != nullptr) {
        osqp_cleanup(solver_);
        solver_ = nullptr;
    }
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

void NMPCController::initCostMatrixPattern() {
    // Build the exact upper-triangular CSC sparsity pattern of P_ once so that
    // updateCostMatrices() writes directly into P_.valuePtr() with zero allocations.
    //
    // Value buffer layout (total nnz = 18 * N_ + 10):
    //   k = 0..N-1:
    //     [14*k .. 14*k + 9]     : upper triangle of 4x4 H_q block (column-major)
    //     [14*k + 10 .. 14*k+13] : 4 diagonal entries for dq_k (constant 2*W_VELOCITY)
    //   k = N:
    //     [14*N .. 14*N + 9]     : upper triangle of 4x4 terminal H_q block
    //     (cols 8*N+4 .. 8*N+7 for dq_N have 0 nonzeros)
    //   controls u_0..u_{N-1}:
    //     [14*N + 10 .. 18*N + 9]: 4*N diagonal entries for u_k
    const int u_offset        = 8 * (N_ + 1);
    const double dq_hess_diag = 2.0 * W_VELOCITY;
    const double u_hess_diag  = 2.0 * W_CONTROL;

    Eigen::Matrix<OSQPInt, Eigen::Dynamic, 1> col_nnz =
        Eigen::Matrix<OSQPInt, Eigen::Dynamic, 1>::Zero(n_vars_);

    for (int k = 0; k < N_; ++k) {
        const int col_q  = 8 * k;
        const int col_dq = col_q + 4;
        for (int c = 0; c < 4; ++c) {
            col_nnz(col_q + c)  = c + 1;
            col_nnz(col_dq + c) = 1;
        }
    }
    for (int c = 0; c < 4; ++c) {
        col_nnz(8 * N_ + c) = c + 1;
    }
    for (int i = 0; i < 4 * N_; ++i) {
        col_nnz(u_offset + i) = 1;
    }

    P_.reserve(col_nnz);

    for (int k = 0; k < N_; ++k) {
        const int col_q  = 8 * k;
        const int col_dq = col_q + 4;
        for (int col = 0; col < 4; ++col) {
            for (int row = 0; row <= col; ++row) {
                // Positive diagonal placeholder keeps initial P_ PSD for osqp_setup
                P_.insert(col_q + row, col_q + col) = (row == col) ? 1.0 : 0.0;
            }
        }
        for (int j = 0; j < 4; ++j) {
            P_.insert(col_dq + j, col_dq + j) = dq_hess_diag;
        }
    }

    {
        const int col_qN = 8 * N_;
        for (int col = 0; col < 4; ++col) {
            for (int row = 0; row <= col; ++row) {
                P_.insert(col_qN + row, col_qN + col) = (row == col) ? 1.0 : 0.0;
            }
        }
    }

    for (int i = 0; i < 4 * N_; ++i) {
        P_.insert(u_offset + i, u_offset + i) = u_hess_diag;
    }

    P_.makeCompressed();
}

void NMPCController::initSolver() {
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

    OSQPSettings settings;
    osqp_set_default_settings(&settings);
    settings.verbose           = 0;
    settings.warm_starting     = 1;
    settings.polishing         = 0;
    // Disable per-tick Ruiz re-scaling so osqp_update_data_mat only updates P
    // in the KKT matrix and shifted warm-starts aren't distorted by changing scale factors;
    // default adaptive_rho + rho_is_vec handles conditioning automatically.
    settings.scaling           = 0;
    settings.eps_abs           = 1e-3;
    settings.eps_rel           = 1e-3;
    settings.max_iter          = static_cast<OSQPInt>(max_iter_);
    settings.check_termination = 5;

    OSQPInt exitflag = osqp_setup(
        &solver_, &P_csc, c_.data(), &A_csc, l_.data(), u_.data(),
        static_cast<OSQPInt>(n_constraints_),
        static_cast<OSQPInt>(n_vars_),
        &settings
    );

    if (exitflag != 0 && solver_ != nullptr) {
        osqp_cleanup(solver_);
        solver_ = nullptr;
    }
}

void NMPCController::updateCostMatrices(
    const Eigen::Vector3d& target_pos,
    double kstiff_est
) {
    OSQPFloat* const Px = P_.valuePtr();
    OSQPFloat* const cx = c_.data();

    const double stiffness_ratio = std::max(kstiff_est / KSTIFF_NOMINAL, 0.05);
    const double u_hess_diag     = 2.0 * W_CONTROL / (stiffness_ratio * stiffness_ratio);
    constexpr double two_w_stage = 2.0 * W_TRACK_STAGE;
    constexpr double two_w_term  = 2.0 * W_TRACK_TERMINAL;

    Eigen::Vector3d p_bar;
    Eigen::Matrix<double, 3, 4> J;

    // Stage costs: k = 0 .. N-1 (dq_k diagonal entries are constant and untouched)
    for (int k = 0; k < N_; ++k) {
        const Eigen::Vector4d q_bar = X_lin_.block<4, 1>(0, k);
        kin_.forwardKinematicsAndJacobian(q_bar, p_bar, J);

        // Linearized tracking residual: p(q) - target ~= J*q + r
        const Eigen::Vector3d err_bar = p_bar - target_pos;
        const Eigen::Vector3d r       = err_bar - J * q_bar;

        // Dynamic posture weighting evaluated at p_bar (frozen for this RTI step)
        const double dist_to_target   = std::sqrt(err_bar.squaredNorm() + 1e-4);
        const double dist_ratio       = std::tanh(dist_to_target / MAX_DIST);
        const double distal_penalty   = 0.05 + 0.95 * dist_ratio;
        const double shoulder_penalty = 0.5  - 0.49 * dist_ratio;

        // Write upper triangle of 2*w_track*(J^T J) + 2*diag(w_posture) in-place
        OSQPFloat* const p_blk = Px + 14 * k;
        p_blk[0] = two_w_stage * J.col(0).squaredNorm() + 0.02;
        p_blk[1] = two_w_stage * J.col(0).dot(J.col(1));
        p_blk[2] = two_w_stage * J.col(1).squaredNorm() + 2.0 * shoulder_penalty;
        p_blk[3] = two_w_stage * J.col(0).dot(J.col(2));
        p_blk[4] = two_w_stage * J.col(1).dot(J.col(2));
        p_blk[5] = two_w_stage * J.col(2).squaredNorm() + 2.0 * distal_penalty;
        p_blk[6] = two_w_stage * J.col(0).dot(J.col(3));
        p_blk[7] = two_w_stage * J.col(1).dot(J.col(3));
        p_blk[8] = two_w_stage * J.col(2).dot(J.col(3));
        p_blk[9] = two_w_stage * J.col(3).squaredNorm() + 2.0 * distal_penalty;

        // Gradient for q_k: 2*w_track * J^T * r (dq_k and u_k slots stay 0)
        Eigen::Map<Eigen::Vector4d>(cx + 8 * k) = two_w_stage * (J.transpose() * r);
    }

    // Terminal cost: k = N
    {
        const Eigen::Vector4d q_bar = X_lin_.block<4, 1>(0, N_);
        kin_.forwardKinematicsAndJacobian(q_bar, p_bar, J);

        const Eigen::Vector3d r = (p_bar - target_pos) - J * q_bar;

        OSQPFloat* const p_blk = Px + 14 * N_;
        p_blk[0] = two_w_term * J.col(0).squaredNorm();
        p_blk[1] = two_w_term * J.col(0).dot(J.col(1));
        p_blk[2] = two_w_term * J.col(1).squaredNorm();
        p_blk[3] = two_w_term * J.col(0).dot(J.col(2));
        p_blk[4] = two_w_term * J.col(1).dot(J.col(2));
        p_blk[5] = two_w_term * J.col(2).squaredNorm();
        p_blk[6] = two_w_term * J.col(0).dot(J.col(3));
        p_blk[7] = two_w_term * J.col(1).dot(J.col(3));
        p_blk[8] = two_w_term * J.col(2).dot(J.col(3));
        p_blk[9] = two_w_term * J.col(3).squaredNorm();

        Eigen::Map<Eigen::Vector4d>(cx + 8 * N_) = two_w_term * (J.transpose() * r);
    }

    // Control diagonal Hessian entries (contiguous 4*N block at end of P_.valuePtr())
    std::fill_n(Px + 14 * N_ + 10, 4 * N_, static_cast<OSQPFloat>(u_hess_diag));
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
    if (solver_ == nullptr) {
        return computeFallbackPD(q_curr, dq_curr);
    }

    // 1. Update initial-state equality bounds (rows 0..7)
    l_.segment<4>(0) = q_curr;
    l_.segment<4>(4) = dq_curr;
    u_.segment<4>(0) = q_curr;
    u_.segment<4>(4) = dq_curr;

    // 2. Build linearization trajectory X_lin_ (shifted warm-start or current state)
    const int u_offset = 8 * (N_ + 1);
    if (has_warm_start_) {
        X_lin_.leftCols(N_) = prev_X_.rightCols(N_);
        X_lin_.col(N_)      = prev_X_.col(N_);

        // Time-shifted primal warm-start for OSQP: [X_lin_; shifted prev_U_]
        std::memcpy(z_warm_.data(), X_lin_.data(), static_cast<std::size_t>(u_offset) * sizeof(OSQPFloat));
        for (int k = 0; k < N_ - 1; ++k) {
            z_warm_.segment<4>(u_offset + 4 * k) = prev_U_.col(k + 1);
        }
        z_warm_.segment<4>(u_offset + 4 * (N_ - 1)) = prev_U_.col(N_ - 1);

        // Time-shifted dual warm-start for OSQP
        y_warm_.segment<8>(0) = prev_y_.segment<8>(0);
        if (N_ > 1) {
            y_warm_.segment(8, 8 * (N_ - 1)) = prev_y_.segment(16, 8 * (N_ - 1));
        }
        y_warm_.segment<8>(8 + 8 * (N_ - 1)) = prev_y_.segment<8>(8 + 8 * (N_ - 1));

        const int bound_offset = 8 + 8 * N_;
        if (N_ > 1) {
            y_warm_.segment(bound_offset, 4 * (N_ - 1)) = prev_y_.segment(bound_offset + 4, 4 * (N_ - 1));
        }
        y_warm_.segment<4>(bound_offset + 4 * (N_ - 1)) = prev_y_.segment<4>(bound_offset + 4 * (N_ - 1));
    } else {
        Eigen::Matrix<double, 8, 1> x0;
        x0 << q_curr, dq_curr;
        X_lin_.colwise() = x0;
    }

    // 3. Linearize cost in-place into P_ and c_
    updateCostMatrices(target_pos, kstiff_est);

    // 4. Push updated P (values only, A is constant), c, l, u to persistent OSQP solver
    OSQPInt err_mat = osqp_update_data_mat(
        solver_,
        P_.valuePtr(), nullptr, static_cast<OSQPInt>(P_.nonZeros()),
        nullptr,       nullptr, 0
    );
    OSQPInt err_vec = osqp_update_data_vec(solver_, c_.data(), l_.data(), u_.data());

    if (err_mat != 0 || err_vec != 0) {
        osqp_cold_start(solver_);
        has_warm_start_ = false;
        return computeFallbackPD(q_curr, dq_curr);
    }

    if (has_warm_start_) {
        osqp_warm_start(solver_, z_warm_.data(), y_warm_.data());
    }

    // 5. Solve QP
    osqp_solve(solver_);

    const OSQPInt status = solver_->info->status_val;
    last_iter_ = static_cast<int>(solver_->info->iter);
    if (status == OSQP_SOLVED || status == OSQP_SOLVED_INACCURATE) {
        const OSQPFloat* const z_sol = solver_->solution->x;

        // Direct memcpy unpack into column-major prev_X_ (8 x N+1) and prev_U_ (4 x N)
        std::memcpy(prev_X_.data(), z_sol, static_cast<std::size_t>(u_offset) * sizeof(OSQPFloat));
        std::memcpy(prev_U_.data(), z_sol + u_offset, static_cast<std::size_t>(4 * N_) * sizeof(OSQPFloat));
        std::memcpy(prev_y_.data(), solver_->solution->y, static_cast<std::size_t>(n_constraints_) * sizeof(OSQPFloat));

        has_warm_start_ = true;
        last_solved_    = true;
        return prev_U_.col(0);
    }

    // Reset solver state on failure so corrupted iterates don't poison the next tick
    osqp_cold_start(solver_);
    has_warm_start_ = false;
    last_solved_    = false;
    return computeFallbackPD(q_curr, dq_curr);
}