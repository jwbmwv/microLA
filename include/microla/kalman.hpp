// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

/// @file kalman.hpp
/// @brief Standard Kalman filter implementation for embedded systems
/// @details Header-only Kalman filter with compile-time dimensions for optimal performance

#pragma once

#ifndef MICROLA_KALMAN_HPP
#define MICROLA_KALMAN_HPP

#include <numeric>

#include "matrix.hpp"
#include "vector.hpp"
#include "compiler_features.hpp"

namespace microla
{

/// @brief Standard Kalman filter for linear systems
/// @tparam T Numeric type (typically float or double)
/// @tparam StateDim Number of state variables.
/// @tparam MeasDim Number of measurements.
/// @details Implements the optimal recursive estimator for linear Gaussian systems.
///          Uses Joseph form covariance update for numerical stability.
///          All dimensions known at compile time for zero-overhead abstractions.
template<typename T = float, std::size_t StateDim = 2, std::size_t MeasDim = 1>
class KalmanFilter
{
public:
    using StateVec       = Vec<T, StateDim>;
    using MeasVec        = Vec<T, MeasDim>;
    using StateMat       = Mat<T, StateDim, StateDim>;
    using MeasMat        = Mat<T, MeasDim, MeasDim>;
    using MeasToStateMat = Mat<T, MeasDim, StateDim>;
    using StateToMeasMat = Mat<T, StateDim, MeasDim>;

private:
    StateVec       x;  ///< State estimate vector
    StateMat       P;  ///< State covariance matrix
    StateMat       F;  ///< State transition matrix
    MeasToStateMat H;  ///< Measurement matrix (maps state to measurement)
    StateMat       Q;  ///< Process noise covariance
    MeasMat        R;  ///< Measurement noise covariance

public:
    /// @brief Default constructor with identity initialization
    KalmanFilter() noexcept
        : x(), P(StateMat::identity()), F(StateMat::identity()), H(), Q(StateMat::identity() * T(0.01)),
          R(MeasMat::identity() * T(0.1))
    {
    }

    /// @brief Constructor with custom noise covariances
    /// @param process_noise Process noise covariance (Q)
    /// @param measurement_noise Measurement noise covariance (R)
    KalmanFilter(const StateMat& process_noise, const MeasMat& measurement_noise) noexcept
        : x(), P(StateMat::identity()), F(StateMat::identity()), H(), Q(process_noise), R(measurement_noise)
    {
    }

    /// @brief Prediction step (time update)
    /// @details Propagates state and covariance forward in time:
    ///          x̂ₖ|ₖ₋₁ = F * x̂ₖ₋₁|ₖ₋₁
    ///          Pₖ|ₖ₋₁ = F * Pₖ₋₁|ₖ₋₁ * F^T + Q
    void predict() noexcept
    {
        if (!x.is_finite() || !P.is_finite() || !F.is_finite() || !Q.is_finite())
        {
            return;
        }
        const StateVec predicted_state      = F * x;
        const StateMat predicted_covariance = (F * P).multiply_transpose(F) + Q;
        if (predicted_state.is_finite() && predicted_covariance.is_finite())
        {
            x = predicted_state;
            P = predicted_covariance;
        }
    }

    /// @brief Prediction step with control input
    /// @tparam CtrlDim Number of control inputs.
    /// @param u Control input vector
    /// @param B Control matrix (maps control to state)
    /// @details Extended prediction: x̂ₖ|ₖ₋₁ = F * x̂ₖ₋₁|ₖ₋₁ + B * u
    template<std::size_t CtrlDim>
    void predict(const Vec<T, CtrlDim>& u, const Mat<T, StateDim, CtrlDim>& B) noexcept
    {
        if (!x.is_finite() || !P.is_finite() || !F.is_finite() || !Q.is_finite() || !u.is_finite() || !B.is_finite())
        {
            return;
        }
        const StateVec predicted_state      = F * x + B * u;
        const StateMat predicted_covariance = (F * P).multiply_transpose(F) + Q;
        if (predicted_state.is_finite() && predicted_covariance.is_finite())
        {
            x = predicted_state;
            P = predicted_covariance;
        }
    }

    /// @brief Update step (measurement update) with innovation validation
    /// @param z Measurement vector
    /// @return True if update was applied, false if measurement rejected
    /// @retval true Finite corrected state and Joseph covariance were committed.
    /// @retval false Invalid data, failed innovation solve, or non-finite results; estimates are unchanged.
    /// @details Incorporates measurement to refine state estimate:
    ///          yₖ = z - H * x̂ₖ|ₖ₋₁ (innovation)
    ///          Sₖ = H * Pₖ|ₖ₋₁ * H^T + R (innovation covariance)
    ///          Kₖ = Pₖ|ₖ₋₁ * H^T * Sₖ⁻¹ (Kalman gain)
    ///          x̂ₖ|ₖ = x̂ₖ|ₖ₋₁ + Kₖ * yₖ
    ///          Pₖ|ₖ = (I - Kₖ * H) * Pₖ|ₖ₋₁ * (I - Kₖ * H)^T + Kₖ * R * Kₖ^T (Joseph form)
    auto update(const MeasVec& z) noexcept -> bool
    {
        if (!z.is_finite() || !x.is_finite() || !P.is_finite() || !H.is_finite() || !R.is_finite())
        {
            return false;
        }
        // Innovation (measurement residual): y = z - H * x
        MeasVec y = z - H * x;

        // Solve K * S = P * H^T without multiplying by a rounded inverse.
        StateToMeasMat                  k = P.multiply_transpose(H);
        detail::RightSolver<T, MeasDim> solver;
        if (!solver.factor_checked(H * k + R) || !solver.solve_right(k))
        {
            return false;
        }

        // Update state estimate: x = x + K * y
        const StateVec next_state = x + k * y;

        // Update covariance using Joseph form for numerical stability
        // P = (I - K*H) * P * (I - K*H)^T + K * R * K^T
        StateMat i               = StateMat::identity();
        StateMat ikh             = i - k * H;
        StateMat next_covariance = (ikh * P).multiply_transpose(ikh) + (k * R).multiply_transpose(k);

        // Enforce covariance symmetry
        // Symmetrize: P = (P + P^T) / 2
        for (std::size_t row = 0; row < StateDim; ++row)
        {
            for (std::size_t col = row + 1; col < StateDim; ++col)
            {
                const T mean              = std::midpoint(next_covariance(row, col), next_covariance(col, row));
                next_covariance(row, col) = mean;
                next_covariance(col, row) = mean;
            }
        }
        if (!next_state.is_finite() || !next_covariance.is_finite())
        {
            return false;
        }
        x = next_state;
        P = next_covariance;

        return true;
    }

    /// @brief Simplified update without Joseph form (faster but less stable)
    /// @param z Measurement vector
    /// @return Whether the corrected state and covariance were committed.
    /// @retval true The update produced finite state and covariance.
    /// @retval false Invalid data, failed innovation solve, or non-finite results; estimates are unchanged.
    /// @details Uses simplified covariance update: P = (I - K*H) * P
    ///          Faster but may lose positive definiteness in extreme cases
    auto update_simple(const MeasVec& z) noexcept -> bool
    {
        if (!z.is_finite() || !x.is_finite() || !P.is_finite() || !H.is_finite() || !R.is_finite())
        {
            return false;
        }
        MeasVec                         y = z - H * x;
        StateToMeasMat                  k = P.multiply_transpose(H);
        detail::RightSolver<T, MeasDim> solver;
        if (!solver.factor_checked(H * k + R) || !solver.solve_right(k))
        {
            return false;
        }
        const StateVec next_state = x + k * y;

        // Simplified covariance update
        StateMat       i               = StateMat::identity();
        const StateMat next_covariance = (i - k * H) * P;
        if (!next_state.is_finite() || !next_covariance.is_finite())
        {
            return false;
        }
        x = next_state;
        P = next_covariance;

        return true;
    }

    // ==================== Accessors ====================

    /// @brief Get current state estimate
    /// @return Const reference to the stored state estimate.
    [[nodiscard]] auto get_state() const noexcept -> const StateVec& { return x; }

    /// @brief Get current covariance estimate
    /// @return Const reference to the stored state covariance.
    [[nodiscard]] auto get_covariance() const noexcept -> const StateMat& { return P; }

    /// @brief Get specific state variable
    /// @param index State component index, less than StateDim.
    /// @return Value of the selected state component.
    [[nodiscard]] auto get_state(std::size_t index) const noexcept -> T
    {
#ifdef MICROLA_DEBUG
        assert(index < StateDim && "State index out of bounds");
#endif
        return x[index];
    }

    /// @brief Get state variance for specific variable
    /// @param index State component index, less than StateDim.
    /// @return Corresponding covariance diagonal entry.
    [[nodiscard]] auto get_variance(std::size_t index) const noexcept -> T
    {
#ifdef MICROLA_DEBUG
        assert(index < StateDim && "Variance index out of bounds");
#endif
        return P(index, index);
    }

    /// @brief Get state standard deviation
    /// @param index State component index, less than StateDim.
    /// @return Square root of the selected variance; negative variance produces NaN.
    [[nodiscard]] auto get_std_dev(std::size_t index) const noexcept -> T
    {
#ifdef MICROLA_DEBUG
        assert(index < StateDim && "Standard deviation index out of bounds");
#endif
        return std::sqrt(P(index, index));
    }

    // ==================== Setters ====================

    /// @brief Set state estimate
    /// @param state State vector to store without validation.
    void set_state(const StateVec& state) noexcept { x = state; }

    /// @brief Set covariance matrix
    /// @param covariance State covariance to store without validation.
    void set_covariance(const StateMat& covariance) noexcept { P = covariance; }

    /// @brief Set state transition matrix
    /// @param F_in Linear state-transition matrix.
    void set_state_transition(const StateMat& F_in) noexcept { F = F_in; }

    /// @brief Set measurement matrix
    /// @param H_in Matrix mapping state components to measurements.
    void set_measurement_matrix(const MeasToStateMat& H_in) noexcept { H = H_in; }

    /// @brief Set process noise covariance
    /// @param Q_in Additive process-noise covariance per prediction.
    void set_process_noise(const StateMat& Q_in) noexcept { Q = Q_in; }

    /// @brief Set measurement noise covariance
    /// @param R_in Measurement-noise covariance.
    void set_measurement_noise(const MeasMat& R_in) noexcept { R = R_in; }

    // ==================== Matrix Accessors (for advanced users) ====================

    /// @brief Get state transition matrix
    /// @return Const reference to the stored transition matrix F.
    [[nodiscard]] auto get_f() const noexcept -> const StateMat& { return F; }

    /// @brief Get measurement matrix
    /// @return Const reference to the stored measurement matrix H.
    [[nodiscard]] auto get_h() const noexcept -> const MeasToStateMat& { return H; }

    /// @brief Get process noise covariance
    /// @return Const reference to the stored process-noise covariance Q.
    [[nodiscard]] auto get_q() const noexcept -> const StateMat& { return Q; }

    /// @brief Get measurement noise covariance
    /// @return Const reference to the stored measurement-noise covariance R.
    [[nodiscard]] auto get_r() const noexcept -> const MeasMat& { return R; }

    // ==================== Utility Methods ====================

    /// @brief Reset filter to initial state
    void reset() noexcept
    {
        x = StateVec();
        P = StateMat::identity();
    }

    /// @brief Reset with specific initial state and covariance
    /// @param x0 Initial state estimate.
    /// @param P0 Initial state covariance; model and noise settings are retained.
    void reset(const StateVec& x0, const StateMat& P0) noexcept
    {
        x = x0;
        P = P0;
    }

    /// @brief Compute innovation (measurement residual)
    /// @param z Measurement vector.
    /// @return Residual z - H * x, without changing the filter.
    [[nodiscard]] auto compute_innovation(const MeasVec& z) const noexcept -> MeasVec { return z - H * x; }

    /// @brief Compute innovation covariance
    /// @return H * P.multiply_transpose(H) + R, without changing the filter.
    [[nodiscard]] auto compute_innovation_covariance() const noexcept -> MeasMat
    {
        return H * (P.multiply_transpose(H)) + R;
    }

    /// @brief Compute normalized innovation squared (NIS) for measurement validation
    /// @param z Measurement vector to evaluate.
    /// @return Nonnegative NIS, or infinity for invalid data, failed innovation solve, or invalid results.
    /// @details NIS follows chi-squared distribution with MEAS_DIM degrees of freedom.
    ///          Use for outlier detection: if NIS > threshold, reject measurement.
    [[nodiscard]] auto compute_nis(const MeasVec& z) const noexcept -> T
    {
        if (!z.is_finite() || !x.is_finite() || !P.is_finite() || !H.is_finite() || !R.is_finite())
        {
            return std::numeric_limits<T>::infinity();
        }
        const MeasVec                   y = compute_innovation(z);
        detail::RightSolver<T, MeasDim> solver;
        if (!y.is_finite() || !solver.factor_checked(compute_innovation_covariance()))
        {
            return std::numeric_limits<T>::infinity();
        }
        return solver.normalized_innovation_squared(y);
    }
};

// ==================== Type Aliases for Common Use Cases ====================

/// @brief 1D position tracking (position only)
/// @tparam T Floating-point type for state and covariance calculations.
template<typename T = float>
using KalmanFilter1D = KalmanFilter<T, 1, 1>;

/// @brief 2D position + velocity tracking (constant velocity model)
/// @tparam T Floating-point type for state and covariance calculations.
template<typename T = float>
using KalmanFilter2D = KalmanFilter<T, 2, 1>;

/// @brief 4D position + velocity in 2D space
/// @tparam T Floating-point type for state and covariance calculations.
template<typename T = float>
using KalmanFilter4D = KalmanFilter<T, 4, 2>;

/// @brief 6D position + velocity in 3D space
/// @tparam T Floating-point type for state and covariance calculations.
template<typename T = float>
using KalmanFilter6D = KalmanFilter<T, 6, 3>;

}  // namespace microla

#endif  // MICROLA_KALMAN_HPP
