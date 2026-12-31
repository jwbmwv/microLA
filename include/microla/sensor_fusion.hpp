// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

/// @file sensor_fusion.hpp
/// @brief Relative sensor-fusion utilities for angle estimation between two entities
/// @details Provides embedded-friendly orientation estimators for accelerometer-only, 6-axis IMU,
///          and 9-axis IMU entities, plus a relative-angle estimator that can report a selectable
///          scalar output together with drift and quality metadata.

#pragma once

#ifndef MICROLA_SENSOR_FUSION_HPP
#define MICROLA_SENSOR_FUSION_HPP

#include "compiler_features.hpp"
#include "constants.hpp"
#include "matrix.hpp"
#include "quaternion.hpp"
#include "vector.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <type_traits>

namespace microla
{
namespace fusion
{

/// @brief Supported per-entity sensor capability models.
enum class SensorModel
{
    accel_only,
    imu6,
    imu9
};

/// @brief Supported per-entity fusion backends.
enum class FusionBackend
{
    mahony,
    mekf
};

/// @brief Selects which scalar angle should be treated as the primary output.
enum class PrimaryScalarOutput
{
    shortest_3d_angle,
    tilt_angle,
    heading_delta,
    hinge_twist,
    swing_angle,
    roll_delta,
    pitch_delta,
    yaw_delta
};

/// @brief Describes what part of the relative orientation is currently observable.
enum class Observability
{
    none,
    tilt_only,
    heading_with_drift,
    full_3d
};

/// @brief Coarse quality grade for the current estimate.
enum class SolutionQuality
{
    invalid,
    degraded,
    usable,
    nominal
};

/// @brief Status flags reported by entity and relative estimators.
enum class StatusFlag : std::uint32_t
{
    none                    = 0U,
    sample_time_invalid     = 1U << 0,
    gyro_rejected           = 1U << 1,
    accel_rejected          = 1U << 2,
    mag_rejected            = 1U << 3,
    propagation_only        = 1U << 4,
    startup_not_initialized = 1U << 5,
    left_sample_stale       = 1U << 6,
    right_sample_stale      = 1U << 7,
    pair_time_skew_exceeded = 1U << 8,
    heading_unobservable    = 1U << 9,
    drift_exceeds_nominal   = 1U << 10,
    output_not_supported    = 1U << 11,
    calibration_invalid     = 1U << 12,
    configuration_invalid   = 1U << 13,
    /// @brief Accelerometer norm is below the minimum threshold — free-fall, jump flight phase, or sensor dropout.
    freefall_detected = 1U << 14,
    /// @brief Accelerometer norm exceeds the maximum threshold — ground impact, running footstrike, tumbling, or
    /// clipping.
    high_linear_acceleration = 1U << 15,
    /// @brief Gyroscope norm exceeds the saturation threshold — rapid tumbling, aerobatics, or clipped sensor.
    high_rotation_rate = 1U << 16,
    orientation_held   = 1U << 17
};

using StatusFlags = std::uint32_t;

/// @brief Convert a single flag to its underlying mask value.
/// @param flag Status flag to encode.
/// @return Underlying unsigned bit mask.
constexpr auto flag_mask(StatusFlag flag) noexcept -> StatusFlags
{
    return static_cast<StatusFlags>(flag);
}

/// @brief Combine two status flags.
/// @param lhs First flag.
/// @param rhs Second flag.
/// @return Bitwise union of both flag masks.
constexpr auto operator|(StatusFlag lhs, StatusFlag rhs) noexcept -> StatusFlags
{
    return flag_mask(lhs) | flag_mask(rhs);
}

/// @brief Combine an existing mask with an additional flag.
/// @param lhs Existing status mask.
/// @param rhs Flag to add.
/// @return Bitwise union without modifying lhs.
constexpr auto operator|(StatusFlags lhs, StatusFlag rhs) noexcept -> StatusFlags
{
    return lhs | flag_mask(rhs);
}

/// @brief Checks whether a specific flag is present in a mask.
/// @param flags Status mask to inspect.
/// @param flag Flag whose bits are tested.
/// @return Whether any tested bit is set.
/// @retval true The masks have at least one common set bit.
/// @retval false No tested bit is set, including when flag is none.
constexpr auto has_flag(StatusFlags flags, StatusFlag flag) noexcept -> bool
{
    return (flags & flag_mask(flag)) != 0U;
}

/// @brief Adds a flag to a mutable mask.
/// @param flags Mask to update in place.
/// @param flag Flag whose bits are added.
inline void set_flag(StatusFlags& flags, StatusFlag flag) noexcept
{
    flags |= flag_mask(flag);
}

/// @brief Returns true when a float timestamp is old enough to cause millisecond-
///        precision loss (~4.7 hours at 1 ms resolution).
/// @details Single-precision floats have 24 mantissa bits, giving exact integer
///          millisecond representation only up to 2^24 ms ≈ 16 777 s ≈ 4.7 hours.
///          Once `timestamp_s` exceeds this threshold, consecutive samples that
///          differ by 1 ms may produce dt = 0 inside the estimator, silently
///          stalling the fusion loop. Call this predicate periodically and reset
///          the timestamp origin (and call OrientationEstimator::reset()) when
///          it returns true.
/// @param timestamp_s Current timestamp in seconds (float or double).
/// @return true if a float timestamp is at or past the precision cliff.
/// @retval true A float-sized timestamp reaches the 2^24 millisecond threshold.
/// @retval false A float-sized timestamp fails the threshold comparison, or T has a different size.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
constexpr auto timestamp_needs_reset(T timestamp_s) noexcept -> bool
{
    static_assert(std::is_floating_point<T>::value, "timestamp_needs_reset requires a floating-point timestamp type");
    // 2^24 ms ≈ 16 777 s ≈ 4.66 hours — the last timestamp a 32-bit float can
    // represent with exact 1 ms resolution (24 mantissa bits allow exact integer
    // millisecond values up to 2^24).  For double the threshold is 2^53 ms which
    // is cosmological, so the check is meaningful only for float; for double we
    // always return false.
    if constexpr (sizeof(T) == sizeof(float))
    {
        constexpr T k_float_precision_cliff_s = static_cast<T>(1 << 24) / static_cast<T>(1000);  // 16 777.216 s
        return timestamp_s >= k_float_precision_cliff_s;
    }
    return false;
}

/// @brief Accelerometer-only sample.
/// @details `timestamp_s` is in seconds and `accel` is expected in m/s^2 in the sensor frame.
/// @warning When using float for timestamps, precision loss occurs after ~4.7 hours (2^24 ms).
///          For long-running systems, use double or implement timestamp wrapping/resetting.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct AccelSample
{
    T         timestamp_s{};
    Vec<T, 3> accel{};
};

/// @brief 6-axis IMU sample (gyro + accel).
/// @details `timestamp_s` is in seconds, `gyro` is in rad/s, and `accel` is in m/s^2.
/// @warning When using float for timestamps, precision loss occurs after ~4.7 hours (2^24 ms).
///          For long-running systems, use double or implement timestamp wrapping/resetting.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct Imu6Sample
{
    T         timestamp_s{};
    Vec<T, 3> gyro{};
    Vec<T, 3> accel{};
};

/// @brief 9-axis IMU sample (gyro + accel + mag).
/// @details `timestamp_s` is in seconds, `gyro` is in rad/s, `accel` is in m/s^2, and `mag`
///          uses any consistent magnetic-field unit after calibration (for example uT).
/// @warning When using float for timestamps, precision loss occurs after ~4.7 hours (2^24 ms).
///          For long-running systems, use double or implement timestamp wrapping/resetting.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct Imu9Sample
{
    T         timestamp_s{};
    Vec<T, 3> gyro{};
    Vec<T, 3> accel{};
    Vec<T, 3> mag{};
};

/// @brief Runtime calibration for one entity's sensor package.
/// @details These values are device-specific and therefore intentionally runtime-configurable,
///          while the gating and algorithm-policy knobs remain compile-time constants.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct SensorCalibration
{
    Quaternion<T> sensor_to_body;
    Vec<T, 3>     accel_bias;
    Vec<T, 3>     accel_scale;
    Vec<T, 3>     gyro_bias;
    Vec<T, 3>     gyro_scale;
    Vec<T, 3>     mag_bias;
    Mat<T, 3, 3>  mag_soft_iron;

    /// @brief Initialize identity frame/soft-iron transforms, unit scales, and zero biases.
    SensorCalibration() noexcept
        : sensor_to_body(Quaternion<T>::identity()), accel_bias(), accel_scale(T(1), T(1), T(1)), gyro_bias(),
          gyro_scale(T(1), T(1), T(1)), mag_bias(), mag_soft_iron(Mat<T, 3, 3>::identity())
    {
    }
};

/// @brief Per-entity orientation estimate with quality and drift metadata.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct OrientationEstimate
{
    Quaternion<T>   orientation = Quaternion<T>::identity();
    T               confidence{};
    T               estimated_drift_rad{};
    T               timestamp_s{};
    Observability   observability = Observability::none;
    SolutionQuality quality       = SolutionQuality::invalid;
    StatusFlags     flags{};
    bool            valid{};
    bool            heading_referenced{};
    T               tilt_confidence{};
};

/// @brief Result for one scalar angle extraction mode.
/// @details All angle and drift fields are reported in radians.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct ScalarAngleResult
{
    PrimaryScalarOutput mode = PrimaryScalarOutput::shortest_3d_angle;
    T                   angle_rad{};
    T                   confidence{};
    T                   estimated_drift_rad{};
    Observability       observability = Observability::none;
    SolutionQuality     quality       = SolutionQuality::invalid;
    StatusFlags         flags{};
    bool                valid{};
};

/// @brief Full relative-angle result including diagnostics and secondary outputs.
/// @details All angle outputs are in radians and `sample_skew_s` is in seconds.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct RelativeAngleResult
{
    OrientationEstimate<T> left_entity{};
    OrientationEstimate<T> right_entity{};
    Quaternion<T>          q_left_to_right = Quaternion<T>::identity();
    ScalarAngleResult<T>   primary{};
    Vec<T, 3>              relative_euler_rad{};
    T                      shortest_3d_angle_rad{};
    T                      tilt_angle_rad{};
    T                      heading_delta_rad{};
    T                      hinge_twist_rad{};
    T                      swing_angle_rad{};
    T                      sample_skew_s{};
    bool                   reference_active{};
    bool                   valid{};
};

/// @brief Shared compile-time policy knobs for one entity orientation estimator.
/// @details Derive your own policy from one of the default configs below and override only the
///          members you need to tune. Every value in this base is intentionally static so the
///          compiler can remove unused code paths and enforce configuration restrictions.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct OrientationConfigBase
{
    static_assert(std::is_floating_point<T>::value,
                  "Sensor-fusion orientation configs require a floating-point scalar type.");

    /// @brief Declares the sensor capability of the entity.
    static constexpr SensorModel sensor_model = SensorModel::imu6;

    /// @brief Selects the fusion backend.
    /// @details Use Mahony for the lowest-footprint default backend. Use MEKF when you want a
    ///          covariance-tracking backend with innovation gating and are willing to spend more
    ///          CPU cycles and matrix math.
    static constexpr FusionBackend backend = FusionBackend::mahony;

    /// @brief Enables gyro bias adaptation when the entity is detected as stationary.
    static constexpr bool estimate_gyro_bias = true;

    /// @brief Enables accelerometer-based gravity correction.
    static constexpr bool enable_accel_correction = true;

    /// @brief Enables magnetometer-based heading correction.
    static constexpr bool enable_mag_correction = true;

    /// @brief Lower bound on acceptable sample interval.
    /// @details Non-positive or excessively tiny intervals are usually timestamp duplication or
    ///          ordering bugs; such samples are ignored for propagation.
    static constexpr T min_dt_s = static_cast<T>(1e-6);

    /// @brief Upper bound on acceptable sample interval.
    /// @details Large gaps imply stale state; the update remains measurable, but propagation is
    ///          suppressed and quality is degraded.
    static constexpr T max_dt_s = static_cast<T>(0.2);

    /// @brief Maximum age allowed before the entity estimate is treated as stale.
    static constexpr T max_sample_age_s = static_cast<T>(0.05);

    /// @brief Expected accelerometer norm when the sensor is measuring gravity cleanly.
    static constexpr T expected_gravity_norm = constants::gravity<T>();

    /// @brief Minimum accepted accelerometer norm.
    /// @details Samples below this threshold set `StatusFlag::freefall_detected` and are excluded
    ///          from gravity correction. Values around 8 m/s² cover free-fall entry, jump
    ///          flight phases, and sensor dropout.
    /// @note Default (8.0 m/s²) is tuned for **stationary to slow-walking** activity.
    ///       For running, sports, or high-dynamics use cases widen to e.g. 2–5 m/s²;
    ///       see `HighDynamicsImu6MahonyConfig` / `HighDynamicsImu9MahonyConfig`.
    static constexpr T accel_norm_min = static_cast<T>(8.0);

    /// @brief Maximum accepted accelerometer norm.
    /// @details Samples above this threshold set `StatusFlag::high_linear_acceleration` and are
    ///          excluded from gravity correction. Values around 11.5 m/s² filter out footstrike
    ///          impacts (running: up to 3–4 g), violent tumbling, hard ground contact, or sensor
    ///          clipping.
    /// @note Default (11.5 m/s²) is tuned for **stationary to slow-walking** activity.
    ///       For running, sports, or aerobatics widen to 30–50 m/s²;
    ///       see `HighDynamicsImu6MahonyConfig` / `HighDynamicsImu9MahonyConfig`.
    static constexpr T accel_norm_max = static_cast<T>(11.5);

    /// @brief Maximum accepted gyroscope magnitude in rad/s.
    /// @details Samples above this threshold set `StatusFlag::high_rotation_rate` and force the
    ///          estimator into measurement-only mode. 35 rad/s ≈ 5.6 rev/s covers most human
    ///          body-motion but is too tight for gymnastics (~15 rev/s), martial-arts spinning
    ///          kicks, or aerobatic manoeuvres.
    /// @note Default (35 rad/s) is tuned for **typical human body motion**.
    ///       For high-dynamics applications raise to 100–200 rad/s;
    ///       see `HighDynamicsImu6MahonyConfig` / `HighDynamicsImu9MahonyConfig`.
    static constexpr T gyro_norm_max = static_cast<T>(35.0);

    /// @brief Expected magnetic field norm in deployment-specific units after calibration.
    /// @details This acts as an optional bootstrap hint when the calibrated field strength is
    ///          already known in the application's chosen units.
    static constexpr T expected_mag_norm = static_cast<T>(50.0);

    /// @brief Minimum magnetic field norm used for optional bootstrap confidence.
    static constexpr T mag_norm_min = static_cast<T>(20.0);

    /// @brief Maximum magnetic field norm used for optional bootstrap confidence.
    static constexpr T    mag_norm_max            = static_cast<T>(70.0);
    static constexpr bool enforce_mag_norm_limits = false;

    /// @brief Allowed fractional deviation from the learned magnetic-field norm.
    static constexpr T mag_relative_norm_tolerance = static_cast<T>(0.35);

    /// @brief Learning rate for the online magnetic-field norm tracker.
    static constexpr T mag_reference_learning_alpha = static_cast<T>(0.05);

    /// @brief Maximum directional error tolerated before a trusted magnetometer update is rejected.
    static constexpr T mag_alignment_max_error_rad = static_cast<T>(2.35619449019);

    /// @brief Low-pass coefficient used to smooth gravity estimation from accelerometer data.
    /// @details 1.0 uses the current sample directly. Smaller values react more slowly but reject
    ///          vibration and impulse contamination better.
    static constexpr T gravity_filter_alpha = static_cast<T>(0.2);

    /// @brief Minimum confidence emitted when the accel-only orientation is held during a dynamics event.
    /// @details When the accelerometer reading is outside the valid norm window (free-fall or high-g
    ///          impact), the last computed orientation is frozen. If this is 0.0 (default) the output
    ///          is marked `quality=invalid` while the estimate is held — appropriate for safety-critical
    ///          applications that must not act on a stale tilt angle. If set to a small positive value
    ///          (e.g. 0.25) the output is marked `quality=degraded` instead, signalling "held estimate,
    ///          proceed with caution". Check `StatusFlag::freefall_detected` or
    ///          `StatusFlag::high_linear_acceleration` to understand why the estimate is degraded.
    /// @note Only meaningful for `SensorModel::accel_only`. Has no effect when a gyroscope is
    ///       present because the gyro continues to propagate the estimate during accel rejection.
    static constexpr T held_orientation_confidence = static_cast<T>(0.0);

    /// @brief Gyro norm threshold for stationary detection.
    static constexpr T stationary_gyro_norm_max = static_cast<T>(0.05);

    /// @brief Maximum allowed accelerometer norm error for stationary detection.
    static constexpr T stationary_accel_error_max = static_cast<T>(0.15);

    /// @brief Proportional gain applied to accelerometer correction in the Mahony backend.
    static constexpr T kp_accel = static_cast<T>(2.5);

    /// @brief Proportional gain applied to magnetometer correction in the Mahony backend.
    static constexpr T kp_mag = static_cast<T>(1.5);

    /// @brief Integral gain used to adapt gyro bias in the Mahony backend.
    static constexpr T ki_gyro_bias = static_cast<T>(0.05);

    /// @brief Heuristic drift-growth rate used while no absolute heading correction is available.
    static constexpr T drift_rate_without_heading_rad_per_s = static_cast<T>(0.02);

    /// @brief Drift magnitude above which confidence is heavily penalized.
    static constexpr T drift_confidence_limit_rad = static_cast<T>(0.35);

    /// @brief Attitude process noise used by the MEKF backend.
    static constexpr T q_attitude = static_cast<T>(1e-3);

    /// @brief Gyro-bias process noise used by the MEKF backend.
    static constexpr T q_gyro_bias = static_cast<T>(1e-5);

    /// @brief Accelerometer measurement variance used by the MEKF backend.
    static constexpr T r_accel = static_cast<T>(3e-2);

    /// @brief Magnetometer measurement variance used by the MEKF backend.
    static constexpr T r_mag = static_cast<T>(5e-2);

    /// @brief Normalized innovation squared gate for accelerometer updates in the MEKF backend.
    static constexpr T accel_nis_gate = static_cast<T>(7.81);

    /// @brief Normalized innovation squared gate for magnetometer updates in the MEKF backend.
    static constexpr T mag_nis_gate = static_cast<T>(7.81);

    /// @brief Body-frame axis that is considered the local down direction when the entity is level.
    /// @return Body-frame negative Z unit vector.
    static auto body_down_axis() noexcept -> Vec<T, 3> { return Vec<T, 3>(T(0), T(0), T(-1)); }

    /// @brief Body-frame axis used to define heading in world coordinates.
    /// @return Body-frame positive X unit vector.
    static auto body_heading_axis() noexcept -> Vec<T, 3> { return Vec<T, 3>(T(1), T(0), T(0)); }

    /// @brief World-frame gravity direction.
    /// @return World-frame negative Z unit vector.
    static auto world_gravity_direction() noexcept -> Vec<T, 3> { return Vec<T, 3>(T(0), T(0), T(-1)); }

    /// @brief World-frame magnetic-reference direction used for heading alignment.
    /// @return World-frame positive X unit vector.
    static auto world_magnetic_reference() noexcept -> Vec<T, 3> { return Vec<T, 3>(T(1), T(0), T(0)); }
};

/// @brief Default accelerometer-only configuration.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct DefaultAccelOnlyConfig : OrientationConfigBase<T>
{
    // cppcheck-suppress duplInheritedMember
    static constexpr SensorModel sensor_model = SensorModel::accel_only;
    // cppcheck-suppress duplInheritedMember
    static constexpr FusionBackend backend = FusionBackend::mahony;
    // cppcheck-suppress duplInheritedMember
    static constexpr bool estimate_gyro_bias = false;
    // cppcheck-suppress duplInheritedMember
    static constexpr bool enable_mag_correction = false;
};

/// @brief Accelerometer-only configuration tuned for running, jumping, and moderate high-dynamics.
/// @details Suitable for wearable applications (running, stairs, jumping, moderate tumbling) where
///          the default ±1.7 m/s² acceptance window around gravity is too narrow and rejects most
///          samples during activity.
///
///          Key differences from `DefaultAccelOnlyConfig`:
///          - `accel_norm_min` lowered to 2.0 m/s² — survives brief free-fall exit and low-g phases.
///          - `accel_norm_max` raised to 25.0 m/s² — accepts moderate running footstrike (~2.5 g)
///            while still rejecting severe impacts and clipping.
///          - `gravity_filter_alpha` reduced to 0.05 — a single 25 m/s² spike shifts the filtered
///            gravity estimate by only ≈0.75 m/s², keeping the tilt reference stable.
///          - `held_orientation_confidence` set to 0.25 — emits `quality=degraded` instead of
///            `quality=invalid` when the estimate is frozen during a brief high-g or low-g event;
///            check `StatusFlag::freefall_detected` / `StatusFlag::high_linear_acceleration` for the
///            sub-reason.
///
/// @note **Extended free-fall is unobservable**: tilt estimation requires a gravity reference.
///       During skydiving, prolonged tumbling, or zero-g phases the estimator holds the last known
///       orientation and flags `freefall_detected`. No amount of tuning can recover tilt without
///       gravity or a gyroscope.
/// @note **Heading (yaw) is never observable** with a 3-axis accelerometer alone. The output
///       observability is always `tilt_only`. Use a 6-axis or 9-axis IMU for heading.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct HighDynamicsAccelOnlyConfig : OrientationConfigBase<T>
{
    // cppcheck-suppress duplInheritedMember
    static constexpr SensorModel sensor_model = SensorModel::accel_only;
    // cppcheck-suppress duplInheritedMember
    static constexpr FusionBackend backend = FusionBackend::mahony;
    // cppcheck-suppress duplInheritedMember
    static constexpr bool estimate_gyro_bias = false;
    // cppcheck-suppress duplInheritedMember
    static constexpr bool enable_mag_correction = false;
    /// Widen to 2–25 m/s² so moderate running dynamics pass the gate.
    // cppcheck-suppress duplInheritedMember
    static constexpr T accel_norm_min = static_cast<T>(2.0);
    // cppcheck-suppress duplInheritedMember
    static constexpr T accel_norm_max = static_cast<T>(25.0);
    /// Slow filter prevents footstrike spikes from corrupting the gravity reference.
    // cppcheck-suppress duplInheritedMember
    static constexpr T gravity_filter_alpha = static_cast<T>(0.05);
    /// Emit quality=degraded (not invalid) while holding a frozen estimate during brief high-g/low-g.
    // cppcheck-suppress duplInheritedMember
    static constexpr T held_orientation_confidence = static_cast<T>(0.25);
};

/// @brief Default 6-axis IMU configuration using the Mahony backend.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct DefaultImu6MahonyConfig : OrientationConfigBase<T>
{
    // cppcheck-suppress duplInheritedMember
    static constexpr SensorModel sensor_model = SensorModel::imu6;
    // cppcheck-suppress duplInheritedMember
    static constexpr FusionBackend backend = FusionBackend::mahony;
    // cppcheck-suppress duplInheritedMember
    static constexpr bool enable_mag_correction = false;
};

/// @brief Default 6-axis IMU configuration using the optional MEKF backend.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct DefaultImu6EkfConfig : OrientationConfigBase<T>
{
    // cppcheck-suppress duplInheritedMember
    static constexpr SensorModel sensor_model = SensorModel::imu6;
    // cppcheck-suppress duplInheritedMember
    static constexpr FusionBackend backend = FusionBackend::mekf;
    // cppcheck-suppress duplInheritedMember
    static constexpr bool enable_mag_correction = false;
};

/// @brief Default 9-axis IMU configuration using the Mahony backend.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct DefaultImu9MahonyConfig : OrientationConfigBase<T>
{
    // cppcheck-suppress duplInheritedMember
    static constexpr SensorModel sensor_model = SensorModel::imu9;
    // cppcheck-suppress duplInheritedMember
    static constexpr FusionBackend backend = FusionBackend::mahony;
};

/// @brief Default 9-axis IMU configuration using the optional MEKF backend.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct DefaultImu9EkfConfig : OrientationConfigBase<T>
{
    // cppcheck-suppress duplInheritedMember
    static constexpr SensorModel sensor_model = SensorModel::imu9;
    // cppcheck-suppress duplInheritedMember
    static constexpr FusionBackend backend = FusionBackend::mekf;
};

/// @brief 6-axis IMU Mahony configuration tuned for high-dynamics activities.
/// @details Suitable for running, jumping, rolling on the ground, martial arts, gymnastics, and
///          similar scenarios where the default ±1.7 m/s² accel acceptance window is too narrow.
///          Key differences from the default:
///          - `accel_norm_min` lowered to 2.0 m/s² to survive extended free-fall / jump phases.
///          - `accel_norm_max` raised to 40.0 m/s² to pass footstrike peaks (~3–4 g) and
///            hard impacts without dropping to gyro-only propagation.
///          - `gyro_norm_max` raised to 150.0 rad/s to handle rapid tumbling.
///          - `gravity_filter_alpha` reduced to 0.05 for stronger vibration rejection.
///          - Gyro-bias estimation remains enabled but requires a slower, more stable zone.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct HighDynamicsImu6MahonyConfig : OrientationConfigBase<T>
{
    // cppcheck-suppress duplInheritedMember
    static constexpr SensorModel sensor_model = SensorModel::imu6;
    // cppcheck-suppress duplInheritedMember
    static constexpr FusionBackend backend = FusionBackend::mahony;
    // cppcheck-suppress duplInheritedMember
    static constexpr bool enable_mag_correction = false;
    // cppcheck-suppress duplInheritedMember
    static constexpr T accel_norm_min = static_cast<T>(2.0);
    // cppcheck-suppress duplInheritedMember
    static constexpr T accel_norm_max = static_cast<T>(40.0);
    // cppcheck-suppress duplInheritedMember
    static constexpr T gyro_norm_max = static_cast<T>(150.0);
    // cppcheck-suppress duplInheritedMember
    static constexpr T gravity_filter_alpha = static_cast<T>(0.05);
    // cppcheck-suppress duplInheritedMember
    static constexpr T stationary_gyro_norm_max = static_cast<T>(0.1);
};

/// @brief 9-axis IMU Mahony configuration tuned for high-dynamics activities.
/// @details Same accel/gyro gate relaxations as `HighDynamicsImu6MahonyConfig` plus
///          magnetometer heading correction from the 9-axis IMU.
///          @note During rapid tumbling the magnetometer should be treated as untrustworthy;
///               the heading observability and confidence metadata reflect this automatically.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct HighDynamicsImu9MahonyConfig : OrientationConfigBase<T>
{
    // cppcheck-suppress duplInheritedMember
    static constexpr SensorModel sensor_model = SensorModel::imu9;
    // cppcheck-suppress duplInheritedMember
    static constexpr FusionBackend backend = FusionBackend::mahony;
    // cppcheck-suppress duplInheritedMember
    static constexpr T accel_norm_min = static_cast<T>(2.0);
    // cppcheck-suppress duplInheritedMember
    static constexpr T accel_norm_max = static_cast<T>(40.0);
    // cppcheck-suppress duplInheritedMember
    static constexpr T gyro_norm_max = static_cast<T>(150.0);
    // cppcheck-suppress duplInheritedMember
    static constexpr T gravity_filter_alpha = static_cast<T>(0.05);
    // cppcheck-suppress duplInheritedMember
    static constexpr T stationary_gyro_norm_max = static_cast<T>(0.1);
};

/// @brief Shared compile-time policy knobs for relative-angle extraction.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct RelativeAngleConfigBase
{
    static_assert(std::is_floating_point<T>::value, "Relative-angle configs require a floating-point scalar type.");

    /// @brief Default scalar returned by compute().
    static constexpr PrimaryScalarOutput default_output = PrimaryScalarOutput::shortest_3d_angle;

    /// @brief Allows compute_scalar(mode) to override the default scalar at runtime.
    static constexpr bool allow_runtime_output_override = true;

    /// @brief Allows heading-dependent outputs to be returned with drift metadata instead of being rejected.
    static constexpr bool allow_drift_with_quality_flags = true;

    /// @brief Applies a captured neutral reference pose before extracting scalar outputs.
    static constexpr bool apply_reference_pose = false;

    /// @brief Maximum tolerated timestamp skew between left and right entity estimates.
    static constexpr T max_pair_skew_s = static_cast<T>(0.03);

    /// @brief Maximum forward-prediction horizon used to align recent entity states in compute().
    static constexpr T max_alignment_horizon_s = static_cast<T>(0.05);

    /// @brief Confidence floor required for the relative result to be marked valid.
    static constexpr T min_confidence_to_publish = static_cast<T>(0.35);

    /// @brief Drift threshold above which a relative result is marked degraded.
    static constexpr T nominal_drift_limit_rad = static_cast<T>(0.0872664626);

    /// @brief Left-entity hinge axis used for twist and swing extraction.
    /// @return Left body-frame positive Z unit vector.
    static auto hinge_axis_left() noexcept -> Vec<T, 3> { return Vec<T, 3>(T(0), T(0), T(1)); }

    /// @brief Right-entity hinge axis used for diagnostics and alignment checks.
    /// @return Right body-frame positive Z unit vector.
    static auto hinge_axis_right() noexcept -> Vec<T, 3> { return Vec<T, 3>(T(0), T(0), T(1)); }
};

/// @brief Default relative-angle configuration.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
struct DefaultRelativeAngleConfig : RelativeAngleConfigBase<T>
{
};

namespace detail
{

/// @brief Describe the sensor channels and accessors provided by a sample type.
/// @tparam Sample Supported accelerometer-only, 6-axis, or 9-axis sample type.
template<typename Sample>
struct SampleTraits;

/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
/// @brief Access accelerometer-only samples with zero placeholders for absent channels.
struct SampleTraits<AccelSample<T>>
{
    static constexpr bool has_gyro = false;
    static constexpr bool has_mag  = false;

    /// @brief Returns the sample timestamp in seconds.
    /// @param sample Sample to inspect.
    /// @return Timestamp in seconds.
    static auto timestamp(const AccelSample<T>& sample) noexcept -> T { return sample.timestamp_s; }
    /// @brief Returns the accelerometer vector.
    /// @param sample Sample to inspect.
    /// @return Const reference to sensor-frame acceleration in m/s^2.
    static auto accel(const AccelSample<T>& sample) noexcept -> const Vec<T, 3>& { return sample.accel; }
    /// @brief Returns a zero angular-rate vector for accel-only samples.
    /// @return Zero angular-rate vector; the unnamed sample is ignored.
    static auto gyro(const AccelSample<T>&) noexcept -> Vec<T, 3> { return Vec<T, 3>(); }
    /// @brief Returns a zero magnetic-field vector for accel-only samples.
    /// @return Zero magnetic-field vector; the unnamed sample is ignored.
    static auto mag(const AccelSample<T>&) noexcept -> Vec<T, 3> { return Vec<T, 3>(); }
};

/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
/// @brief Access 6-axis samples with a zero placeholder for the absent magnetometer.
struct SampleTraits<Imu6Sample<T>>
{
    static constexpr bool has_gyro = true;
    static constexpr bool has_mag  = false;

    /// @brief Returns the sample timestamp in seconds.
    /// @param sample Sample to inspect.
    /// @return Timestamp in seconds.
    static auto timestamp(const Imu6Sample<T>& sample) noexcept -> T { return sample.timestamp_s; }
    /// @brief Returns the accelerometer vector.
    /// @param sample Sample to inspect.
    /// @return Const reference to sensor-frame acceleration in m/s^2.
    static auto accel(const Imu6Sample<T>& sample) noexcept -> const Vec<T, 3>& { return sample.accel; }
    /// @brief Returns the gyroscope vector.
    /// @param sample Sample to inspect.
    /// @return Const reference to sensor-frame angular rate in rad/s.
    static auto gyro(const Imu6Sample<T>& sample) noexcept -> const Vec<T, 3>& { return sample.gyro; }
    /// @brief Returns a zero magnetic-field vector for 6-axis samples.
    /// @return Zero magnetic-field vector; the unnamed sample is ignored.
    static auto mag(const Imu6Sample<T>&) noexcept -> Vec<T, 3> { return Vec<T, 3>(); }
};

/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
/// @brief Access all three channels of a 9-axis sample.
struct SampleTraits<Imu9Sample<T>>
{
    static constexpr bool has_gyro = true;
    static constexpr bool has_mag  = true;

    /// @brief Returns the sample timestamp in seconds.
    /// @param sample Sample to inspect.
    /// @return Timestamp in seconds.
    static auto timestamp(const Imu9Sample<T>& sample) noexcept -> T { return sample.timestamp_s; }
    /// @brief Returns the accelerometer vector.
    /// @param sample Sample to inspect.
    /// @return Const reference to sensor-frame acceleration in m/s^2.
    static auto accel(const Imu9Sample<T>& sample) noexcept -> const Vec<T, 3>& { return sample.accel; }
    /// @brief Returns the gyroscope vector.
    /// @param sample Sample to inspect.
    /// @return Const reference to sensor-frame angular rate in rad/s.
    static auto gyro(const Imu9Sample<T>& sample) noexcept -> const Vec<T, 3>& { return sample.gyro; }
    /// @brief Returns the magnetometer vector.
    /// @param sample Sample to inspect.
    /// @return Const reference to sensor-frame magnetic field in deployment-specific units.
    static auto mag(const Imu9Sample<T>& sample) noexcept -> const Vec<T, 3>& { return sample.mag; }
};

/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
/// @brief Select the concrete sample type from a sensor capability model.
/// @tparam T Floating-point type for sensor values and timestamps.
/// @tparam Model Sensor capability selecting the sample layout.
template<typename T, SensorModel Model>
struct SampleType;

/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
/// @brief Select the accelerometer-only sample layout.
struct SampleType<T, SensorModel::accel_only>
{
    using type = AccelSample<T>;
};

/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
/// @brief Select the 6-axis sample layout.
struct SampleType<T, SensorModel::imu6>
{
    using type = Imu6Sample<T>;
};

/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
/// @brief Select the 9-axis sample layout.
struct SampleType<T, SensorModel::imu9>
{
    using type = Imu9Sample<T>;
};

/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
/// @brief Resolve the sample type for a sensor model.
/// @tparam T Floating-point type for sensor values and timestamps.
/// @tparam Model Sensor capability selecting the sample layout.
template<typename T, SensorModel Model>
using SampleTypeT = typename SampleType<T, Model>::type;

/// @brief Clamps a scalar to the closed unit interval [-1, 1].
/// @param value Input value.
/// @return Value limited to [-1, 1]; NaN maps to one through the comparison ordering.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto clamp_unit(T value) noexcept -> T
{
    return std::max(T(-1), std::min(T(1), value));
}

/// @brief Clamps a scalar to the probability-style interval [0, 1].
/// @param value Input value.
/// @return Value limited to [0, 1]; NaN maps to one through the comparison ordering.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto saturate(T value) noexcept -> T
{
    return std::max(T(0), std::min(T(1), value));
}

/// @brief Wraps an angle into the interval [-pi, pi].
/// @param angle Input angle in radians.
/// @return Wrapped angle in radians; non-finite inputs produce NaN.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto wrap_pi(T angle) noexcept -> T
{
    const T pi     = constants::pi<T>();
    const T two_pi = constants::two_pi<T>();
    // Use fmod for O(1) wrapping regardless of the magnitude of `angle`.
    // The while-loop alternative is O(|angle|/pi) and degrades for large inputs.
    angle = std::fmod(angle, two_pi);
    if (angle > pi)
    {
        angle -= two_pi;
    }
    else if (angle < -pi)
    {
        angle += two_pi;
    }
    return angle;
}

/// @brief Checks whether every component of a 3-vector is finite.
/// @param value Vector to inspect.
/// @return Whether all three components are finite.
/// @retval true Every component is finite.
/// @retval false At least one component is infinity or NaN.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto is_finite(const Vec<T, 3>& value) noexcept -> bool
{
    return std::isfinite(value[0]) && std::isfinite(value[1]) && std::isfinite(value[2]);
}

/// @brief Checks whether every component of a quaternion is finite.
/// @param value Quaternion to inspect.
/// @return Whether all four components are finite.
/// @retval true Every component is finite.
/// @retval false At least one component is infinity or NaN.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto is_finite(const Quaternion<T>& value) noexcept -> bool
{
    return std::isfinite(value.w()) && std::isfinite(value.x()) && std::isfinite(value.y()) && std::isfinite(value.z());
}

/// @brief Checks whether every component of a matrix is finite.
/// @tparam Rows Matrix row count.
/// @tparam Cols Matrix column count.
/// @param value Matrix to inspect.
/// @return Whether every entry is finite.
/// @retval true Every entry is finite.
/// @retval false At least one entry is infinity or NaN.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T, std::size_t Rows, std::size_t Cols>
inline auto is_finite(const Mat<T, Rows, Cols>& value) noexcept -> bool
{
    for (std::size_t row = 0; row < Rows; ++row)
    {
        for (std::size_t col = 0; col < Cols; ++col)
        {
            if (!std::isfinite(value(row, col)))
            {
                return false;
            }
        }
    }
    return true;
}

/// @brief Reports whether a vector is finite and non-degenerate.
/// @param value Direction vector to inspect.
/// @return Whether the vector is finite and nonzero.
/// @retval true All components are finite and at least one is nonzero.
/// @retval false The vector is zero or contains infinity or NaN.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto is_usable_direction(const Vec<T, 3>& value) noexcept -> bool
{
    return is_finite(value) && (value[0] != T(0) || value[1] != T(0) || value[2] != T(0));
}

/// @brief Normalizes a vector or returns a fallback when the input is degenerate.
/// @param value Direction to normalize with scale-safe arithmetic.
/// @param fallback Value returned unchanged for a zero or non-finite input.
/// @return Unit direction for usable input, otherwise fallback.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto normalized_or(const Vec<T, 3>& value, const Vec<T, 3>& fallback) noexcept -> Vec<T, 3>
{
    if (!is_usable_direction(value))
    {
        return fallback;
    }
    const T         scale = std::max({std::abs(value[0]), std::abs(value[1]), std::abs(value[2])});
    const Vec<T, 3> scaled(value[0] / scale, value[1] / scale, value[2] / scale);
    return scaled / std::sqrt(scaled.length_squared());
}

/// @brief Computes the cosine between two directions or returns a fallback for degenerate inputs.
/// @param lhs First direction, not required to be unit length.
/// @param rhs Second direction, not required to be unit length.
/// @param fallback Value returned unchanged if either direction is unusable.
/// @return Clamped normalized dot product in [-1, 1], or fallback.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto direction_cosine(const Vec<T, 3>& lhs, const Vec<T, 3>& rhs, T fallback = T(1)) noexcept -> T
{
    if (!is_usable_direction(lhs) || !is_usable_direction(rhs))
    {
        return fallback;
    }
    return clamp_unit(normalized_or(lhs, rhs).dot(normalized_or(rhs, lhs)));
}

/// @brief Converts a small rotation vector into a quaternion increment.
/// @param delta Axis scaled by rotation angle in radians.
/// @return Axis-angle quaternion, or identity when the length fails the machine-epsilon comparison.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto small_angle_quaternion(const Vec<T, 3>& delta) noexcept -> Quaternion<T>
{
    const T angle = delta.length();
    if (!(angle > std::numeric_limits<T>::epsilon()))
    {
        return Quaternion<T>::identity();
    }
    return Quaternion<T>::from_axis_angle(delta / angle, angle);
}

/// @brief Builds the skew-symmetric matrix associated with a 3-vector.
/// @param value Vector whose cross-product operator is represented.
/// @return Matrix S such that S * v equals value.cross(v).
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto skew(const Vec<T, 3>& value) noexcept -> Mat<T, 3, 3>
{
    return Mat<T, 3, 3>({T(0), -value[2], value[1], value[2], T(0), -value[0], -value[1], value[0], T(0)});
}

/// @brief Projects a vector onto the plane orthogonal to `normal`.
/// @param value Vector to project.
/// @param normal Plane normal; zero or non-finite input uses positive Z.
/// @return Component of value perpendicular to the normalized normal.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto project_onto_plane(const Vec<T, 3>& value, const Vec<T, 3>& normal) noexcept -> Vec<T, 3>
{
    const Vec<T, 3> unit_normal = normalized_or(normal, Vec<T, 3>(T(0), T(0), T(1)));
    return value - unit_normal * value.dot(unit_normal);
}

/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
/// @brief Check whether two directions define a numerically observable horizontal component.
/// @param direction Candidate heading direction.
/// @param vertical Gravity or vertical reference direction.
/// @return Whether the normalized cross product exceeds the epsilon-squared-length gate.
/// @retval true Both directions are usable and their squared cross-product length exceeds machine epsilon.
/// @retval false A direction is unusable or the normalized directions are too nearly parallel.
template<typename T>
inline auto has_horizontal_component(const Vec<T, 3>& direction, const Vec<T, 3>& vertical) noexcept -> bool
{
    if (!is_usable_direction(direction) || !is_usable_direction(vertical))
    {
        return false;
    }
    const Vec<T, 3> perpendicular = normalized_or(direction, Vec<T, 3>()).cross(normalized_or(vertical, Vec<T, 3>()));
    return perpendicular.length_squared() > std::numeric_limits<T>::epsilon();
}

/// @brief Extracts the shortest unsigned rotation angle represented by a quaternion.
/// @param q Quaternion whose rotation angle is extracted.
/// @return Shortest unsigned angle in radians in [0, pi] for a valid quaternion.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto shortest_angle_from_quaternion(const Quaternion<T>& q) noexcept -> T
{
    const Quaternion<T> normalized = q.normalized();
    const T             w          = std::abs(normalized.w());
    return T(2) * std::acos(clamp_unit(w));
}

/// @brief Extracts the twist component of a quaternion about a selected axis.
/// @param q Quaternion to decompose.
/// @param axis Twist axis; unusable input uses positive Z.
/// @return Normalized projected twist quaternion, or identity for a degenerate projection.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto twist_quaternion_about_axis(const Quaternion<T>& q, const Vec<T, 3>& axis) noexcept -> Quaternion<T>
{
    const Vec<T, 3> unit_axis = normalized_or(axis, Vec<T, 3>(T(0), T(0), T(1)));
    const Vec<T, 3> projected = unit_axis * q.vec().dot(unit_axis);
    Quaternion<T>   twist(q.w(), projected[0], projected[1], projected[2]);
    if (!(twist.norm_squared() > std::numeric_limits<T>::epsilon()))
    {
        return Quaternion<T>::identity();
    }
    return twist.normalized();
}

/// @brief Extracts the signed twist angle of a quaternion about a selected axis.
/// @param q Quaternion to decompose.
/// @param axis Twist axis; unusable input uses positive Z.
/// @return Signed twist angle in radians in [-pi, pi], with +pi for an exact half turn.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto twist_angle_about_axis(const Quaternion<T>& q, const Vec<T, 3>& axis) noexcept -> T
{
    const Vec<T, 3>     unit_axis = normalized_or(axis, Vec<T, 3>(T(0), T(0), T(1)));
    const Quaternion<T> twist     = twist_quaternion_about_axis(q, unit_axis);
    if (twist.w() == T(0))
    {
        return constants::pi<T>();
    }
    const T projection = twist.vec().dot(unit_axis);
    return T(2) * std::atan2(twist.w() < T(0) ? -projection : projection, std::abs(twist.w()));
}

/// @brief Extracts the swing angle orthogonal to a selected twist axis.
/// @param q Quaternion to decompose.
/// @param axis Twist axis; unusable input uses positive Z.
/// @return Shortest unsigned swing angle in radians.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto swing_angle_about_axis(const Quaternion<T>& q, const Vec<T, 3>& axis) noexcept -> T
{
    const Quaternion<T> twist = twist_quaternion_about_axis(q, axis);
    const Quaternion<T> swing = (q * twist.inverse_unit()).normalized();
    return shortest_angle_from_quaternion(swing);
}

/// @brief Initializes an orientation estimate from gravity alone.
/// @param accel Body-frame measured acceleration direction.
/// @param world_gravity World-frame gravity direction.
/// @return Quaternion mapping the measured gravity direction into world gravity; heading is not referenced.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto initialize_from_accel(const Vec<T, 3>& accel, const Vec<T, 3>& world_gravity) noexcept -> Quaternion<T>
{
    const Vec<T, 3> measured_gravity = normalized_or(accel, world_gravity);
    return Quaternion<T>::from_two_vectors(measured_gravity,
                                           normalized_or(world_gravity, Vec<T, 3>(T(0), T(0), T(-1))));
}

/// @brief Applies magnetic heading alignment to a tilt-only orientation estimate.
/// @param tilt_orientation Body-to-world orientation with tilt already initialized.
/// @param mag_body Body-frame magnetic-field direction.
/// @param world_gravity World-frame gravity direction.
/// @param world_mag World-frame magnetic-reference direction.
/// @return Heading-aligned normalized orientation, or tilt_orientation for degenerate horizontal projections.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto apply_heading_alignment(const Quaternion<T>& tilt_orientation, const Vec<T, 3>& mag_body,
                                    const Vec<T, 3>& world_gravity,
                                    const Vec<T, 3>& world_mag) noexcept -> Quaternion<T>
{
    const Vec<T, 3> world_up            = normalized_or(-world_gravity, Vec<T, 3>(T(0), T(0), T(1)));
    const Vec<T, 3> predicted_mag_world = tilt_orientation.rotate(normalized_or(mag_body, world_mag));
    const Vec<T, 3> predicted_heading   = project_onto_plane(predicted_mag_world, world_up);
    const Vec<T, 3> reference_heading =
        project_onto_plane(normalized_or(world_mag, Vec<T, 3>(T(1), T(0), T(0))), world_up);
    if (!(predicted_heading.length_squared() > std::numeric_limits<T>::epsilon()) ||
        !(reference_heading.length_squared() > std::numeric_limits<T>::epsilon()))
    {
        return tilt_orientation;
    }

    const T delta = normalized_or(predicted_heading, reference_heading)
                        .signed_angle(normalized_or(reference_heading, predicted_heading), world_up);
    return (Quaternion<T>::from_axis_angle(world_up, delta) * tilt_orientation).normalized();
}

/// @brief Initializes an orientation estimate from gravity and magnetic reference vectors.
/// @param accel Body-frame measured acceleration direction.
/// @param mag Body-frame measured magnetic-field direction.
/// @param world_gravity World-frame gravity direction.
/// @param world_mag World-frame magnetic-reference direction.
/// @return Body-to-world orientation with gravity alignment and any observable magnetic heading alignment.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto initialize_from_accel_and_mag(const Vec<T, 3>& accel, const Vec<T, 3>& mag, const Vec<T, 3>& world_gravity,
                                          const Vec<T, 3>& world_mag) noexcept -> Quaternion<T>
{
    const Quaternion<T> tilt_only = initialize_from_accel(accel, world_gravity);
    return apply_heading_alignment(tilt_only, mag, world_gravity, world_mag);
}

/// @brief Checks whether a configuration selects a supported backend and sensor model pair.
/// @tparam Config Compile-time orientation policy.
/// @return Whether the sensor model supports the configured backend and correction options.
/// @retval true The policy satisfies the sensor-model compatibility restrictions.
/// @retval false Accel-only selects MEKF/bias adaptation, or IMU6 selects magnetic correction.
template<typename Config>
constexpr auto backend_is_compatible() noexcept -> bool
{
    if constexpr (Config::sensor_model == SensorModel::accel_only)
    {
        return Config::backend != FusionBackend::mekf && !Config::estimate_gyro_bias;
    }
    if constexpr (Config::sensor_model == SensorModel::imu6)
    {
        return !Config::enable_mag_correction;
    }
    return true;
}

/// @brief Reports whether a configuration can produce absolute heading observability.
/// @tparam Config Compile-time orientation policy.
/// @return Whether IMU9 capability and magnetic correction are both configured.
/// @retval true The configuration uses IMU9 with magnetic correction enabled.
/// @retval false Either IMU9 capability or magnetic correction is absent.
template<typename Config>
constexpr auto has_absolute_heading_capability() noexcept -> bool
{
    return Config::sensor_model == SensorModel::imu9 && Config::enable_mag_correction;
}

/// @brief Reports whether a scalar output depends on heading observability.
/// @param output Scalar extraction mode.
/// @return Whether heading observability is required by this mode.
/// @retval true The mode is not tilt_angle, including unrecognized enum values.
/// @retval false The mode is tilt_angle.
constexpr auto output_requires_heading(PrimaryScalarOutput output) noexcept -> bool
{
    switch (output)
    {
    case PrimaryScalarOutput::tilt_angle:
        return false;
    case PrimaryScalarOutput::shortest_3d_angle:
    case PrimaryScalarOutput::heading_delta:
    case PrimaryScalarOutput::hinge_twist:
    case PrimaryScalarOutput::swing_angle:
    case PrimaryScalarOutput::roll_delta:
    case PrimaryScalarOutput::pitch_delta:
    case PrimaryScalarOutput::yaw_delta:
    default:
        return true;
    }
}

/// @brief Maps observability values to an integer rank for comparisons.
/// @param observability Level to rank.
/// @return Rank from zero (none/unrecognized) through three (full_3d).
inline auto observability_rank(Observability observability) noexcept -> int
{
    switch (observability)
    {
    case Observability::none:
        return 0;
    case Observability::tilt_only:
        return 1;
    case Observability::heading_with_drift:
        return 2;
    case Observability::full_3d:
        return 3;
    }
    return 0;
}

/// @brief Combines two entity observability levels into the pairwise minimum.
/// @param left Left entity's observability.
/// @param right Right entity's observability.
/// @return The lower-ranked observability level, or none for unrecognized inputs.
inline auto combined_observability(Observability left, Observability right) noexcept -> Observability
{
    const int rank = std::min(observability_rank(left), observability_rank(right));
    switch (rank)
    {
    case 3:
        return Observability::full_3d;
    case 2:
        return Observability::heading_with_drift;
    case 1:
        return Observability::tilt_only;
    default:
        return Observability::none;
    }
}

/// @brief Converts confidence and status flags into a coarse quality grade.
/// @param confidence Confidence score, normally in [0, 1].
/// @param flags Status mask; nonzero flags cap quality at degraded.
/// @return Grade selected at thresholds 0.15, 0.5, and 0.85, including the flag penalty.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto quality_from_confidence(T confidence, StatusFlags flags) noexcept -> SolutionQuality
{
    if (confidence < static_cast<T>(0.15))
    {
        return SolutionQuality::invalid;
    }
    if (confidence < static_cast<T>(0.5) || flags != 0U)
    {
        return SolutionQuality::degraded;
    }
    if (confidence < static_cast<T>(0.85))
    {
        return SolutionQuality::usable;
    }
    return SolutionQuality::nominal;
}

/// @brief Scores a norm against an expected range-centered reference value.
/// @param value Measured norm.
/// @param expected Reference norm at maximum confidence.
/// @param min_value Inclusive accepted lower bound.
/// @param max_value Inclusive accepted upper bound.
/// @return Confidence in [0, 1]; zero outside the accepted range.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto confidence_from_norm(T value, T expected, T min_value, T max_value) noexcept -> T
{
    if (!(value >= min_value && value <= max_value))
    {
        return T(0);
    }

    const T upper_span = std::max(std::abs(max_value - expected), std::abs(expected - min_value));
    if (!(upper_span > std::numeric_limits<T>::epsilon()))
    {
        return T(1);
    }

    return saturate(T(1) - (std::abs(value - expected) / upper_span));
}

/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
/// @brief Store magnetic availability, gate acceptance, confidence, and measured norm.
template<typename T>
struct MagMeasurementEvaluation
{
    bool available{};
    bool valid{};
    T    confidence{};
    T    norm{};
};

/// @brief Builds an isotropic 3x3 covariance matrix.
/// @param variance Variance placed on every diagonal entry.
/// @return Diagonal covariance variance * identity.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto diagonal_covariance(T variance) noexcept -> Mat<T, 3, 3>
{
    return Mat<T, 3, 3>::identity() * variance;
}

/// @brief Builds the 6x6 process covariance used by the MEKF propagation step.
/// @param attitude_noise Attitude-noise variance rate.
/// @param bias_noise Gyro-bias-noise variance rate.
/// @param dt Time step in seconds; negative values are clamped to zero.
/// @return Block-diagonal covariance with attitude_noise * max(dt, 0) and bias_noise * max(dt, 0).
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto diagonal_process_covariance(T attitude_noise, T bias_noise, T dt) noexcept -> Mat<T, 6, 6>
{
    Mat<T, 6, 6> q             = Mat<T, 6, 6>::zero();
    const T      attitude_term = attitude_noise * std::max(dt, T(0));
    const T      bias_term     = bias_noise * std::max(dt, T(0));
    for (std::size_t i = 0; i < 3; ++i)
    {
        q(i, i)         = attitude_term;
        q(i + 3, i + 3) = bias_term;
    }
    return q;
}

/// @brief Checks whether a 3x3 matrix is invertible by a simple determinant threshold.
/// @param matrix Matrix whose absolute determinant is tested.
/// @return Result of the absolute machine-epsilon determinant gate, not a scale-aware condition test.
/// @retval true Absolute determinant exceeds machine epsilon.
/// @retval false The determinant comparison fails, including a NaN determinant.
/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
template<typename T>
inline auto matrix_determinant_is_invertible(const Mat<T, 3, 3>& matrix) noexcept -> bool
{
    return std::abs(matrix.determinant()) > std::numeric_limits<T>::epsilon();
}

/// @brief Apply diag(G, I) P diag(G, I)^T, staging one column or row at a time.
/// @tparam T Floating-point covariance scalar.
/// @param covariance State covariance updated in place.
/// @param reset Attitude reset block G.
template<typename T>
void reset_attitude_covariance(Mat<T, 6, 6>& covariance, const Mat<T, 3, 3>& reset) noexcept
{
    for (std::size_t col = 0; col < 6; ++col)
    {
        const auto rotated = reset * Vec<T, 3>(covariance(0, col), covariance(1, col), covariance(2, col));
        for (std::size_t row = 0; row < 3; ++row)
        {
            covariance(row, col) = rotated[row];
        }
    }
    for (std::size_t row = 0; row < 6; ++row)
    {
        const auto rotated = reset * Vec<T, 3>(covariance(row, 0), covariance(row, 1), covariance(row, 2));
        for (std::size_t col = 0; col < 3; ++col)
        {
            covariance(row, col) = rotated[col];
        }
    }
}

}  // namespace detail

/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
/// @brief Estimate a single entity's body-to-world orientation with quality metadata.
/// @tparam Config Compile-time sensor capability, backend, gating, and noise policy.
template<typename T, typename Config>
class OrientationEstimator
{
public:
    using Sample = detail::SampleTypeT<T, Config::sensor_model>;

    /// @brief Creates an estimator with default runtime calibration.
    OrientationEstimator() noexcept : config_valid_(validate_configuration())
    {
        // Memory footprint check for embedded systems (after class is complete)
        static_assert(sizeof(OrientationEstimator) < 4096,
                      "OrientationEstimator exceeds 4KB - verify stack limits for embedded target");
        refresh_calibration_flags();
    }

    /// @brief Creates an estimator with caller-supplied runtime calibration.
    /// @param calibration Sensor bias, scale, soft-iron, and mounting transforms to validate and store.
    explicit OrientationEstimator(const SensorCalibration<T>& calibration) noexcept
        : calibration_(calibration), config_valid_(validate_configuration())
    {
        // Memory footprint check for embedded systems (after class is complete)
        static_assert(sizeof(OrientationEstimator) < 4096,
                      "OrientationEstimator exceeds 4KB - verify stack limits for embedded target");
        refresh_calibration_flags();
    }

    static_assert(std::is_floating_point<T>::value, "OrientationEstimator requires a floating-point scalar type.");
    static_assert(detail::backend_is_compatible<Config>(),
                  "The selected sensor model and backend combination is not supported by the sensor-fusion API.");

    /// @brief Updates the estimator with a new sample.
    /// @param sample Sensor-frame measurements with a monotonically increasing timestamp in seconds.
    /// @details Invalid timestamps or calibration do not advance orientation; estimate() reports rejection flags.
    void update(const Sample& sample) noexcept
    {
        estimate_             = OrientationEstimate<T>();
        estimate_.orientation = orientation_;
        if (!config_valid_) [[unlikely]]
        {
            reject_current_sample(StatusFlag::configuration_invalid);
            return;
        }
        if (!calibration_valid_) [[unlikely]]
        {
            reject_current_sample(StatusFlag::calibration_invalid);
            return;
        }

        const T sample_timestamp_s = detail::SampleTraits<Sample>::timestamp(sample);
        if (!std::isfinite(sample_timestamp_s)) [[unlikely]]
        {
            reject_current_sample(StatusFlag::sample_time_invalid);
            return;
        }
        estimate_.timestamp_s = sample_timestamp_s;

        T dt = T(0);
        if (have_timestamp_) [[likely]]
        {
            dt = estimate_.timestamp_s - last_timestamp_s_;
            if (dt <= T(0) || dt < Config::min_dt_s) [[unlikely]]
            {
                reject_current_sample(StatusFlag::sample_time_invalid);
                return;
            }
            if (dt > Config::max_dt_s) [[unlikely]]
            {
                set_flag(estimate_.flags, StatusFlag::sample_time_invalid);
                dt = T(0);
            }
        }
        last_timestamp_s_ = estimate_.timestamp_s;
        have_timestamp_   = true;

        const Vec<T, 3> accel = calibrate_accel(detail::SampleTraits<Sample>::accel(sample));
        const Vec<T, 3> gyro  = calibrate_gyro(detail::SampleTraits<Sample>::gyro(sample));
        const Vec<T, 3> mag   = calibrate_mag(detail::SampleTraits<Sample>::mag(sample));

        bool state_updated = false;
        if constexpr (Config::sensor_model == SensorModel::accel_only)
        {
            state_updated = update_accel_only(accel);
        }
        else if constexpr (Config::backend == FusionBackend::mahony)
        {
            state_updated = update_mahony(accel, gyro, mag, dt);
        }
        else
        {
            state_updated = update_mekf(accel, gyro, mag, dt);
        }
        if (state_updated)
        {
            state_timestamp_s_ = last_timestamp_s_;
        }
        else
        {
            if (initialized_)
            {
                set_flag(estimate_.flags, StatusFlag::orientation_held);
            }
            update_prediction_rate(Vec<T, 3>(), false);
        }
        bool publish_held_state = false;
        if constexpr (Config::sensor_model == SensorModel::accel_only)
        {
            publish_held_state = initialized_ && Config::held_orientation_confidence > T(0);
        }

        estimate_.orientation         = orientation_;
        estimate_.timestamp_s         = state_timestamp_s_;
        estimate_.heading_referenced  = heading_referenced_;
        estimate_.estimated_drift_rad = estimated_drift_rad_;
        estimate_.observability       = current_observability();
        estimate_.confidence          = state_updated || publish_held_state
                                            ? current_confidence(last_accel_confidence_, last_mag_confidence_)
                                            : T(0);
        estimate_.tilt_confidence     = state_updated || publish_held_state
                                            ? detail::saturate(static_cast<T>(0.95) * last_accel_confidence_)
                                            : T(0);
        estimate_.quality             = detail::quality_from_confidence(estimate_.confidence, estimate_.flags);
        estimate_.valid               = initialized_ && estimate_.quality != SolutionQuality::invalid;
    }

    /// @brief Resets the internal state.
    void reset() noexcept
    {
        orientation_              = Quaternion<T>::identity();
        gyro_bias_estimate_       = Vec<T, 3>();
        filtered_accel_           = Config::world_gravity_direction();
        covariance_               = Mat<T, 6, 6>::identity() * static_cast<T>(0.1);
        estimate_                 = OrientationEstimate<T>();
        initialized_              = false;
        have_timestamp_           = false;
        state_timestamp_s_        = T(0);
        heading_referenced_       = false;
        estimated_drift_rad_      = T(0);
        last_accel_confidence_    = T(0);
        last_mag_confidence_      = T(0);
        mag_reference_norm_       = T(0);
        have_mag_reference_norm_  = false;
        last_body_rate_rad_per_s_ = Vec<T, 3>();
        can_predict_forward_      = false;
    }

    /// @brief Changes the timestamp origin without resetting orientation state.
    /// @param timestamp_s New timestamp of the last processed sample; held-state age is preserved.
    /// @return false when `timestamp_s` is not finite and no state was changed.
    /// @retval true The finite timestamp origin was applied while preserving held-state age.
    /// @retval false The timestamp is non-finite; state is unchanged.
    auto rebase_timestamp(T timestamp_s) noexcept -> bool
    {
        if (!std::isfinite(timestamp_s))
        {
            return false;
        }

        state_timestamp_s_    = have_timestamp_ ? timestamp_s - (last_timestamp_s_ - state_timestamp_s_) : timestamp_s;
        last_timestamp_s_     = timestamp_s;
        have_timestamp_       = true;
        estimate_.timestamp_s = state_timestamp_s_;
        return true;
    }

    /// @brief Sets runtime sensor calibration and resets estimator state.
    /// @param calibration New calibration to validate; invalid calibration causes subsequent sample rejection.
    void set_calibration(const SensorCalibration<T>& calibration) noexcept
    {
        calibration_ = calibration;
        refresh_calibration_flags();
        reset();
    }

    /// @brief Returns the latest estimate.
    /// @return Const reference to internal diagnostics, overwritten by later estimator updates.
    [[nodiscard]] auto estimate() const noexcept -> const OrientationEstimate<T>& { return estimate_; }

    /// @brief Returns the current orientation quaternion.
    /// @return Copy of the stored body-to-world orientation, including a held orientation.
    [[nodiscard]] auto orientation() const noexcept -> Quaternion<T> { return orientation_; }

    /// @brief Predicts the orientation forward to a later timestamp using the latest valid body rate.
    /// @param target_timestamp_s Target timestamp in seconds in the current time origin.
    /// @param max_horizon_s Maximum accepted forward interval in seconds.
    /// @return Predicted normalized orientation, or stored orientation when prediction is unavailable or out of range.
    [[nodiscard]] auto predict_orientation(T target_timestamp_s, T max_horizon_s) const noexcept -> Quaternion<T>
    {
        if (!initialized_ || !can_predict_forward_)
        {
            return orientation_;
        }

        const T dt = target_timestamp_s - last_timestamp_s_;
        if (!(dt > T(0)) || dt > max_horizon_s)
        {
            return orientation_;
        }

        return (orientation_ * detail::small_angle_quaternion(last_body_rate_rad_per_s_ * dt)).normalized();
    }

    /// @brief Returns the current gyro-bias estimate.
    /// @return Const reference to the adaptive body-frame gyro bias in rad/s.
    [[nodiscard]] auto gyro_bias_estimate() const noexcept -> const Vec<T, 3>& { return gyro_bias_estimate_; }

    /// @brief Returns the MEKF body-frame attitude-error and gyro-bias covariance, in that order.
    /// @return Const reference to the internal 6x6 covariance; available only for MEKF IMU policies.
    [[nodiscard]] auto error_covariance() const noexcept
        -> const Mat<T, 6, 6>& requires(Config::backend == FusionBackend::mekf &&
                                        Config::sensor_model != SensorModel::accel_only) { return covariance_; }

    private : SensorCalibration<T> calibration_ {};
    Quaternion<T>          orientation_ = Quaternion<T>::identity();
    Vec<T, 3>              gyro_bias_estimate_{};
    Vec<T, 3>              filtered_accel_ = Config::world_gravity_direction();
    Mat<T, 6, 6>           covariance_     = Mat<T, 6, 6>::identity() * static_cast<T>(0.1);
    OrientationEstimate<T> estimate_{};
    bool                   initialized_{};
    bool                   have_timestamp_{};
    bool                   heading_referenced_{};
    bool                   sensor_to_body_is_identity_{true};
    bool                   accel_bias_is_zero_{true};
    bool                   accel_scale_is_identity_{true};
    bool                   gyro_bias_is_zero_{true};
    bool                   gyro_scale_is_identity_{true};
    bool                   mag_bias_is_zero_{true};
    bool                   mag_soft_iron_is_identity_{true};
    bool                   accel_calibration_passthrough_{true};
    bool                   gyro_calibration_passthrough_{true};
    bool                   mag_calibration_passthrough_{true};
    bool                   have_mag_reference_norm_{};
    bool                   can_predict_forward_{};
    bool                   calibration_valid_{true};
    bool                   config_valid_{true};
    T                      last_timestamp_s_{};
    T                      state_timestamp_s_{};
    T                      estimated_drift_rad_{};
    T                      last_accel_confidence_{};
    T                      last_mag_confidence_{};
    T                      mag_reference_norm_{};
    Vec<T, 3>              last_body_rate_rad_per_s_{};

    /// @brief Recomputes calibration fast-path flags from the current runtime calibration.
    void refresh_calibration_flags() noexcept
    {
        calibration_valid_ = normalize_and_validate_calibration();
        if (!calibration_valid_)
        {
            sensor_to_body_is_identity_    = false;
            accel_bias_is_zero_            = false;
            accel_scale_is_identity_       = false;
            gyro_bias_is_zero_             = false;
            gyro_scale_is_identity_        = false;
            mag_bias_is_zero_              = false;
            mag_soft_iron_is_identity_     = false;
            accel_calibration_passthrough_ = false;
            gyro_calibration_passthrough_  = false;
            mag_calibration_passthrough_   = false;
            return;
        }

        sensor_to_body_is_identity_ = calibration_.sensor_to_body.is_identity();
        accel_bias_is_zero_         = calibration_.accel_bias.is_zero();
        accel_scale_is_identity_    = calibration_.accel_scale.is_one();
        gyro_bias_is_zero_          = calibration_.gyro_bias.is_zero();
        gyro_scale_is_identity_     = calibration_.gyro_scale.is_one();
        mag_bias_is_zero_           = calibration_.mag_bias.is_zero();
        mag_soft_iron_is_identity_  = calibration_.mag_soft_iron.is_identity();

        accel_calibration_passthrough_ = sensor_to_body_is_identity_ && accel_bias_is_zero_ && accel_scale_is_identity_;
        gyro_calibration_passthrough_  = sensor_to_body_is_identity_ && gyro_bias_is_zero_ && gyro_scale_is_identity_;
        mag_calibration_passthrough_   = sensor_to_body_is_identity_ && mag_bias_is_zero_ && mag_soft_iron_is_identity_;
    }

    /// @brief Rejects a malformed sample while preserving the last valid state.
    /// @param reason Status flag to add to the invalid, zero-confidence estimate.
    void reject_current_sample(StatusFlag reason) noexcept
    {
        set_flag(estimate_.flags, reason);
        if (!initialized_)
        {
            set_flag(estimate_.flags, StatusFlag::startup_not_initialized);
        }
        estimate_.orientation         = orientation_;
        estimate_.timestamp_s         = have_timestamp_ ? state_timestamp_s_ : T(0);
        estimate_.heading_referenced  = heading_referenced_;
        estimate_.estimated_drift_rad = estimated_drift_rad_;
        estimate_.observability       = current_observability();
        estimate_.confidence          = T(0);
        estimate_.quality             = SolutionQuality::invalid;
        estimate_.valid               = false;
        last_accel_confidence_        = T(0);
        last_mag_confidence_          = T(0);
        update_prediction_rate(Vec<T, 3>(), false);
    }

    /// @brief Returns whether a scalar configuration value is finite.
    /// @param value Scalar policy value to test.
    /// @return Whether value is neither infinity nor NaN.
    /// @retval true The scalar is finite.
    /// @retval false The scalar is infinite or NaN.
    [[nodiscard]] static auto scalar_is_finite(T value) noexcept -> bool { return std::isfinite(value); }

    /// @brief Returns whether a configuration axis is finite and non-degenerate.
    /// @param axis Policy direction vector to test.
    /// @return Whether the axis is finite and nonzero.
    /// @retval true The axis is usable as a direction.
    /// @retval false The axis is zero or non-finite.
    [[nodiscard]] static auto config_axis_is_valid(const Vec<T, 3>& axis) noexcept -> bool
    {
        return detail::is_usable_direction(axis);
    }

    /// @brief Validates the estimator's compile-time policy values.
    /// @return Whether configured axes, bounds, gains, and backend-specific noise gates are valid.
    /// @retval true All applicable policy validation checks pass.
    /// @retval false At least one applicable value or axis fails validation.
    [[nodiscard]] static auto validate_configuration() noexcept -> bool
    {
        if (!config_axis_is_valid(Config::body_down_axis()) || !config_axis_is_valid(Config::body_heading_axis()) ||
            !config_axis_is_valid(Config::world_gravity_direction()))
        {
            return false;
        }

        if (!scalar_is_finite(Config::min_dt_s) || !scalar_is_finite(Config::max_dt_s) ||
            !scalar_is_finite(Config::max_sample_age_s) || !scalar_is_finite(Config::expected_gravity_norm) ||
            !scalar_is_finite(Config::accel_norm_min) || !scalar_is_finite(Config::accel_norm_max) ||
            !scalar_is_finite(Config::gyro_norm_max) || !scalar_is_finite(Config::gravity_filter_alpha) ||
            !scalar_is_finite(Config::held_orientation_confidence) ||
            !scalar_is_finite(Config::stationary_gyro_norm_max) ||
            !scalar_is_finite(Config::stationary_accel_error_max) ||
            !scalar_is_finite(Config::drift_rate_without_heading_rad_per_s) ||
            !scalar_is_finite(Config::drift_confidence_limit_rad))
        {
            return false;
        }

        if (!(Config::min_dt_s > T(0)) || Config::max_dt_s < Config::min_dt_s || Config::max_sample_age_s < T(0) ||
            !(Config::expected_gravity_norm > T(0)) || !(Config::accel_norm_min > T(0)) ||
            Config::accel_norm_max < Config::accel_norm_min || !(Config::gyro_norm_max > T(0)) ||
            Config::gravity_filter_alpha < T(0) || Config::gravity_filter_alpha > T(1) ||
            Config::held_orientation_confidence < T(0) || Config::held_orientation_confidence > T(1) ||
            Config::stationary_gyro_norm_max < T(0) || Config::stationary_accel_error_max < T(0) ||
            Config::drift_rate_without_heading_rad_per_s < T(0) || !(Config::drift_confidence_limit_rad > T(0)))
        {
            return false;
        }

        if constexpr (Config::sensor_model == SensorModel::imu9 && Config::enable_mag_correction)
        {
            if (!config_axis_is_valid(Config::world_magnetic_reference()) ||
                !detail::has_horizontal_component(Config::world_magnetic_reference(),
                                                  Config::world_gravity_direction()) ||
                !scalar_is_finite(Config::expected_mag_norm) || !scalar_is_finite(Config::mag_norm_min) ||
                !scalar_is_finite(Config::mag_norm_max) || !scalar_is_finite(Config::mag_relative_norm_tolerance) ||
                !scalar_is_finite(Config::mag_reference_learning_alpha) ||
                !scalar_is_finite(Config::mag_alignment_max_error_rad))
            {
                return false;
            }

            if (!(Config::expected_mag_norm > T(0)) || !(Config::mag_norm_min > T(0)) ||
                Config::mag_norm_max < Config::mag_norm_min || Config::mag_relative_norm_tolerance < T(0) ||
                Config::mag_reference_learning_alpha < T(0) || Config::mag_reference_learning_alpha > T(1) ||
                Config::mag_alignment_max_error_rad < T(0))
            {
                return false;
            }
        }

        if constexpr (Config::backend == FusionBackend::mahony)
        {
            if (!scalar_is_finite(Config::kp_accel) || !scalar_is_finite(Config::kp_mag) ||
                !scalar_is_finite(Config::ki_gyro_bias))
            {
                return false;
            }

            return Config::kp_accel >= T(0) && Config::kp_mag >= T(0) && Config::ki_gyro_bias >= T(0);
        }

        if (!scalar_is_finite(Config::q_attitude) || !scalar_is_finite(Config::q_gyro_bias) ||
            !scalar_is_finite(Config::r_accel) || !scalar_is_finite(Config::r_mag) ||
            !scalar_is_finite(Config::accel_nis_gate) || !scalar_is_finite(Config::mag_nis_gate))
        {
            return false;
        }

        return Config::q_attitude > T(0) && Config::q_gyro_bias >= T(0) && Config::r_accel > T(0) &&
               Config::r_mag > T(0) && Config::accel_nis_gate > T(0) && Config::mag_nis_gate > T(0);
    }

    /// @brief Normalizes and validates runtime calibration values before use.
    /// @return Whether calibration values pass finite, magnitude, scale, and determinant checks.
    /// @retval true The mounting quaternion was normalized and calibration passed all checks.
    /// @retval false A check failed; the mounting quaternion may already have been normalized.
    auto normalize_and_validate_calibration() noexcept -> bool
    {
        if (!detail::is_finite(calibration_.sensor_to_body) || !detail::is_finite(calibration_.accel_bias) ||
            !detail::is_finite(calibration_.accel_scale) || !detail::is_finite(calibration_.gyro_bias) ||
            !detail::is_finite(calibration_.gyro_scale) || !detail::is_finite(calibration_.mag_bias) ||
            !detail::is_finite(calibration_.mag_soft_iron))
        {
            return false;
        }

        const T quaternion_norm_sq = calibration_.sensor_to_body.norm_squared();
        if (!std::isfinite(quaternion_norm_sq) || !(quaternion_norm_sq > std::numeric_limits<T>::epsilon()))
        {
            return false;
        }
        calibration_.sensor_to_body = calibration_.sensor_to_body.normalized();

        for (std::size_t i = 0; i < 3; ++i)
        {
            if (!(std::abs(calibration_.accel_scale[i]) > std::numeric_limits<T>::epsilon()) ||
                !(std::abs(calibration_.gyro_scale[i]) > std::numeric_limits<T>::epsilon()))
            {
                return false;
            }
        }

        return detail::matrix_determinant_is_invertible(calibration_.mag_soft_iron);
    }

    /// @brief Updates the cached body-rate used for short forward prediction.
    /// @param body_rate_rad_per_s Corrected body-frame angular rate in rad/s.
    /// @param valid Whether propagation supplied a usable rate; false clears and disables prediction.
    void update_prediction_rate(const Vec<T, 3>& body_rate_rad_per_s, bool valid) noexcept
    {
        if (valid && detail::is_finite(body_rate_rad_per_s))
        {
            last_body_rate_rad_per_s_ = body_rate_rad_per_s;
            can_predict_forward_      = true;
            return;
        }

        last_body_rate_rad_per_s_ = Vec<T, 3>();
        can_predict_forward_      = false;
    }

    /// @brief Checks whether a magnetometer sample is available under the current policy.
    /// @param mag Calibrated body-frame magnetic-field vector.
    /// @return Whether policy permits magnetic correction and the vector is usable.
    /// @retval true IMU9 magnetic correction is enabled and the vector is finite and nonzero.
    /// @retval false The channel is disabled or the vector is unusable.
    auto mag_is_available(const Vec<T, 3>& mag) const noexcept -> bool
    {
        if constexpr (Config::sensor_model != SensorModel::imu9 || !Config::enable_mag_correction)
        {
            return false;
        }

        return detail::is_usable_direction(mag);
    }

    /// @brief Scores magnetic-field strength against the learned or configured reference norm.
    /// @param norm Calibrated magnetic-field magnitude in deployment-specific units.
    /// @return Confidence in [0, 1]; zero for invalid/gated norms, one for an unrestricted initial bootstrap.
    auto mag_strength_confidence(T norm) const noexcept -> T
    {
        if (!std::isfinite(norm) || !(norm > T(0)))
        {
            return T(0);
        }
        if constexpr (requires { Config::enforce_mag_norm_limits; })
        {
            if (Config::enforce_mag_norm_limits && (norm < Config::mag_norm_min || norm > Config::mag_norm_max))
            {
                return T(0);
            }
            if (Config::enforce_mag_norm_limits && !have_mag_reference_norm_)
            {
                return detail::confidence_from_norm(norm, Config::expected_mag_norm, Config::mag_norm_min,
                                                    Config::mag_norm_max);
            }
        }

        if (have_mag_reference_norm_ && mag_reference_norm_ > T(0))
        {
            const T tolerance = std::max(Config::mag_relative_norm_tolerance, static_cast<T>(0.05));
            const T deviation = std::abs(norm - mag_reference_norm_) / mag_reference_norm_;
            if (deviation > tolerance)
            {
                return T(0);
            }
            return detail::saturate(T(1) - (deviation / tolerance));
        }

        return T(1);
    }

    /// @brief Scores magnetic direction consistency against the current heading estimate.
    /// @param mag Calibrated body-frame magnetic-field vector.
    /// @return Confidence in [0, 1], or one when heading/directional gating is not yet available.
    auto mag_alignment_confidence(const Vec<T, 3>& mag) const noexcept -> T
    {
        if (!initialized_ || !heading_referenced_)
        {
            return T(1);
        }

        const T max_error = Config::mag_alignment_max_error_rad;
        if (!(max_error > std::numeric_limits<T>::epsilon()))
        {
            return T(1);
        }

        const Vec<T, 3> expected_mag_body = orientation_.rotate_inverse(
            detail::normalized_or(Config::world_magnetic_reference(), Vec<T, 3>(T(1), T(0), T(0))));
        const Vec<T, 3> measured_mag_body = detail::normalized_or(mag, expected_mag_body);
        const T         cosine            = detail::clamp_unit(measured_mag_body.dot(expected_mag_body));
        const T         angle             = std::acos(cosine);
        if (angle > max_error)
        {
            return T(0);
        }

        return detail::saturate(T(1) - (angle / max_error));
    }

    /// @brief Evaluates magnetometer availability, confidence, and validity in one pass.
    /// @param mag Calibrated body-frame magnetic-field vector.
    /// @param accel Calibrated body-frame acceleration, used as gravity when it passes the acceleration gate.
    /// @return Availability, measured norm, combined strength/direction confidence, and gate acceptance.
    auto evaluate_mag_measurement(const Vec<T, 3>& mag,
                                  const Vec<T, 3>& accel) const noexcept -> detail::MagMeasurementEvaluation<T>
    {
        detail::MagMeasurementEvaluation<T> evaluation;
        evaluation.available = mag_is_available(mag);
        if (!evaluation.available)
        {
            return evaluation;
        }

        evaluation.norm = std::hypot(mag[0], mag[1], mag[2]);
        const Vec<T, 3> gravity_body =
            accel_is_valid(accel) ? accel : orientation_.rotate_inverse(Config::world_gravity_direction());
        if (!detail::has_horizontal_component(mag, gravity_body))
        {
            return evaluation;
        }
        const T strength_confidence  = mag_strength_confidence(evaluation.norm);
        const T alignment_confidence = mag_alignment_confidence(mag);
        evaluation.confidence        = strength_confidence * alignment_confidence;
        evaluation.valid             = evaluation.confidence > T(0);
        return evaluation;
    }

    /// @brief Updates the learned magnetic-field norm reference from a valid sample.
    /// @param norm Accepted positive finite magnetic magnitude; invalid input leaves the reference unchanged.
    void learn_mag_reference(T norm) noexcept
    {
        if (!std::isfinite(norm) || !(norm > T(0)))
        {
            return;
        }

        if (!have_mag_reference_norm_)
        {
            mag_reference_norm_      = norm;
            have_mag_reference_norm_ = true;
            return;
        }

        const T alpha       = detail::saturate(Config::mag_reference_learning_alpha);
        mag_reference_norm_ = mag_reference_norm_ * (T(1) - alpha) + norm * alpha;
    }

    /// @brief Applies runtime accelerometer calibration and mounting compensation.
    /// @param raw Sensor-frame acceleration in m/s^2 before runtime bias/scale correction.
    /// @return Calibrated body-frame acceleration in m/s^2.
    auto calibrate_accel(const Vec<T, 3>& raw) const noexcept -> Vec<T, 3>
    {
        if (accel_calibration_passthrough_)
        {
            return raw;
        }

        Vec<T, 3> corrected = raw;
        if (!accel_bias_is_zero_)
        {
            corrected -= calibration_.accel_bias;
        }
        if (!accel_scale_is_identity_)
        {
            corrected = corrected.hadamard(calibration_.accel_scale);
        }
        return sensor_to_body_is_identity_ ? corrected : calibration_.sensor_to_body.rotate(corrected);
    }

    /// @brief Applies runtime gyroscope calibration and mounting compensation.
    /// @param raw Sensor-frame angular rate in rad/s before runtime bias/scale correction.
    /// @return Calibrated body-frame angular rate in rad/s, before adaptive bias correction.
    auto calibrate_gyro(const Vec<T, 3>& raw) const noexcept -> Vec<T, 3>
    {
        if (gyro_calibration_passthrough_)
        {
            return raw;
        }

        Vec<T, 3> corrected = raw;
        if (!gyro_bias_is_zero_)
        {
            corrected -= calibration_.gyro_bias;
        }
        if (!gyro_scale_is_identity_)
        {
            corrected = corrected.hadamard(calibration_.gyro_scale);
        }
        return sensor_to_body_is_identity_ ? corrected : calibration_.sensor_to_body.rotate(corrected);
    }

    /// @brief Applies runtime magnetometer calibration and mounting compensation.
    /// @param raw Sensor-frame magnetic field in deployment-specific units.
    /// @return Bias/soft-iron-corrected body-frame magnetic field in the same units.
    auto calibrate_mag(const Vec<T, 3>& raw) const noexcept -> Vec<T, 3>
    {
        if (mag_calibration_passthrough_)
        {
            return raw;
        }

        Vec<T, 3> corrected = raw;
        if (!mag_bias_is_zero_)
        {
            corrected -= calibration_.mag_bias;
        }
        if (!mag_soft_iron_is_identity_)
        {
            corrected = calibration_.mag_soft_iron * corrected;
        }
        return sensor_to_body_is_identity_ ? corrected : calibration_.sensor_to_body.rotate(corrected);
    }

    /// @brief Checks whether an accelerometer sample is finite and within the configured norm window.
    /// @param accel Calibrated body-frame acceleration in m/s^2.
    /// @return Whether finite components and squared-norm bounds pass.
    /// @retval true The squared norm lies within the inclusive configured window.
    /// @retval false The vector is non-finite or outside the norm gate.
    auto accel_is_valid(const Vec<T, 3>& accel) const noexcept -> bool
    {
        if (detail::is_finite(accel)) [[likely]]
        {
            const T norm_squared = accel.length_squared();
            return norm_squared >= Config::accel_norm_min * Config::accel_norm_min &&
                   norm_squared <= Config::accel_norm_max * Config::accel_norm_max;
        }

        return false;
    }

    /// @brief Checks whether a gyroscope sample is finite and below the configured saturation limit.
    /// @param gyro Calibrated body-frame angular rate in rad/s.
    /// @return Whether finite components and the squared-norm upper bound pass.
    /// @retval true The finite rate is within the inclusive saturation bound.
    /// @retval false The vector is non-finite or exceeds the saturation bound.
    auto gyro_is_valid(const Vec<T, 3>& gyro) const noexcept -> bool
    {
        if (detail::is_finite(gyro)) [[likely]]
        {
            return gyro.length_squared() <= Config::gyro_norm_max * Config::gyro_norm_max;
        }

        return false;
    }

    /// @brief Checks whether a magnetometer sample passes the combined availability and confidence gates.
    /// @param mag Calibrated body-frame magnetic-field vector.
    /// @param accel Calibrated body-frame acceleration for the gravity-direction gate.
    /// @return Whether the magnetic evaluation accepts the measurement.
    /// @retval true Magnetic correction is available with positive combined confidence.
    /// @retval false Availability, horizontal-direction, strength, or alignment gating rejects the measurement.
    auto mag_is_valid(const Vec<T, 3>& mag, const Vec<T, 3>& accel) const noexcept -> bool
    {
        return evaluate_mag_measurement(mag, accel).valid;
    }

    /// @brief Detects whether the entity is stationary enough to adapt gyro bias safely.
    /// @param accel Calibrated body-frame acceleration in m/s^2.
    /// @param gyro Calibrated body-frame angular rate in rad/s.
    /// @return Whether gravity-norm error and gyro squared norm meet the stationary gates.
    /// @retval true Both stationary comparisons pass.
    /// @retval false At least one stationary comparison fails.
    auto is_stationary(const Vec<T, 3>& accel, const Vec<T, 3>& gyro) const noexcept -> bool
    {
        const T accel_norm = std::sqrt(accel.length_squared());
        return std::abs(accel_norm - Config::expected_gravity_norm) <= Config::stationary_accel_error_max &&
               gyro.length_squared() <= Config::stationary_gyro_norm_max * Config::stationary_gyro_norm_max;
    }

    /// @brief Initializes state from the first valid gravity or gravity-plus-magnetic measurement.
    /// @param accel Calibrated body-frame acceleration; must pass its gate for initialization.
    /// @param mag Calibrated body-frame magnetic field.
    /// @param mag_valid Whether the magnetic gates accepted mag; heading also requires policy support.
    void initialize_from_measurement(const Vec<T, 3>& accel, const Vec<T, 3>& mag, bool mag_valid) noexcept
    {
        if (initialized_) [[unlikely]]
        {
            return;
        }

        if (!accel_is_valid(accel)) [[unlikely]]
        {
            set_flag(estimate_.flags, StatusFlag::startup_not_initialized);
            return;
        }

        if constexpr (Config::sensor_model == SensorModel::imu9)
        {
            if (mag_valid && Config::enable_mag_correction)
            {
                orientation_ = detail::initialize_from_accel_and_mag(accel, mag, Config::world_gravity_direction(),
                                                                     Config::world_magnetic_reference());
                heading_referenced_ = true;
                learn_mag_reference(std::hypot(mag[0], mag[1], mag[2]));
            }
            else
            {
                orientation_        = detail::initialize_from_accel(accel, Config::world_gravity_direction());
                heading_referenced_ = false;
            }
        }
        else
        {
            orientation_        = detail::initialize_from_accel(accel, Config::world_gravity_direction());
            heading_referenced_ = false;
        }

        filtered_accel_ = accel;
        initialized_    = true;
    }

    /// @brief Updates heading observability and drift bookkeeping after one measurement step.
    /// @param has_absolute_heading Whether this update supplied absolute heading correction.
    /// @param dt Elapsed time in seconds; only positive intervals grow or reduce drift.
    void update_heading_state(bool has_absolute_heading, T dt) noexcept
    {
        if constexpr (Config::sensor_model == SensorModel::accel_only)
        {
            heading_referenced_  = false;
            estimated_drift_rad_ = T(0);
            return;
        }

        if (has_absolute_heading)
        {
            heading_referenced_ = true;
            if (dt > T(0))
            {
                estimated_drift_rad_ =
                    std::max(T(0), estimated_drift_rad_ - Config::drift_rate_without_heading_rad_per_s * dt);
            }
            return;
        }

        heading_referenced_ = false;
        if (dt > T(0))
        {
            estimated_drift_rad_ += Config::drift_rate_without_heading_rad_per_s * dt;
        }
        set_flag(estimate_.flags, StatusFlag::propagation_only);
    }

    /// @brief Applies a measurement-only correction when gyro propagation is unavailable.
    /// @param accel Calibrated body-frame acceleration in m/s^2.
    /// @param mag Calibrated body-frame magnetic field.
    /// @param gyro Calibrated body-frame angular rate, used for rejection diagnostics.
    /// @param accel_valid Whether the acceleration gate passed.
    /// @param mag_valid Whether the magnetic gates passed.
    /// @param gyro_valid Whether the gyro gate passed.
    /// @param dt Elapsed time in seconds for heading/drift bookkeeping.
    /// @return Whether an orientation correction was applied.
    /// @retval true The acceleration-enabled correction initialized or blended orientation.
    /// @retval false Acceleration is rejected or correction is disabled; orientation is held.
    auto apply_measurement_only_update(const Vec<T, 3>& accel, const Vec<T, 3>& mag, const Vec<T, 3>& gyro,
                                       bool accel_valid, bool mag_valid, bool gyro_valid, T dt) noexcept -> bool
    {
        if constexpr (Config::sensor_model != SensorModel::accel_only)
        {
            if (!gyro_valid)
            {
                set_flag(estimate_.flags, StatusFlag::gyro_rejected);
                flag_gyro_rejection(gyro);
            }
        }

        if (!accel_valid || !Config::enable_accel_correction)
        {
            update_heading_state(false, dt);
            return false;
        }

        Quaternion<T> target =
            (detail::initialize_from_accel(orientation_.rotate(accel), Config::world_gravity_direction()) *
             orientation_)
                .normalized();
        T blend =
            std::max(static_cast<T>(0.2), std::max(last_accel_confidence_, static_cast<T>(0.25)) * static_cast<T>(0.6));
        bool has_absolute_heading = false;

        if constexpr (Config::sensor_model == SensorModel::imu9)
        {
            if (mag_valid && Config::enable_mag_correction)
            {
                target = detail::initialize_from_accel_and_mag(accel, mag, Config::world_gravity_direction(),
                                                               Config::world_magnetic_reference());
                blend  = std::max(blend, std::max(last_mag_confidence_, static_cast<T>(0.25)) * static_cast<T>(0.6));
                learn_mag_reference(std::hypot(mag[0], mag[1], mag[2]));
                has_absolute_heading = true;
            }
        }

        orientation_    = initialized_ ? orientation_.slerp(target, detail::saturate(blend)).normalized() : target;
        filtered_accel_ = accel;
        initialized_    = true;
        update_heading_state(has_absolute_heading, dt);
        return true;
    }

    /// @brief Processes one accelerometer-only update path.
    /// @param accel Calibrated body-frame acceleration in m/s^2.
    /// @return Whether a new gravity-based orientation was computed.
    /// @retval true The acceleration gate passed and orientation was refreshed.
    /// @retval false Acceleration was rejected; orientation is held and confidence/flags are updated.
    auto update_accel_only(const Vec<T, 3>& accel) noexcept -> bool
    {
        if (!accel_is_valid(accel)) [[unlikely]]
        {
            flag_accel_rejection(accel);
            if (!initialized_)
            {
                set_flag(estimate_.flags, StatusFlag::startup_not_initialized);
            }
            // When already initialized, use held_orientation_confidence (if > 0) so the caller
            // receives quality=degraded rather than quality=invalid for the held frozen estimate.
            last_accel_confidence_ = initialized_ ? Config::held_orientation_confidence : T(0);
            last_mag_confidence_   = T(0);
            update_prediction_rate(Vec<T, 3>(), false);
            return false;
        }

        const T alpha          = detail::saturate(Config::gravity_filter_alpha);
        filtered_accel_        = initialized_ ? (filtered_accel_ * (T(1) - alpha) + accel * alpha) : accel;
        orientation_           = detail::initialize_from_accel(filtered_accel_, Config::world_gravity_direction());
        initialized_           = true;
        heading_referenced_    = false;
        estimated_drift_rad_   = T(0);
        last_accel_confidence_ = detail::confidence_from_norm(accel.length(), Config::expected_gravity_norm,
                                                              Config::accel_norm_min, Config::accel_norm_max);
        last_mag_confidence_   = T(0);
        update_prediction_rate(Vec<T, 3>(), false);
        return true;
    }

    /// @brief Sets the `accel_rejected` flag plus the sub-reason flag based on the rejection cause.
    /// @param accel Rejected calibrated acceleration used to distinguish free-fall and high-g events.
    void flag_accel_rejection(const Vec<T, 3>& accel) noexcept
    {
        set_flag(estimate_.flags, StatusFlag::accel_rejected);
        if (detail::is_finite(accel))
        {
            const T norm_squared = accel.length_squared();
            if (norm_squared < Config::accel_norm_min * Config::accel_norm_min)
            {
                set_flag(estimate_.flags, StatusFlag::freefall_detected);
            }
            else if (norm_squared > Config::accel_norm_max * Config::accel_norm_max)
            {
                set_flag(estimate_.flags, StatusFlag::high_linear_acceleration);
            }
        }
    }

    /// @brief Sets `high_rotation_rate` when a gyro sample is rejected due to exceeding the norm gate.
    /// @param gyro Rejected calibrated angular rate in rad/s.
    void flag_gyro_rejection(const Vec<T, 3>& gyro) noexcept
    {
        if (detail::is_finite(gyro) && gyro.length_squared() > Config::gyro_norm_max * Config::gyro_norm_max)
        {
            set_flag(estimate_.flags, StatusFlag::high_rotation_rate);
        }
    }

    /// @brief Processes one update using the Mahony-style correction backend.
    /// @param accel Calibrated body-frame acceleration in m/s^2.
    /// @param gyro Calibrated body-frame angular rate in rad/s.
    /// @param mag Calibrated body-frame magnetic field in deployment-specific units.
    /// @param dt Accepted propagation interval in seconds; zero selects initialization/measurement-only recovery.
    /// @return Whether orientation progressed by initialization, propagation, or measurement correction.
    /// @retval true The backend progressed orientation state.
    /// @retval false Initialization/correction was unavailable; orientation remains held.
    auto update_mahony(const Vec<T, 3>& accel, const Vec<T, 3>& gyro, const Vec<T, 3>& mag, T dt) noexcept -> bool
    {
        const bool accel_valid               = accel_is_valid(accel);
        const bool gyro_valid                = gyro_is_valid(gyro);
        const auto mag_measurement           = evaluate_mag_measurement(mag, accel);
        const bool mag_available             = mag_measurement.available;
        const bool initialized_before_update = initialized_;

        initialize_from_measurement(accel, mag, mag_measurement.valid);
        if (!initialized_)
        {
            last_accel_confidence_ = T(0);
            last_mag_confidence_   = T(0);
            update_prediction_rate(Vec<T, 3>(), false);
            return false;
        }

        const T alpha = detail::saturate(Config::gravity_filter_alpha);
        if (accel_valid)
        {
            filtered_accel_        = filtered_accel_ * (T(1) - alpha) + accel * alpha;
            last_accel_confidence_ = detail::confidence_from_norm(accel.length(), Config::expected_gravity_norm,
                                                                  Config::accel_norm_min, Config::accel_norm_max);
        }
        else
        {
            flag_accel_rejection(accel);
            last_accel_confidence_ = T(0);
        }

        bool mag_valid = false;
        if constexpr (Config::sensor_model == SensorModel::imu9)
        {
            mag_valid = mag_measurement.valid;
            if (mag_valid)
            {
                last_mag_confidence_ = mag_measurement.confidence;
                if (initialized_before_update)
                {
                    learn_mag_reference(mag_measurement.norm);
                }
            }
            else if (mag_measurement.available && Config::enable_mag_correction)
            {
                set_flag(estimate_.flags, StatusFlag::mag_rejected);
                last_mag_confidence_ = T(0);
            }
            else
            {
                last_mag_confidence_ = T(0);
            }
        }
        else
        {
            last_mag_confidence_ = T(0);
        }

        if ((dt > T(0)) && gyro_valid) [[likely]]
        {
            Vec<T, 3> correction{};
            if (accel_valid && Config::enable_accel_correction)
            {
                const Vec<T, 3> expected_gravity_body = orientation_.rotate_inverse(
                    detail::normalized_or(Config::world_gravity_direction(), Vec<T, 3>(T(0), T(0), T(-1))));
                const Vec<T, 3> measured_gravity_body = detail::normalized_or(filtered_accel_, expected_gravity_body);
                correction = correction + measured_gravity_body.cross(expected_gravity_body) *
                                              (Config::kp_accel * last_accel_confidence_);
            }

            if constexpr (Config::sensor_model == SensorModel::imu9)
            {
                if (mag_valid && Config::enable_mag_correction)
                {
                    const Vec<T, 3> expected_mag_body = orientation_.rotate_inverse(
                        detail::normalized_or(Config::world_magnetic_reference(), Vec<T, 3>(T(1), T(0), T(0))));
                    const Vec<T, 3> measured_mag_body = detail::normalized_or(mag, expected_mag_body);
                    correction                        = correction +
                                 measured_mag_body.cross(expected_mag_body) * (Config::kp_mag * last_mag_confidence_);
                    update_heading_state(true, dt);
                }
                else
                {
                    update_heading_state(false, dt);
                }
            }
            else
            {
                update_heading_state(false, dt);
            }

            if (Config::estimate_gyro_bias && is_stationary(accel_valid ? accel : filtered_accel_, gyro))
            {
                gyro_bias_estimate_ = gyro_bias_estimate_ - correction * (Config::ki_gyro_bias * dt);
            }

            const Vec<T, 3> corrected_gyro = gyro - gyro_bias_estimate_ + correction;
            orientation_ = (orientation_ * detail::small_angle_quaternion(corrected_gyro * dt)).normalized();
            update_prediction_rate(corrected_gyro, true);
            return true;
        }

        update_prediction_rate(gyro - gyro_bias_estimate_, gyro_valid);
        return apply_measurement_only_update(accel, mag, gyro, accel_valid, mag_valid, gyro_valid, dt);
    }

    /// @brief Processes one update using the multiplicative EKF backend.
    /// @param accel Calibrated body-frame acceleration in m/s^2.
    /// @param gyro Calibrated body-frame angular rate in rad/s.
    /// @param mag Calibrated body-frame magnetic field in deployment-specific units.
    /// @param dt Accepted propagation interval in seconds; zero permits initialization/gated recovery only.
    /// @return Whether initialization, finite propagation, or an accepted vector correction progressed state.
    /// @retval true At least one orientation-state operation succeeded.
    /// @retval false No orientation-state operation succeeded; diagnostics may still change.
    auto update_mekf(const Vec<T, 3>& accel, const Vec<T, 3>& gyro, const Vec<T, 3>& mag, T dt) noexcept -> bool
    {
        const bool accel_valid               = accel_is_valid(accel);
        const bool gyro_valid                = gyro_is_valid(gyro);
        const auto mag_measurement           = evaluate_mag_measurement(mag, accel);
        const bool mag_available             = mag_measurement.available;
        const bool initialized_before_update = initialized_;

        initialize_from_measurement(accel, mag, mag_measurement.valid);
        if (!initialized_)
        {
            last_accel_confidence_ = T(0);
            last_mag_confidence_   = T(0);
            update_prediction_rate(Vec<T, 3>(), false);
            return false;
        }

        if (accel_valid)
        {
            last_accel_confidence_ = detail::confidence_from_norm(accel.length(), Config::expected_gravity_norm,
                                                                  Config::accel_norm_min, Config::accel_norm_max);
        }
        else
        {
            flag_accel_rejection(accel);
            last_accel_confidence_ = T(0);
        }

        bool mag_valid = false;
        if constexpr (Config::sensor_model == SensorModel::imu9)
        {
            mag_valid = mag_measurement.valid;
            if (mag_valid)
            {
                last_mag_confidence_ = mag_measurement.confidence;
            }
            else if (mag_measurement.available && Config::enable_mag_correction)
            {
                set_flag(estimate_.flags, StatusFlag::mag_rejected);
                last_mag_confidence_ = T(0);
            }
            else
            {
                last_mag_confidence_ = T(0);
            }
        }
        else
        {
            last_mag_confidence_ = T(0);
        }

        bool state_updated = !initialized_before_update;
        if (!gyro_valid)
        {
            set_flag(estimate_.flags, StatusFlag::gyro_rejected);
            flag_gyro_rejection(gyro);
        }
        if ((dt > T(0)) && gyro_valid) [[likely]]
        {
            const Vec<T, 3>     omega = gyro - gyro_bias_estimate_;
            const Quaternion<T> predicted_orientation =
                (orientation_ * detail::small_angle_quaternion(omega * dt)).normalized();

            Mat<T, 6, 6>       f         = Mat<T, 6, 6>::identity();
            const Mat<T, 3, 3> omega_hat = detail::skew(omega);
            for (std::size_t row = 0; row < 3; ++row)
            {
                for (std::size_t col = 0; col < 3; ++col)
                {
                    f(row, col) -= omega_hat(row, col) * dt;
                }
                if constexpr (Config::estimate_gyro_bias)
                {
                    f(row, row + 3) = -dt;
                }
            }

            const Mat<T, 6, 6> predicted_covariance =
                (f * covariance_).multiply_transpose(f) +
                detail::diagonal_process_covariance(Config::q_attitude,
                                                    Config::estimate_gyro_bias ? Config::q_gyro_bias : T(0), dt);
            if (predicted_covariance.is_finite() && std::isfinite(predicted_orientation.w()) &&
                std::isfinite(predicted_orientation.x()) && std::isfinite(predicted_orientation.y()) &&
                std::isfinite(predicted_orientation.z()))
            {
                orientation_  = predicted_orientation;
                covariance_   = predicted_covariance;
                state_updated = true;
            }
        }

        if (accel_valid && Config::enable_accel_correction && initialized_before_update)
        {
            const bool accel_update_accepted = apply_vector_measurement_update(
                detail::normalized_or(accel, Config::world_gravity_direction()),
                detail::normalized_or(Config::world_gravity_direction(), Vec<T, 3>(T(0), T(0), T(-1))), Config::r_accel,
                Config::accel_nis_gate);
            if (!accel_update_accepted)
            {
                flag_accel_rejection(accel);
                last_accel_confidence_ = T(0);
            }
            state_updated = state_updated || accel_update_accepted;
        }

        bool heading_accepted = !initialized_before_update && mag_valid;
        if constexpr (Config::sensor_model == SensorModel::imu9)
        {
            if (mag_valid && Config::enable_mag_correction && initialized_before_update)
            {
                heading_accepted = apply_vector_measurement_update(
                    detail::normalized_or(mag, Config::world_magnetic_reference()),
                    detail::normalized_or(Config::world_magnetic_reference(), Vec<T, 3>(T(1), T(0), T(0))),
                    Config::r_mag, Config::mag_nis_gate);
                if (heading_accepted)
                {
                    learn_mag_reference(mag_measurement.norm);
                }
                else
                {
                    set_flag(estimate_.flags, StatusFlag::mag_rejected);
                    last_mag_confidence_ = T(0);
                }
                state_updated = state_updated || heading_accepted;
            }
        }
        update_heading_state(heading_accepted, dt);
        update_prediction_rate(gyro - gyro_bias_estimate_, gyro_valid && state_updated);
        return state_updated;
    }

    /// @brief Applies one vector measurement update to the MEKF state and covariance.
    /// @param measured_body Measured unit direction in the body frame.
    /// @param reference_world Corresponding unit reference direction in the world frame.
    /// @param variance Isotropic measurement variance for the normalized vector.
    /// @param nis_gate Maximum accepted normalized innovation squared.
    /// @return Whether the transactional vector correction was accepted.
    /// @retval true Orientation, allowed bias correction, and reset-transformed Joseph covariance were committed.
    /// @retval false Innovation solve, gating, or finite/covariance checks failed; those states are unchanged.
    auto apply_vector_measurement_update(const Vec<T, 3>& measured_body, const Vec<T, 3>& reference_world, T variance,
                                         T nis_gate) noexcept -> bool
    {
        const Vec<T, 3> predicted_body = orientation_.rotate_inverse(reference_world);
        const Vec<T, 3> residual       = measured_body - predicted_body;

        // H = [skew(predicted_body), 0], R = variance * I.
        const auto   h = detail::skew(predicted_body);
        Mat<T, 6, 3> k;
        for (std::size_t row = 0; row < 6; ++row)
        {
            for (std::size_t col = 0; col < 3; ++col)
            {
                for (std::size_t inner = 0; inner < 3; ++inner)
                {
                    k(row, col) += covariance_(row, inner) * h(col, inner);
                }
            }
        }
        auto innovation = h * k.template block<3, 3>(0, 0);
        for (std::size_t index = 0; index < 3; ++index)
        {
            innovation(index, index) += variance;
        }
        microla::detail::RightSolver<T, 3> solver;
        if (!solver.factor_checked(innovation))
        {
            return false;
        }

        const T nis = solver.normalized_innovation_squared(residual);
        if (!std::isfinite(nis) || nis > nis_gate || !solver.solve_right(k))
        {
            return false;
        }

        if constexpr (!Config::estimate_gyro_bias)
        {
            for (std::size_t row = 3; row < 6; ++row)
            {
                for (std::size_t col = 0; col < 3; ++col)
                {
                    k(row, col) = T(0);
                }
            }
        }
        const Vec<T, 6> delta = k * residual;
        const Vec<T, 3> delta_theta(delta[0], delta[1], delta[2]);
        const Vec<T, 3> delta_bias(delta[3], delta[4], delta[5]);
        const T         angle_squared  = delta_theta.length_squared();
        const Vec<T, 3> candidate_bias = gyro_bias_estimate_ + delta_bias;
        if (!delta.is_finite() || !candidate_bias.is_finite() || !std::isfinite(angle_squared))
        {
            return false;
        }
        const Quaternion<T> candidate_orientation =
            (orientation_ * detail::small_angle_quaternion(delta_theta)).normalized();
        if (!std::isfinite(candidate_orientation.w()) || !std::isfinite(candidate_orientation.x()) ||
            !std::isfinite(candidate_orientation.y()) || !std::isfinite(candidate_orientation.z()))
        {
            return false;
        }

        auto       ikh = Mat<T, 6, 6>::identity();
        const auto kh  = k * h;
        for (std::size_t row = 0; row < 6; ++row)
        {
            for (std::size_t col = 0; col < 3; ++col)
            {
                ikh(row, col) -= kh(row, col);
            }
        }
        // Retain Joseph form and scale before the dot product, as in K R K^T.
        auto candidate_covariance = (ikh * covariance_).multiply_transpose(ikh);
        candidate_covariance += (k * variance).multiply_transpose(k);
        T skew_coefficient;
        T square_coefficient;
        if (angle_squared < static_cast<T>(1e-4))
        {
            skew_coefficient   = static_cast<T>(0.5) - angle_squared / T(24) + angle_squared * angle_squared / T(720);
            square_coefficient = T(1) / T(6) - angle_squared / T(120) + angle_squared * angle_squared / T(5040);
        }
        else
        {
            const T angle      = std::sqrt(angle_squared);
            skew_coefficient   = (T(1) - std::cos(angle)) / angle_squared;
            square_coefficient = (angle - std::sin(angle)) / (angle_squared * angle);
        }
        const Mat<T, 3, 3> correction_hat = detail::skew(delta_theta);
        const Mat<T, 3, 3> attitude_reset = Mat<T, 3, 3>::identity() - correction_hat * skew_coefficient +
                                            correction_hat * correction_hat * square_coefficient;
        detail::reset_attitude_covariance(candidate_covariance, attitude_reset);
        for (std::size_t row = 0; row < 6; ++row)
        {
            if (candidate_covariance(row, row) < T(0))
            {
                return false;
            }
            for (std::size_t col = row + 1; col < 6; ++col)
            {
                const T symmetric = candidate_covariance(row, col) * static_cast<T>(0.5) +
                                    candidate_covariance(col, row) * static_cast<T>(0.5);
                candidate_covariance(row, col) = symmetric;
                candidate_covariance(col, row) = symmetric;
            }
        }
        if (!candidate_covariance.is_finite())
        {
            return false;
        }
        orientation_        = candidate_orientation;
        gyro_bias_estimate_ = candidate_bias;
        covariance_         = candidate_covariance;
        return true;
    }

    /// @brief Derives the current observability class from initialization and heading state.
    /// @return none before initialization, tilt_only for accel-only, otherwise full_3d or heading_with_drift.
    [[nodiscard]] auto current_observability() const noexcept -> Observability
    {
        if (!initialized_)
        {
            return Observability::none;
        }
        if constexpr (Config::sensor_model == SensorModel::accel_only)
        {
            return Observability::tilt_only;
        }
        if constexpr (Config::sensor_model == SensorModel::imu9)
        {
            return heading_referenced_ ? Observability::full_3d : Observability::heading_with_drift;
        }
        return Observability::heading_with_drift;
    }

    /// @brief Computes entity confidence from measurement confidence and drift penalties.
    /// @param accel_confidence Acceleration measurement confidence in [0, 1].
    /// @param mag_confidence Magnetic measurement confidence in [0, 1].
    /// @return Saturated confidence in [0, 1], or zero before initialization.
    [[nodiscard]] auto current_confidence(T accel_confidence, T mag_confidence) const noexcept -> T
    {
        if (!initialized_)
        {
            return T(0);
        }

        T confidence = static_cast<T>(0.95);
        if constexpr (Config::sensor_model == SensorModel::accel_only)
        {
            confidence *= accel_confidence;
        }
        else
        {
            confidence *= std::max(accel_confidence, static_cast<T>(0.5));
            if constexpr (Config::sensor_model == SensorModel::imu9)
            {
                confidence *=
                    heading_referenced_ ? std::max(mag_confidence, static_cast<T>(0.5)) : static_cast<T>(0.75);
            }
            else
            {
                confidence *= static_cast<T>(0.8);
            }
        }

        if (estimated_drift_rad_ > T(0))
        {
            confidence *= detail::saturate(T(1) - (estimated_drift_rad_ / Config::drift_confidence_limit_rad));
        }

        return detail::saturate(confidence);
    }
};

/// @tparam T Floating-point type for sensor values, timestamps, and calculations.
/// @brief Combine two entity orientations into time-aligned relative angles and diagnostics.
/// @tparam LeftConfig Left entity's compile-time orientation policy.
/// @tparam RightConfig Right entity's compile-time orientation policy.
/// @tparam RelativeConfig Relative output, reference, alignment, observability, and confidence policy.
template<typename T, typename LeftConfig, typename RightConfig, typename RelativeConfig = DefaultRelativeAngleConfig<T>>
class RelativeAngleEstimator
{
public:
    using LeftEstimator  = OrientationEstimator<T, LeftConfig>;
    using RightEstimator = OrientationEstimator<T, RightConfig>;
    using LeftSample     = typename LeftEstimator::Sample;
    using RightSample    = typename RightEstimator::Sample;

    /// @brief Creates a relative estimator with default-initialized left and right entities.
    RelativeAngleEstimator() noexcept = default;

    static_assert(std::is_floating_point<T>::value, "RelativeAngleEstimator requires a floating-point scalar type.");
    static_assert(
        RelativeConfig::allow_drift_with_quality_flags ||
            !detail::output_requires_heading(RelativeConfig::default_output) ||
            (detail::has_absolute_heading_capability<LeftConfig>() &&
             detail::has_absolute_heading_capability<RightConfig>()),
        "The selected default output requires heading observability, but the policy forbids drift-enabled outputs.");

    /// @brief Updates the left entity estimator.
    /// @param sample Left sensor-frame sample in the shared timestamp origin.
    void update_left(const LeftSample& sample) noexcept { left_.update(sample); }

    /// @brief Updates the right entity estimator.
    /// @param sample Right sensor-frame sample in the shared timestamp origin.
    void update_right(const RightSample& sample) noexcept { right_.update(sample); }

    /// @brief Resets both entity estimators and clears any captured reference pose.
    void reset() noexcept
    {
        left_.reset();
        right_.reset();
        reference_pose_  = Quaternion<T>::identity();
        reference_valid_ = false;
    }

    /// @brief Sets the left-entity runtime calibration and clears the captured reference pose.
    /// @param calibration Left calibration to validate/store; resets the left estimator.
    void set_left_calibration(const SensorCalibration<T>& calibration) noexcept
    {
        left_.set_calibration(calibration);
        clear_reference_pose();
    }

    /// @brief Sets the right-entity runtime calibration and clears the captured reference pose.
    /// @param calibration Right calibration to validate/store; resets the right estimator.
    void set_right_calibration(const SensorCalibration<T>& calibration) noexcept
    {
        right_.set_calibration(calibration);
        clear_reference_pose();
    }

    /// @brief Changes the left timestamp origin without resetting orientation state.
    /// @param timestamp_s New left last-processed timestamp in seconds; keep both entities' origins consistent.
    /// @return Whether the left estimator accepted the new timestamp.
    /// @retval true The finite timestamp was applied while preserving held-state age.
    /// @retval false The timestamp is non-finite; state is unchanged.
    auto rebase_left_timestamp(T timestamp_s) noexcept -> bool { return left_.rebase_timestamp(timestamp_s); }

    /// @brief Changes the right timestamp origin without resetting orientation state.
    /// @param timestamp_s New right last-processed timestamp in seconds; keep both entities' origins consistent.
    /// @return Whether the right estimator accepted the new timestamp.
    /// @retval true The finite timestamp was applied while preserving held-state age.
    /// @retval false The timestamp is non-finite; state is unchanged.
    auto rebase_right_timestamp(T timestamp_s) noexcept -> bool { return right_.rebase_timestamp(timestamp_s); }

    /// @brief Captures the current relative pose as the neutral reference.
    /// @return Whether both current entity estimates permit reference capture.
    /// @retval true Both estimates are valid and the latest-time-aligned relative pose was stored.
    /// @retval false An entity estimate is invalid; any previous reference is retained.
    auto capture_reference_pose() noexcept -> bool
    {
        const OrientationEstimate<T>& left_estimate  = left_.estimate();
        const OrientationEstimate<T>& right_estimate = right_.estimate();
        if (!left_estimate.valid || !right_estimate.valid) [[unlikely]]
        {
            return false;
        }

        reference_pose_  = relative_orientation_at(std::max(left_estimate.timestamp_s, right_estimate.timestamp_s));
        reference_valid_ = true;
        return true;
    }

    /// @brief Clears the captured neutral reference pose.
    void clear_reference_pose() noexcept
    {
        reference_pose_  = Quaternion<T>::identity();
        reference_valid_ = false;
    }

    /// @brief Computes the relative result using the compile-time default scalar mode.
    /// @return Relative angles in radians and quality/status metadata; inspect valid before publishing.
    [[nodiscard]] auto compute() const noexcept -> RelativeAngleResult<T>
    {
        return compute_impl(RelativeConfig::default_output);
    }

    /// @brief Computes the relative result using a caller-selected scalar mode.
    /// @param mode Scalar output to extract; requires runtime overrides in RelativeConfig.
    /// @return Relative result with the requested primary angle and its validity/observability diagnostics.
    [[nodiscard]] auto compute_scalar(PrimaryScalarOutput mode) const noexcept -> RelativeAngleResult<T>
    {
        static_assert(RelativeConfig::allow_runtime_output_override,
                      "This relative-angle policy disables runtime output-mode overrides.");
        return compute_impl(mode);
    }

    /// @brief Returns the left entity estimator.
    /// @return Const reference to the owned left estimator.
    [[nodiscard]] auto left_estimator() const noexcept -> const LeftEstimator& { return left_; }

    /// @brief Returns the right entity estimator.
    /// @return Const reference to the owned right estimator.
    [[nodiscard]] auto right_estimator() const noexcept -> const RightEstimator& { return right_; }

private:
    LeftEstimator      left_{};
    RightEstimator     right_{};
    Quaternion<T>      reference_pose_ = Quaternion<T>::identity();
    bool               reference_valid_{};
    static constexpr T frame_alignment_min_cosine_      = static_cast<T>(0.9998476951563913);
    static constexpr T hinge_axis_alignment_min_cosine_ = static_cast<T>(0.7071067811865476);

    /// @brief Compute relative orientation with bounded prediction to a shared timestamp.
    /// @param timestamp_s Alignment timestamp in seconds in the entities' common origin.
    /// @return Normalized inverse(left) * right using predicted or held body-to-world states.
    [[nodiscard]] auto relative_orientation_at(T timestamp_s) const noexcept -> Quaternion<T>
    {
        const Quaternion<T> left_orientation =
            left_.predict_orientation(timestamp_s, RelativeConfig::max_alignment_horizon_s);
        const Quaternion<T> right_orientation =
            right_.predict_orientation(timestamp_s, RelativeConfig::max_alignment_horizon_s);
        return (left_orientation.inverse_unit() * right_orientation).normalized();
    }

    /// @brief Check a scalar relative-policy value for finiteness.
    /// @param value Scalar to inspect.
    /// @return Whether value is neither infinity nor NaN.
    /// @retval true The value is finite.
    /// @retval false The value is infinity or NaN.
    [[nodiscard]] static auto scalar_is_finite(T value) noexcept -> bool { return std::isfinite(value); }

    /// @brief Check a relative-policy direction for finite, nonzero components.
    /// @param axis Direction to inspect.
    /// @return Whether the axis is usable as a direction.
    /// @retval true The axis is finite and nonzero.
    /// @retval false The axis is zero or non-finite.
    [[nodiscard]] static auto axis_is_valid(const Vec<T, 3>& axis) noexcept -> bool
    {
        return detail::is_usable_direction(axis);
    }

    /// @brief Identify scalar modes requiring the paired hinge-axis policy.
    /// @param mode Scalar output mode.
    /// @return Whether the mode is hinge_twist or swing_angle.
    /// @retval true The mode uses hinge-axis decomposition.
    /// @retval false The mode does not use hinge-axis decomposition.
    [[nodiscard]] static auto uses_hinge_axis(PrimaryScalarOutput mode) noexcept -> bool
    {
        return mode == PrimaryScalarOutput::hinge_twist || mode == PrimaryScalarOutput::swing_angle;
    }

    /// @brief Validate relative-policy bounds and axes required by a mode.
    /// @param mode Scalar mode determining the required heading and hinge axes.
    /// @return Whether all applicable policy checks pass.
    /// @retval true Timing/confidence bounds and required axes are valid.
    /// @retval false At least one applicable bound or axis is invalid.
    [[nodiscard]] static auto policy_is_valid(PrimaryScalarOutput mode) noexcept -> bool
    {
        if (!scalar_is_finite(RelativeConfig::max_pair_skew_s) ||
            !scalar_is_finite(RelativeConfig::max_alignment_horizon_s) ||
            !scalar_is_finite(RelativeConfig::min_confidence_to_publish) ||
            !scalar_is_finite(RelativeConfig::nominal_drift_limit_rad))
        {
            return false;
        }

        if (RelativeConfig::max_pair_skew_s < T(0) || RelativeConfig::max_alignment_horizon_s < T(0) ||
            RelativeConfig::min_confidence_to_publish < T(0) || RelativeConfig::min_confidence_to_publish > T(1) ||
            !(RelativeConfig::nominal_drift_limit_rad > T(0)))
        {
            return false;
        }

        if (!axis_is_valid(LeftConfig::body_down_axis()) || !axis_is_valid(RightConfig::body_down_axis()))
        {
            return false;
        }

        if (detail::output_requires_heading(mode) &&
            (!axis_is_valid(LeftConfig::body_heading_axis()) || !axis_is_valid(RightConfig::body_heading_axis())))
        {
            return false;
        }

        return !uses_hinge_axis(mode) ||
               (axis_is_valid(RelativeConfig::hinge_axis_left()) && axis_is_valid(RelativeConfig::hinge_axis_right()));
    }

    /// @brief Check that the entities use aligned world reference directions.
    /// @param mode Scalar mode determining whether absolute magnetic references must also agree.
    /// @return Whether configured gravity and applicable magnetic directions meet the alignment gate.
    /// @retval true Applicable world references are aligned within the configured cosine threshold.
    /// @retval false Gravity or a required magnetic-reference alignment fails.
    [[nodiscard]] static auto frames_are_consistent(PrimaryScalarOutput mode) noexcept -> bool
    {
        const T gravity_alignment = detail::direction_cosine(LeftConfig::world_gravity_direction(),
                                                             RightConfig::world_gravity_direction(), T(-1));
        if (gravity_alignment < frame_alignment_min_cosine_)
        {
            return false;
        }

        if (detail::output_requires_heading(mode) && detail::has_absolute_heading_capability<LeftConfig>() &&
            detail::has_absolute_heading_capability<RightConfig>())
        {
            const T magnetic_alignment = detail::direction_cosine(LeftConfig::world_magnetic_reference(),
                                                                  RightConfig::world_magnetic_reference(), T(-1));
            if (magnetic_alignment < frame_alignment_min_cosine_)
            {
                return false;
            }
        }

        return true;
    }

    /// @brief Mark a relative result invalid for a configuration or frame inconsistency.
    /// @param result Result whose primary flags, observability, quality, and validity are updated.
    /// @param heading_related Whether heading_unobservable is also added to the flags.
    static void reject_invalid_configuration(RelativeAngleResult<T>& result, bool heading_related) noexcept
    {
        set_flag(result.primary.flags, StatusFlag::configuration_invalid);
        set_flag(result.primary.flags, StatusFlag::output_not_supported);
        if (heading_related)
        {
            set_flag(result.primary.flags, StatusFlag::heading_unobservable);
        }
        result.primary.observability = Observability::none;
        result.primary.quality       = SolutionQuality::invalid;
        result.primary.valid         = false;
        result.valid                 = false;
    }

    /// @brief Resolve a shared hinge axis expressed in the left body frame.
    /// @param right_to_left Physical relative orientation before reference adjustment.
    /// @param axis_left Destination for the normalized, sign-aligned average axis; unchanged on failure.
    /// @return Whether usable paired hinge axes pass the alignment gate.
    /// @retval true The resolved left-frame axis was written.
    /// @retval false An axis is unusable or the transformed axes disagree beyond the gate.
    [[nodiscard]] static auto resolve_hinge_axis_left(const Quaternion<T>& right_to_left,
                                                      Vec<T, 3>&           axis_left) noexcept -> bool
    {
        if (!axis_is_valid(RelativeConfig::hinge_axis_left()) || !axis_is_valid(RelativeConfig::hinge_axis_right()))
        {
            return false;
        }

        const Vec<T, 3> left_axis =
            detail::normalized_or(RelativeConfig::hinge_axis_left(), Vec<T, 3>(T(0), T(0), T(1)));
        Vec<T, 3> right_axis_left =
            right_to_left.rotate(detail::normalized_or(RelativeConfig::hinge_axis_right(), left_axis));
        if (!axis_is_valid(right_axis_left))
        {
            return false;
        }

        right_axis_left        = detail::normalized_or(right_axis_left, left_axis);
        const T axis_alignment = std::abs(left_axis.dot(right_axis_left));
        if (axis_alignment < hinge_axis_alignment_min_cosine_)
        {
            return false;
        }

        if (left_axis.dot(right_axis_left) < T(0))
        {
            right_axis_left = -right_axis_left;
        }

        axis_left = detail::normalized_or(left_axis + right_axis_left, left_axis);
        return true;
    }

    /// @brief Computes the full relative result for a selected scalar output mode.
    /// @param mode Primary scalar output mode.
    /// @return Aligned/reference-adjusted relative angles and diagnostics, possibly invalid or degraded.
    [[nodiscard]] auto compute_impl(PrimaryScalarOutput mode) const noexcept -> RelativeAngleResult<T>
    {
        RelativeAngleResult<T> result;
        result.left_entity      = left_.estimate();
        result.right_entity     = right_.estimate();
        result.primary.mode     = mode;
        result.reference_active = reference_valid_ && RelativeConfig::apply_reference_pose;

        const bool requires_heading = detail::output_requires_heading(mode);
        const bool entities_valid =
            requires_heading ? result.left_entity.valid && result.right_entity.valid
                             : result.left_entity.tilt_confidence > T(0) && result.right_entity.tilt_confidence > T(0);
        if (!entities_valid)
        {
            result.primary.flags         = result.left_entity.flags | result.right_entity.flags;
            result.primary.quality       = SolutionQuality::invalid;
            result.primary.observability = Observability::none;
            return result;
        }

        result.primary.flags = result.left_entity.flags | result.right_entity.flags;

        if (!policy_is_valid(mode) || !frames_are_consistent(mode))
        {
            reject_invalid_configuration(result, detail::output_requires_heading(mode));
            return result;
        }

        const T latest_time  = std::max(result.left_entity.timestamp_s, result.right_entity.timestamp_s);
        const T left_age     = latest_time - result.left_entity.timestamp_s;
        const T right_age    = latest_time - result.right_entity.timestamp_s;
        result.sample_skew_s = std::abs(result.left_entity.timestamp_s - result.right_entity.timestamp_s);

        if (left_age > LeftConfig::max_sample_age_s)
        {
            set_flag(result.primary.flags, StatusFlag::left_sample_stale);
        }
        if (right_age > RightConfig::max_sample_age_s)
        {
            set_flag(result.primary.flags, StatusFlag::right_sample_stale);
        }
        if (result.sample_skew_s > RelativeConfig::max_pair_skew_s)
        {
            set_flag(result.primary.flags, StatusFlag::pair_time_skew_exceeded);
        }

        const Quaternion<T> left_orientation =
            left_.predict_orientation(latest_time, RelativeConfig::max_alignment_horizon_s);
        const Quaternion<T> right_orientation =
            right_.predict_orientation(latest_time, RelativeConfig::max_alignment_horizon_s);

        const Quaternion<T> right_to_left     = relative_orientation_at(latest_time);
        const bool          reference_applied = result.reference_active;
        const Quaternion<T> q_left_to_right =
            reference_applied ? (reference_pose_.inverse_unit() * right_to_left).normalized() : right_to_left;
        result.q_left_to_right    = q_left_to_right;
        result.relative_euler_rad = q_left_to_right.to_euler();

        const Vec<T, 3> world_up =
            detail::normalized_or(-LeftConfig::world_gravity_direction(), Vec<T, 3>(T(0), T(0), T(1)));
        const Vec<T, 3> left_down =
            reference_applied ? LeftConfig::body_down_axis() : left_orientation.rotate(LeftConfig::body_down_axis());
        const Vec<T, 3> right_down           = reference_applied ? q_left_to_right.rotate(RightConfig::body_down_axis())
                                                                 : right_orientation.rotate(RightConfig::body_down_axis());
        const Vec<T, 3> heading_plane_normal = reference_applied ? -LeftConfig::body_down_axis() : world_up;
        const Vec<T, 3> left_heading =
            detail::project_onto_plane(reference_applied ? LeftConfig::body_heading_axis()
                                                         : left_orientation.rotate(LeftConfig::body_heading_axis()),
                                       heading_plane_normal);
        const Vec<T, 3> right_heading =
            detail::project_onto_plane(reference_applied ? q_left_to_right.rotate(RightConfig::body_heading_axis())
                                                         : right_orientation.rotate(RightConfig::body_heading_axis()),
                                       heading_plane_normal);
        Vec<T, 3> hinge_axis_left =
            detail::normalized_or(RelativeConfig::hinge_axis_left(), Vec<T, 3>(T(0), T(0), T(1)));
        const bool hinge_axes_consistent = resolve_hinge_axis_left(right_to_left, hinge_axis_left);
        // The adjusted rotation is expressed in the neutral right frame, not the physical left frame.
        const Vec<T, 3> hinge_axis =
            reference_applied ? reference_pose_.rotate_inverse(hinge_axis_left) : hinge_axis_left;

        result.shortest_3d_angle_rad = detail::shortest_angle_from_quaternion(q_left_to_right);
        result.tilt_angle_rad        = detail::normalized_or(left_down, LeftConfig::body_down_axis())
                                    .angle(detail::normalized_or(right_down, RightConfig::body_down_axis()));
        result.heading_delta_rad =
            (left_heading.length_squared() > std::numeric_limits<T>::epsilon() &&
             right_heading.length_squared() > std::numeric_limits<T>::epsilon())
                ? detail::normalized_or(left_heading, Vec<T, 3>(T(1), T(0), T(0)))
                      .signed_angle(detail::normalized_or(right_heading, Vec<T, 3>(T(1), T(0), T(0))),
                                    heading_plane_normal)
                : T(0);
        result.hinge_twist_rad = detail::twist_angle_about_axis(q_left_to_right, hinge_axis);
        result.swing_angle_rad = detail::swing_angle_about_axis(q_left_to_right, hinge_axis);

        if (detail::output_requires_heading(mode) &&
            (!detail::is_usable_direction(left_heading) || !detail::is_usable_direction(right_heading)))
        {
            reject_invalid_configuration(result, true);
            return result;
        }

        if (uses_hinge_axis(mode) && !hinge_axes_consistent)
        {
            reject_invalid_configuration(result, false);
            return result;
        }

        const Observability pair_observability =
            detail::combined_observability(result.left_entity.observability, result.right_entity.observability);
        result.primary.observability = effective_output_observability(mode, pair_observability);

        if (result.primary.observability == Observability::none)
        {
            set_flag(result.primary.flags, StatusFlag::heading_unobservable);
            set_flag(result.primary.flags, StatusFlag::output_not_supported);
            result.primary.quality = SolutionQuality::invalid;
            result.primary.valid   = false;
            result.valid           = false;
            return result;
        }

        result.primary.estimated_drift_rad = requires_heading ? std::hypot(result.left_entity.estimated_drift_rad,
                                                                           result.right_entity.estimated_drift_rad)
                                                              : T(0);

        if (result.primary.estimated_drift_rad > RelativeConfig::nominal_drift_limit_rad)
        {
            set_flag(result.primary.flags, StatusFlag::drift_exceeds_nominal);
        }

        result.primary.angle_rad = extract_scalar(mode, result);

        T confidence = requires_heading ? result.left_entity.confidence * result.right_entity.confidence
                                        : result.left_entity.tilt_confidence * result.right_entity.tilt_confidence;
        if (result.sample_skew_s > RelativeConfig::max_pair_skew_s)
        {
            confidence *= static_cast<T>(0.5);
        }
        if (result.primary.observability == Observability::heading_with_drift)
        {
            confidence *= static_cast<T>(0.8);
        }
        confidence *=
            detail::saturate(T(1) - (result.primary.estimated_drift_rad / RelativeConfig::nominal_drift_limit_rad));
        result.primary.confidence = detail::saturate(confidence);
        result.primary.quality    = detail::quality_from_confidence(result.primary.confidence, result.primary.flags);
        result.primary.valid      = result.primary.confidence >= RelativeConfig::min_confidence_to_publish &&
                               result.primary.quality != SolutionQuality::invalid;
        result.valid = result.primary.valid;
        return result;
    }

    /// @brief Determines the observability required or allowed for the selected scalar output.
    /// @param mode Selected scalar mode.
    /// @param pair_observability Minimum observability of the two entities.
    /// @return Effective supported observability, or none when the mode is unavailable under the policy.
    [[nodiscard]] static auto effective_output_observability(PrimaryScalarOutput mode,
                                                             Observability pair_observability) noexcept -> Observability
    {
        if (!detail::output_requires_heading(mode))
        {
            return detail::observability_rank(pair_observability) >=
                           detail::observability_rank(Observability::tilt_only)
                       ? Observability::tilt_only
                       : Observability::none;
        }

        if (pair_observability == Observability::full_3d)
        {
            return Observability::full_3d;
        }
        if (pair_observability == Observability::heading_with_drift && RelativeConfig::allow_drift_with_quality_flags)
        {
            return Observability::heading_with_drift;
        }
        return Observability::none;
    }

    /// @brief Extracts the selected scalar output from a populated relative-angle result.
    /// @param mode Scalar mode selecting a result field.
    /// @param result Populated relative result whose validity is checked by the caller.
    /// @return Selected angle in radians, or zero for an unrecognized mode.
    [[nodiscard]] static auto extract_scalar(PrimaryScalarOutput           mode,
                                             const RelativeAngleResult<T>& result) noexcept -> T
    {
        switch (mode)
        {
        case PrimaryScalarOutput::shortest_3d_angle:
            return result.shortest_3d_angle_rad;
        case PrimaryScalarOutput::tilt_angle:
            return result.tilt_angle_rad;
        case PrimaryScalarOutput::heading_delta:
            return result.heading_delta_rad;
        case PrimaryScalarOutput::hinge_twist:
            return result.hinge_twist_rad;
        case PrimaryScalarOutput::swing_angle:
            return result.swing_angle_rad;
        case PrimaryScalarOutput::roll_delta:
            return result.relative_euler_rad[Quaternion<T>::ROLL];
        case PrimaryScalarOutput::pitch_delta:
            return result.relative_euler_rad[Quaternion<T>::PITCH];
        case PrimaryScalarOutput::yaw_delta:
            return result.relative_euler_rad[Quaternion<T>::YAW];
        }
        return T(0);
    }
};

}  // namespace fusion
}  // namespace microla

#endif  // MICROLA_SENSOR_FUSION_HPP
