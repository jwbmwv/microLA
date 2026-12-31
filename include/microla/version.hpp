// SPDX-FileCopyrightText: 2026 James Baldwin
// SPDX-License-Identifier: Apache-2.0

/// @file version.hpp
/// @brief MicroLA version information and API
/// @details Provides compile-time and runtime access to MicroLA version numbers.

#pragma once

#ifndef MICROLA_VERSION_HPP
#define MICROLA_VERSION_HPP

#include <microutil/version.hpp>

/// @brief MicroLA major version number
#define MICROLA_VERSION_MAJOR 1

/// @brief MicroLA minor version number
#define MICROLA_VERSION_MINOR 0

/// @brief MicroLA patch version number
#define MICROLA_VERSION_PATCH 0

/// @brief MicroLA SemVer prerelease identifier; empty for stable versions
#define MICROLA_VERSION_PRERELEASE ""

/// @brief MicroLA SemVer suffix, including the leading hyphen; empty for stable versions
#define MICROLA_VERSION_SUFFIX ""

/// @brief Whether this build is a prerelease
#define MICROLA_VERSION_IS_PRERELEASE 0

// Expand a version component before converting it to a string literal.
#define MICROLA_VERSION_STRINGIFY_IMPL(value) #value
#define MICROLA_VERSION_STRINGIFY(value) MICROLA_VERSION_STRINGIFY_IMPL(value)

/// @brief MicroLA version string
#define MICROLA_VERSION_STRING                                                                                \
    MICROLA_VERSION_STRINGIFY(MICROLA_VERSION_MAJOR)                                                          \
    "." MICROLA_VERSION_STRINGIFY(MICROLA_VERSION_MINOR) "." MICROLA_VERSION_STRINGIFY(MICROLA_VERSION_PATCH) \
        MICROLA_VERSION_SUFFIX

/// @brief Numeric base version (MAJOR * 10000 + MINOR * 100 + PATCH), excluding prerelease status
#define MICROLA_VERSION_NUMBER ((MICROLA_VERSION_MAJOR * 10000) + (MICROLA_VERSION_MINOR * 100) + MICROLA_VERSION_PATCH)

namespace microla
{

/// @brief Numeric version components and the library's version string.
struct version_info : microutil::version_info
{
    [[nodiscard]] static constexpr const char* string() noexcept { return MICROLA_VERSION_STRING; }
};

[[nodiscard]] constexpr version_info version() noexcept
{
    return {microutil::version_info{MICROLA_VERSION_MAJOR, MICROLA_VERSION_MINOR, MICROLA_VERSION_PATCH}};
}

/// @brief Version information structure
struct Version
{
    int major;  ///< Major version number
    int minor;  ///< Minor version number
    int patch;  ///< Patch version number

    /// @brief Get the version as a string
    /// @return Semantic version string, including a prerelease suffix when present.
    static const char* string() { return MICROLA_VERSION_STRING; }

    /// @brief Get the combined version number
    /// @return Numeric base version (major * 10000 + minor * 100 + patch); prerelease status is not encoded.
    static int number() { return MICROLA_VERSION_NUMBER; }

    /// @brief Get the major version number
    /// @return Major version
    static int get_major() { return MICROLA_VERSION_MAJOR; }

    /// @brief Get the minor version number
    /// @return Minor version
    static int get_minor() { return MICROLA_VERSION_MINOR; }

    /// @brief Get the patch version number
    /// @return Patch version
    static int get_patch() { return MICROLA_VERSION_PATCH; }
};

/// @brief Get the library version as a string
/// @return Version string
inline const char* get_version_string()
{
    return Version::string();
}

/// @brief Get the library version as a number
/// @return Version number
inline int get_version_number()
{
    return Version::number();
}

/// @brief Check if the stable library version is at least the specified version
/// @param major Required major version
/// @param minor Required minor version
/// @param patch Required patch version
/// @return true if the stable library version is at least the requested version.
/// @retval true The encoded library version is newer than the request, or equal when this is not a prerelease.
/// @retval false The requested version is newer, or equals this prerelease's base version.
inline bool version_at_least(int major, int minor, int patch)
{
    if (MICROLA_VERSION_IS_PRERELEASE && major == MICROLA_VERSION_MAJOR && minor == MICROLA_VERSION_MINOR &&
        patch == MICROLA_VERSION_PATCH)
    {
        return false;
    }
    return MICROLA_VERSION_NUMBER >= ((major * 10000) + (minor * 100) + patch);
}

}  // namespace microla

#endif  // MICROLA_VERSION_HPP
