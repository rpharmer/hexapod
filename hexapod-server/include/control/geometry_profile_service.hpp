#pragma once

#include <string>

#include "geometry_config.hpp"

namespace geometry_profile_service {

bool preview(const HexapodGeometry& candidate, std::string* error = nullptr);
bool apply(std::string* error = nullptr);
bool rollback(std::string* error = nullptr);
bool persist(std::string* error = nullptr);
// Saves an immutable, complete snapshot. Refuses an existing path; it never
// rewrites the server's TOML configuration or changes the active geometry.
bool persist(const std::string& path, std::string* error = nullptr);
// Parses and validates a snapshot into preview only. apply() remains explicit.
bool loadPreview(const std::string& path, std::string* error = nullptr);

const HexapodGeometry* previewSnapshot();

} // namespace geometry_profile_service
