#pragma once

#include <filesystem>
#include <string>
#include <vector>
#include <nlohmann/json.hpp>

namespace vectors {
using Json = nlohmann::json;
Json load(const std::filesystem::path& path);
double number(const Json& value);
// Throws at the first mismatching path. Integer reference leaves are exact.
void compare(const Json& actual, const Json& reference, std::string path = "$");
void require_shape(const Json& value, const std::vector<std::size_t>& expected);
}
