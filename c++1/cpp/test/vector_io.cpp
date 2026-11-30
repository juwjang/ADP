#include "vector_io.hpp"
#include "numeric.hpp"
#include <fstream>
#include <limits>
#include <stdexcept>

namespace vectors {
Json load(const std::filesystem::path& path) {
    std::ifstream input(path);
    if (!input) throw std::runtime_error("cannot open " + path.string());
    return Json::parse(input);
}

double number(const Json& value) {
    if (value.is_number()) return value.get<double>();
    if (value == "inf") return std::numeric_limits<double>::infinity();
    if (value == "-inf") return -std::numeric_limits<double>::infinity();
    if (value == "nan") return std::numeric_limits<double>::quiet_NaN();
    throw std::invalid_argument("expected a number or a nonfinite token");
}

static void shape_at(const Json& value, const std::vector<std::size_t>& shape,
                     std::size_t axis) {
    if (axis == shape.size()) {
        if (!value.is_primitive() || value.is_null()) throw std::invalid_argument("expected scalar leaf");
        return;
    }
    if (!value.is_array() || value.size() != shape[axis])
        throw std::invalid_argument("wrong extent at axis " + std::to_string(axis));
    for (const auto& child : value) shape_at(child, shape, axis + 1);
}

void require_shape(const Json& value, const std::vector<std::size_t>& expected) {
    shape_at(value, expected, 0);
}

void compare(const Json& actual, const Json& reference, std::string path) {
    auto mismatch = [&] { throw std::runtime_error("vector mismatch at " + path); };
    if (reference.is_structured()) {
        if (actual.type() != reference.type() || actual.size() != reference.size()) mismatch();
        if (reference.is_array()) {
            for (std::size_t i = 0; i < reference.size(); ++i)
                compare(actual[i], reference[i], path + "/" + std::to_string(i));
        } else {
            for (const auto& field : reference.items()) {
                if (!actual.contains(field.key())) mismatch();
                compare(actual.at(field.key()), field.value(), path + "/" + field.key());
            }
        }
    } else if (reference.is_number_float() || reference == "inf" || reference == "-inf" || reference == "nan") {
        if (!(actual.is_number() || actual == "inf" || actual == "-inf" || actual == "nan")) mismatch();
        if (!mppi_racer::matches_reference(number(actual), number(reference))) mismatch();
    } else if (reference.is_number_integer()) {
        if (!actual.is_number_integer() || actual.dump() != reference.dump()) mismatch();
    } else if (actual.type() != reference.type() || actual != reference) {
        mismatch();
    }
}
}  // namespace vectors
