#pragma once

#include "mppi_racer/types.hpp"
#include <cstddef>

namespace mppi_racer::costs {

// C-order buffer. A scalar has shape {}, an empty obstacle axis has extent zero.
using Shape = std::vector<std::size_t>;
struct Field {
    Shape shape;
    Array values;
    // Field 함수는 이주환 담당
    Field(double scalar) : values{scalar} {}
    Field(Shape shape, Array values);
    explicit Field(Shape shape);
};

}  // namespace mppi_racer::costs
