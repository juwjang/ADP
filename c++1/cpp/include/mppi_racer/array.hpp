#pragma once

#include <algorithm>
#include <array>
#include <cstddef>
#include <limits>
#include <stdexcept>
#include <vector>

namespace mppi_racer {

// Owning C-order array. Shape survives empty axes; the last index varies fastest.
template<class Value, std::size_t Rank>
class DenseArray {
public:
    using Shape = std::array<std::size_t, Rank>;

    // DenseArray 함수는 이주환 담당
    explicit DenseArray(Shape shape) : shape_(shape), values_(count(shape)) {}
    // shape 함수는 이주환 담당
    const Shape& shape() const { return shape_; }
    // data 함수는 이주환 담당
    const Value* data() const { return values_.data(); }
    // at 함수는 이주환 담당
    Value& at(const Shape& indices) { return values_[offset(indices)]; }
    // at 함수는 이주환 담당
    const Value& at(const Shape& indices) const { return values_[offset(indices)]; }

private:
    // count 함수는 이주환 담당
    static std::size_t count(const Shape& shape) {
        if (std::find(shape.begin(), shape.end(), 0) != shape.end()) return 0;
        std::size_t n = 1;
        for (auto extent : shape) {
            if (n > std::numeric_limits<std::size_t>::max() / extent)
                throw std::length_error("array extent product overflows");
            n *= extent;
        }
        return n;
    }

    // offset 함수는 이주환 담당
    std::size_t offset(const Shape& indices) const {
        std::size_t result = 0;
        for (std::size_t axis = 0; axis < Rank; ++axis) {
            if (indices[axis] >= shape_[axis]) throw std::out_of_range("array index");
            result = result * shape_[axis] + indices[axis];
        }
        return result;
    }

    Shape shape_;
    std::vector<Value> values_;
};

}  // namespace mppi_racer
