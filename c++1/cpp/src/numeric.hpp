#pragma once
#include <cstddef>
namespace mppi_racer {
double numpy_sum(const double* values,std::size_t count);
int modulo(int value, int divisor);
double modulo(double value, double divisor);
double nearest_even(double value);
bool matches_reference(double actual, double reference);
}
