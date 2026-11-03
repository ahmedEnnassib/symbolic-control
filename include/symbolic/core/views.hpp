#pragma once

#include <span>

namespace symbolic {

using Real = double;

using ConstVectorView = std::span<const Real>;
using VectorView = std::span<Real>;

} 