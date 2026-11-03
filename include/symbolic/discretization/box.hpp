#pragma once

#include <symbolic/core/views.hpp>

namespace symbolic {

struct BoxView {
    ConstVectorView lower;
    ConstVectorView upper;
};

struct MutableBoxView {
    VectorView lower;
    VectorView upper;

    [[nodiscard]]
    constexpr BoxView as_const() const noexcept {
        return {lower, upper};
    }
};

}