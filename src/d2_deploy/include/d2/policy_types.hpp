#pragma once
#include <array>
#include <cstddef>

namespace d2 {
enum class PolicyKind { history450, lstm45_v4 };
struct PolicyInput {
    PolicyKind kind=PolicyKind::history450;
    std::array<float,450> values{};
    std::size_t size() const {return kind==PolicyKind::history450?450:45;}
};
using PolicyAction=std::array<double,12>;
struct RecurrentState {
    std::array<float,128> h{},c{};
};
} // namespace d2
