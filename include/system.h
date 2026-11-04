#pragma once
#include <concepts>
#include "types.h"

template <class F>
concept FirstOrderSystem = requires(F f, double t, const State& s) {
    { f(t, s) } -> std::convertible_to<Derivative>;
};

template <class A>
struct SecondOrder {
    A accel;  // callable: double(double t, double y, double y')
    Derivative operator()(double t, const State& s) const {
        return {s.second, accel(t, s.first, s.second)};
    }
};
template <class A> SecondOrder(A) -> SecondOrder<A>;