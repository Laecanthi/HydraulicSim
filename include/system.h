#pragma once
#include <concepts>
#include "types.h"

#if LSIM_DER
template <class F>
concept FirstOrderSystem = requires(F f, double t, const State& s) {
    { f(t, s) } -> std::convertible_to<Derivative>;
};
#else
template <class F>
concept FirstOrderSystem = requires(F f, double t, const State& s) {
    { f(t, s) } -> std::convertible_to<State>;
};
#endif

#if LSIM_DER
template <class A>
#endif
#if LSIM_STATE == 1 // double
struct SecondOrder {
    A accel;  // callable: double(double t, double y, double y')
    Derivative operator()(double t, const State& s) const {
        return {s.second, accel(t, s.first, s.second)};
    }
};
#endif
#if LSIM_STATE == 2 // std::vector<double>
struct SecondOrder {
    A accel;  // callable: std::vector<double>(double t, std::vector<double> y, std::vector<double> y')
    Derivative operator()(double t, const State& s) const {
        Derivative d;
        const std::size_t n = s.first.size();
        d.first.resize(n);
        d.second.resize(n);

        for (std::size_t i = 0; i < n; ++i)
        {
            d.first[i] = s.second[i];
        }
        d.second = accel(t, s.first, s.second);
        return d;
    }
};
#endif
#if LSIM_DER
template <class A> SecondOrder(A) -> SecondOrder<A>;
#endif