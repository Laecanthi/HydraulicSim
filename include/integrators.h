#pragma once

#include "system.h"

struct Euler {
    template <FirstOrderSystem F>
    State step(F& f, double t, const State& s, double h) const {
        return advance(s, h * f(t, s));
    }
};

struct RK4 {
    template <FirstOrderSystem F>
    State step(F& f, double t, const State& s, double h) const {
        Derivative k1 = f(t, s);
        Derivative k2 = f(t + h / 2, advance(s, (h / 2) * k1));
        Derivative k3 = f(t + h / 2, advance(s, (h / 2) * k2));
        Derivative k4 = f(t + h,     advance(s, h * k3));
        return advance(s, (h / 6) * (k1 + 2.0 * k2 + 2.0 * k3 + k4));
    }
};