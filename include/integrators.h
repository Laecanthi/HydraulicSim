#pragma once

#include "system.h"

#if LSIM_DER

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

#endif

// implicit

struct BackwardsEuler {
    template <class T>
    // f is the differential (ex. dy/dt = -y^3)
    // d is the partial derivative with respect to the state (ex. dy^2/d^2t = -3y^2)
    State step(T& sys, double t, const State& s, double h) const {
        // s (at t+h) = s (at t) + h * f(t+h, s (at t+h))
        // let's call s at t+h sn, and s (at t) just s
        // sn - s - h * f(t+h, sn) = 0
        // that's a root finding problem!

        State next = s;

        /*for (int i = 0; i < 64; ++i)
        {
            State G = next - s - h * sys.diff(t+h, next);
            
            State dG = 1.0 - h * sys.part(t+h, next);
        }*/

        return next;
    }
};