#pragma once

#include "system.h"
#include "simulation_setup.h"

#include <stdexcept>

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

struct BackwardsEulerSingleAnalytical {
    template <class T>
    // f is the differential (ex. dy/dt = -y^3)
    // d is the partial derivative with respect to the state (ex. dy^2/d^2t = -3y^2)
    State step(T& sys, double t, const State& s, double h) const {
        // s (at t+h) = s (at t) + h * f(t+h, s (at t+h))
        // let's call s at t+h sn, and s (at t) just s
        // sn - s - h * f(t+h, sn) = 0
        // that's a root finding problem!

        State next = s;

        //std::printf("Begin: %.4f\n", s[0]);

        

        double errorMaxG;

        for (int i = 0; i < 256; ++i)
        {

            std::printf("%.4f, %.4f, %.4f\n", next[2], next[4], next[6]);

            
            State G = (next - s) - (sys.diff(t+h, next) * h);
            
            State dG = (sys.part(t+h, next) * -h) + 1.0;

            State delta_y = G / dG;
            next += delta_y * -1.0;

            double maxG = 0.0;

            for(std::size_t j = 0; j < G.size(); ++j)
            {
                maxG = std::max(maxG, G[j]);
            }

            if(maxG < 1E-9)
            {
                //std::printf("Exited with %.4f\n", maxG);
                return next;
            }

            errorMaxG = maxG;

            //std::printf("%i: %.4f\n", i, next[0]);
        }

        //std::printf("Reached max iterations: %.8f\n", errorMaxG);

        std::printf("%.4f, %.4f, %.4f\n", next[2], next[4], next[6]);

        //exit(0);

        return next;
    }
};

const double typicalValue[5] = {
    0.1, // m
    1e-3, // m^2
    1e-3, // m^3
    1.0, // s
    1.0 // m/s
};

const double tolerance[5] = {
    1e-9, // m
    1e-9, // m^2
    1e-11, // m^3
    1e-6, // s
    1e-6 // m/s
};

struct BackwardsEuler {
    using Mat = std::vector<std::vector<double>>; // Mat[row][col]

    // Column j of J = (f(y + eps*e_j) - f(y)) / eps
    template <class T> // System: has func that takes in t and the state with the () operator
    static Mat numericJacobian(T& sys, double t, const State& y, const State& f0) {
        const std::size_t n = y.size();
        Mat J(n, std::vector<double>(n, 0.0));

        State yp = y;
        for (std::size_t j = 0; j < n; ++j) {
            double eps = 1.5e-8 * std::max(std::abs(y[j]), typicalValue[STATE_UNITS[j]]);
            yp[j] = y[j] + eps;
            eps = yp[j] - y[j];                 // step actually taken after rounding

            State fp = sys(t, yp);
            for (std::size_t i = 0; i < n; ++i)
                J[i][j] = (fp[i] - f0[i]) / eps;

            yp[j] = y[j];                       // restore
        }
        return J;
    }

    // Solve A x = b, Gaussian elimination with partial pivoting (A, b by value)
    static std::vector<double> solve(Mat A, std::vector<double> b) {
        const std::size_t n = b.size();
        for (std::size_t k = 0; k < n; ++k) {
            std::size_t piv = k;
            for (std::size_t i = k + 1; i < n; ++i)
                if (std::abs(A[i][k]) > std::abs(A[piv][k])) piv = i;
            std::swap(A[k], A[piv]);
            std::swap(b[k], b[piv]);

            for (std::size_t i = k + 1; i < n; ++i) {
                double m = A[i][k] / A[k][k];   // A[k][k] ~ 0 means singular
                for (std::size_t j = k; j < n; ++j) A[i][j] -= m * A[k][j];
                b[i] -= m * b[k];
            }
        }
        std::vector<double> x(n);
        for (std::size_t i = n; i-- > 0;) {
            double sum = b[i];
            for (std::size_t j = i + 1; j < n; ++j) sum -= A[i][j] * x[j];
            x[i] = sum / A[i][i];
        }
        return x;
    }

    template <class T> // System: has func that takes in t and the state with the () operator
    State step(T& sys, double t, const State& s, double h) const {
        State next = s;
        const std::size_t n = s.size();

        double errorMaxG = 0.0;

        for (int iter = 0; iter < 256; ++iter) {
            State f = sys(t + h, next);

            // Residual G = next - s - h*f(next), and its max magnitude
            std::vector<double> G(n);
            double maxG = 0.0;
            for (std::size_t i = 0; i < n; ++i) {
                G[i] = next[i] - s[i] - h * f[i];
                maxG = std::max(maxG, std::abs(G[i]) / tolerance[STATE_UNITS[i]]);
            }
            if (maxG < 1) {
                //std::printf("iterations: %i\n", iter);
                return next;
            }

            // Newton matrix M = I - h*J
            Mat M = numericJacobian(sys, t + h, next, f);
            for (std::size_t i = 0; i < n; ++i)
                for (std::size_t j = 0; j < n; ++j)
                    M[i][j] = (i == j ? 1.0 : 0.0) - h * M[i][j];

            // Solve M * delta = -G, then update
            for (double& g : G) g = -g;
            std::vector<double> delta = solve(M, G);
            for (std::size_t i = 0; i < n; ++i) next[i] += delta[i];

            errorMaxG = maxG;
        }

        throw std::runtime_error("[LSIM]: was not able to converge: " + std::to_string(errorMaxG));

        //std::printf("[LSIM]: did not fully converge: %f\n", errorMaxG);

        //return next; // didn't converge; you may want to flag this
    }
};