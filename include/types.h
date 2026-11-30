#pragma once

#include <algorithm>
#include <vector>
#include <stdexcept>

template <typename T>
struct Pair { T first; T second; };
enum Direction
{
    Positive, // going from negative to positive
    Negative, // going from positive to negative
    Both      // going in either direction
};

enum Unit {
    meters,
    square_meters,
    cubic_meters,
    seconds,
    meters_per_second
};

struct SimulationData{
    std::vector<int> tankIDs;
    std::vector<double> volume;
    std::vector<Pair<double>> position;
    std::vector<Pair<int>> connections;
    std::vector<double> CD;
    std::vector<double> valveOpening;
    bool pumpOn;
};

#ifndef LSIM_STATE
// 1: double
// 2: std::vector<double>
// 3: implicit std::vector<double>
#define LSIM_STATE 3
#endif

#ifndef LSIM_DER // is the derivative distinct from the state?
#define LSIM_DER false
#endif

//using State      = Pair<T>;   // (y, y')
//using Derivative = Pair<T>;   // (y', y'')

#if LSIM_STATE == 1 // double
using State      = Pair<double>;
using Derivative = Pair<double>;

inline Derivative operator+(Derivative a, Derivative b) { return {a.first + b.first, a.second + b.second}; }
inline Derivative operator*(double s, Derivative d)     { return {s * d.first, s * d.second}; }
inline State      advance(State s, Derivative d)        { return {s.first + d.first, s.second + d.second}; }
#endif

#if LSIM_STATE == 2 // std::vector<double>
using State      = Pair<std::vector<double>>;   // (y, y')
using Derivative = Pair<std::vector<double>>;   // (y', y'')

inline Derivative operator+(Derivative a, Derivative b) {
    const std::size_t n = std::max(a.first.size(), b.first.size());
    a.first.resize(n, 0.0);
    a.second.resize(n, 0.0);
    b.first.resize(n, 0.0);
    b.second.resize(n, 0.0);

    for (std::size_t i = 0; i < n; ++i)
    {
        a.first[i] += b.first[i];
        a.second[i] += b.second[i];
    }
    return a;
}
inline Derivative operator*(double s, Derivative d) {
    for (std::size_t i = 0; i < d.first.size(); ++i)
    {
        d.first[i] *= s;
        d.second[i] *= s;
    }
    return d;
}
inline State advance(State s, Derivative d) {
    const std::size_t n = std::max(s.first.size(), d.first.size());
    s.first.resize(n, 0.0);
    s.second.resize(n, 0.0);
    d.first.resize(n, 0.0);
    d.second.resize(n, 0.0);

    for (std::size_t i = 0; i < n; ++i)
    {
        s.first[i] += d.first[i];
        s.second[i] += d.second[i];
    }
    return s;
}
#endif

#if LSIM_STATE == 3 // implicit std::vector<double>

// only stores y, not y'
// meant for implicit solver use
// ex: dy/dt = -y^3
// instead of inputting the acceleration function, the "velocity" function should be inputted

using State = std::vector<double>;

inline State operator+(State a, State b)
{
    std::size_t max = a.size();
    if(max != b.size()) throw std::invalid_argument("[LSIM]: Size mismatch");

    for(std::size_t i = 0; i < max; ++i)
    {
        a[i] += b[i];
    }

    return a;
}

inline State operator-(State a, State b)
{
    std::size_t max = a.size();
    if(max != b.size()) throw std::invalid_argument("[LSIM]: Size mismatch");

    for(std::size_t i = 0; i < max; ++i)
    {
        a[i] -= b[i];
    }

    return a;
}

inline State operator*(State a, State b)
{
    std::size_t max = a.size();
    if(max != b.size()) throw std::invalid_argument("[LSIM]: Size mismatch");

    for(std::size_t i = 0; i < max; ++i)
    {
        a[i] *= b[i];
    }

    return a;
}

inline State operator/(State a, State b)
{
    std::size_t max = a.size();
    if(max != b.size()) throw std::invalid_argument("[LSIM]: Size mismatch");

    for(std::size_t i = 0; i < max; ++i)
    {
        a[i] /= b[i];
    }

    return a;
}

inline State operator+(State s, double d)
{

    for(std::size_t i = 0; i < s.size(); ++i)
    {
        s[i] += d;
    }

    return s;
}

inline State operator-(State s, double d)
{

    for(std::size_t i = 0; i < s.size(); ++i)
    {
        s[i] -= d;
    }

    return s;
}

inline State operator*(State s, double d)
{

    for(std::size_t i = 0; i < s.size(); ++i)
    {
        s[i] *= d;
    }

    return s;
}

inline State operator/(State s, double d)
{

    for(std::size_t i = 0; i < s.size(); ++i)
    {
        s[i] /= d;
    }

    return s;
}

inline State& operator+=(State& a, State b)
{
    std::size_t max = a.size();
    if(max != b.size()) throw std::invalid_argument("[LSIM]: Size mismatch");

    for(std::size_t i = 0; i < max; ++i)
    {
        a[i] += b[i];
    }

    return a;
}

#endif