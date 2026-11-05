#pragma once

struct Pair { double first; double second; };
enum Direction
{
    Positive, // going from negative to positive
    Negative, // going from positive to negative
    Both      // going in either direction
};

using State      = Pair;   // (y, y')
using Derivative = Pair;   // (y', y'')

inline Derivative operator+(Derivative a, Derivative b) { return {a.first + b.first, a.second + b.second}; }
inline Derivative operator*(double s, Derivative d)     { return {s * d.first, s * d.second}; }
inline State      advance(State s, Derivative d)        { return {s.first + d.first, s.second + d.second}; }