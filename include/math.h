#pragma once

#include <LGDL/LGDL.h>
#include <cmath>

struct DVec2
{
    double x;
    double y;

    DVec2() : x(0.0), y(0.0) {}

    DVec2(double a, double b)
    {
        x = a;
        y = b;
    }

    explicit DVec2(const LGDL::Vec2& v)
    {
        x = static_cast<double>(v.x);
        y = static_cast<double>(v.y);
    }

    double mag() const
    {
        return std::sqrt(x * x + y * y);
    }

    double sqrMag() const
    {
        return x * x + y * y;
    }

    void Normal(double a, double b)
    {
        const double m = mag();
        x = a / m;
        y = b / m;
    }

    void Normalize()
    {
        const double m = mag();
        x /= m;
        y /= m;
    }
};

inline DVec2 operator+(const DVec2& a, const DVec2& b)
{
    DVec2 r = a;
    r.x += b.x;
    r.y += b.y;
    return r;
}

inline DVec2 operator-(const DVec2& a, const DVec2& b)
{
    DVec2 r = a;
    r.x -= b.x;
    r.y -= b.y;
    return r;
}

inline DVec2 operator*(const DVec2& v, double s)
{
    DVec2 r = v;
    r.x *= s;
    r.y *= s;
    return r;
}

inline DVec2 operator/(const DVec2& v, double s)
{
    DVec2 r = v;
    r.x /= s;
    r.y /= s;
    return r;
}

inline DVec2& operator+=(DVec2& a, const DVec2& b)
{
    a.x += b.x;
    a.y += b.y;
    return a;
}

inline double Dot(const DVec2& a, const DVec2& b)
{
    return a.x * b.x + a.y * b.y;
}

inline DVec2 Reflect(const DVec2& v, const DVec2& n)
{
    return v - n * 2.0 * Dot(v, n);
}
