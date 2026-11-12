#pragma once

#include "types.h"
#include "system.h"
#include <fstream>
#include <cmath>

template <typename E, typename S> // step takes in only h as an input
double FindZero(double start, double end, Direction dir, E eval, S step)
{
    const double lo = std::min(start, end);
    const double hi = std::max(start, end);

    const auto crosses = [](double a, double b, Direction d) {
        switch (d)
        {
            case Direction::Positive:
                return a <= 0.0 && b >= 0.0;
            case Direction::Negative:
                return a >= 0.0 && b <= 0.0;
            case Direction::Both:
                return (a < 0.0 && b > 0.0) ||
                       (a > 0.0 && b < 0.0) ||
                       (a == 0.0) ||
                       (b == 0.0);
            default:
                return false;
        }
    };

    const auto valueAt = [&](double x) {
        return eval(step(x));
    };

    const double leftValue = valueAt(lo);
    const double rightValue = valueAt(hi);

    if (leftValue == 0.0) return lo;
    if (rightValue == 0.0) return hi;
    if (!crosses(leftValue, rightValue, dir))
    {
        return hi;
    }

    double low = lo;
    double high = hi;
    double lowValue = leftValue;

    for (int i = 0; i < 24; ++i)
    {
        const double mid = 0.5 * (low + high);
        const double midValue = valueAt(mid);

        if (midValue == 0.0)
        {
            return mid;
        }

        if (crosses(lowValue, midValue, dir))
        {
            high = mid;
        }
        else
        {
            low = mid;
            lowValue = midValue;
        }

        if (high - low <= 1e-12 * std::max(1.0, std::abs(low) + std::abs(high)))
        {
            break;
        }
    }

    return 0.5 * (low + high);
}