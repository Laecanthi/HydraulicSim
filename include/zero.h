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

    const auto valueAt = [&](double x) {
        return eval(step(x));
    };

    const double lowValue = valueAt(lo);
    const double highValue = valueAt(hi);

    if (lowValue == 0.0) return lo;
    if (highValue == 0.0) return hi;

    double low = lo;
    double high = hi;
    double lowVal = lowValue;
    double highVal = highValue;

    for (int i = 0; i < 64; ++i)
    {
        const double mid = 0.5 * (low + high);
        const double midVal = valueAt(mid);

        if (midVal == 0.0)
        {
            return mid;
        }

        const bool moveHigh = [&]() {
            switch (dir)
            {
                case Direction::Positive:
                    return lowVal <= 0.0 && midVal >= 0.0;
                case Direction::Negative:
                    return lowVal >= 0.0 && midVal <= 0.0;
                case Direction::Both:
                    return (lowVal < 0.0 && midVal > 0.0) ||
                           (lowVal > 0.0 && midVal < 0.0) ||
                           (lowVal == 0.0) || (midVal == 0.0);
                default:
                    return false;
            }
        }();

        if (moveHigh)
        {
            high = mid;
            highVal = midVal;
        }
        else
        {
            low = mid;
            lowVal = midVal;
        }

        if (high == low)
        {
            break;
        }
    }

    return 0.5 * (low + high);
}