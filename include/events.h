#pragma once

#include <functional>
#include <string>

#include "types.h"

struct IndEvent
{
    std::string title;

    double value;
    std::function<void(State& s)> effect;
};

template <typename... Args>
struct DepEvent
{
    std::string title;

    std::function<double(Args...)> condition;
    std::function<void(State& s)> effect;

    Direction direction;
    bool sign; // true = positive (or zero), false = negative
};
