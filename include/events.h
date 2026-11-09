#pragma once

#include <functional>
#include <string>
#include <vector>

#include "types.h"

struct IndEvent
{
    std::string title;

    double value;
    std::function<void(State& s)> effect;
};

std::vector<IndEvent> independentEvents;

void AddEvent(IndEvent e)
{
    auto it = std::lower_bound(
        independentEvents.begin(),
        independentEvents.end(),
        e.value,
        [](const IndEvent& ev, double time) {
            return ev.value < time;
        }
    );
    independentEvents.insert(it, std::move(e));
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
