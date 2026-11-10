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

struct DepEvent
{
    std::string title;

    std::function<double(const State& s)> condition;
    std::function<void(State& s)> effect;

    Direction direction;
    bool sign; // true = positive (or zero), false = negative

    bool destroyAfter = false;
    int maxTriggersPerStep = 16;
    int triggersThisStep = 0;
};

std::vector<DepEvent> dependentEvents;

void AddDepEvent(DepEvent e)
{
    dependentEvents.push_back(std::move(e));
};

struct ConditionEvent
{
    std::string title;

    std::function<double(const State& s)> condition;
    std::function<void(State& s)> effect;

    bool destroyAfter = false;
    int maxTriggersPerStep = 16;
    int triggersThisStep = 0;
};

std::vector<ConditionEvent> conditionEvents;

void AddConditionEvent(ConditionEvent e)
{
    conditionEvents.push_back(std::move(e));
};
