#pragma once

#include <functional>
#include <string>
#include <vector>

#include "types.h"

struct IndEvent
{
    std::string title;

    double value;
    std::function<void(State& s, SimulationData& d)> effect;
};

extern std::vector<IndEvent> independentEvents;
void AddEvent(IndEvent e);

struct DepEvent
{
    std::string title;

    std::function<double(const State& s)> condition;
    std::function<void(State& s)> effect;

    Direction direction;
    bool sign; // true = positive (or zero), false = negative

    bool destroyAfter = false;
    int maxTriggersPerStep = 4;
    int triggersThisStep = 0;
};

extern std::vector<DepEvent> dependentEvents;
void AddDepEvent(DepEvent e);

struct ConditionEvent
{
    std::string title;

    std::function<double(const State& s)> condition;
    std::function<void(State& s)> effect;

    bool destroyAfter = false;
    int maxTriggersPerStep = 4;
    int triggersThisStep = 0;
};

extern std::vector<ConditionEvent> conditionEvents;
void AddConditionEvent(ConditionEvent e);
