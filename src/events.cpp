#include "../include/events.h"

#include <algorithm>

std::vector<IndEvent> independentEvents;
std::vector<DepEvent> dependentEvents;
std::vector<ConditionEvent> conditionEvents;

void AddEvent(IndEvent e)
{
    auto it = std::lower_bound(
        independentEvents.begin(),
        independentEvents.end(),
        e.value,
        [](const IndEvent& ev, double time) {
            return ev.value < time;
        });
    independentEvents.insert(it, std::move(e));
}

void AddDepEvent(DepEvent e)
{
    dependentEvents.push_back(std::move(e));
}

void AddConditionEvent(ConditionEvent e)
{
    conditionEvents.push_back(std::move(e));
}
