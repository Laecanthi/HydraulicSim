#pragma once

#include "system.h"
#include "events.h"

template <class Integrator, FirstOrderSystem F>
void run(const Integrator& integ, F& system, State s, double t, double tEnd, double h) {
    while (t < tEnd) {
        s = integ.step(system, t, s, h);
        t += h;
    }
    //std::printf("t=%.3f  y=%.6f  y'=%.6f\n", t, s.first, s.second);
}

template <class Integrator, FirstOrderSystem F>
void step(const Integrator& integ, F& system, State& s, double t, double h) {
    s = integ.step(system, t, s, h);
}

template <class Integrator, FirstOrderSystem F>
void stepDepEvent(const Integrator& integ, F& system, State& s, double& t, double h, DepEvent& depEvent) {
    const double startValue = depEvent.condition(s);
    State newS = integ.step(system, t, s, h);
    const double endValue = depEvent.condition(newS);

    const auto crossedZero = [&](Direction dir) {
        switch (dir)
        {
            case Direction::Positive:
                return startValue <= 0.0 && endValue >= 0.0;
            case Direction::Negative:
                return startValue >= 0.0 && endValue <= 0.0;
            case Direction::Both:
                return (startValue == 0.0) || (endValue == 0.0) ||
                       (startValue < 0.0 && endValue > 0.0) ||
                       (startValue > 0.0 && endValue < 0.0);
            default:
                return false;
        }
    };

    if (crossedZero(depEvent.direction))
    {
        Direction actualDirection = depEvent.direction;
        if (depEvent.direction == Direction::Both)
        {
            if (startValue == 0.0) {
                actualDirection = Direction::Positive;
            }
            else if (endValue == 0.0) {
                actualDirection = Direction::Negative;
            }
            else if (startValue < 0.0 && endValue > 0.0) {
                actualDirection = Direction::Positive;
            }
            else {
                actualDirection = Direction::Negative;
            }
        }

        const double newH = FindZero(0.0, h, actualDirection,
            depEvent.condition,
            [&](double x) { return integ.step(system, t, s, x); }
        );

        newS = integ.step(system, t, s, newH);
        depEvent.effect(newS);
        newS = integ.step(system, t + newH, newS, h - newH);
        depEvent.sign = depEvent.condition(newS) >= 0.0;
    }
    else
    {
        depEvent.sign = endValue >= 0.0;
    }

    s = newS;
    t += h;
}

template <class Integrator, FirstOrderSystem F>
void stepWithDependentEvents(
    const Integrator& integ,
    F& system,
    State& s,
    double& t,
    double h,
    std::vector<DepEvent>& events)
{
    for (auto& event : events)
    {
        event.triggersThisStep = 0;
    }

    double remaining = h;
    while (remaining > 0.0 && !events.empty()) {
        std::size_t earliestIndex = events.size();
        double earliestTime = remaining;

        for (std::size_t i = 0; i < events.size(); ++i)
        {
            auto& evt = events[i];
            if (evt.triggersThisStep >= evt.maxTriggersPerStep)
            {
                continue;
            }

            const double startValue = evt.condition(s);
            const State endState = integ.step(system, t, s, remaining);
            const double endValue = evt.condition(endState);

            if (startValue == 0.0 || endValue == 0.0 ||
                (startValue < 0.0 && endValue > 0.0) ||
                (startValue > 0.0 && endValue < 0.0) ||
                (evt.direction == Direction::Positive && startValue <= 0.0 && endValue >= 0.0) ||
                (evt.direction == Direction::Negative && startValue >= 0.0 && endValue <= 0.0))
            {
                Direction actualDirection = evt.direction;
                if (evt.direction == Direction::Both)
                {
                    if (startValue == 0.0) {
                        actualDirection = Direction::Positive;
                    }
                    else if (endValue == 0.0) {
                        actualDirection = Direction::Negative;
                    }
                    else if (startValue < 0.0 && endValue > 0.0) {
                        actualDirection = Direction::Positive;
                    }
                    else {
                        actualDirection = Direction::Negative;
                    }
                }

                const double eventTime = FindZero(0.0, remaining, actualDirection,
                    evt.condition,
                    [&](double x) { return integ.step(system, t, s, x); }
                );

                if (eventTime < earliestTime)
                {
                    earliestTime = eventTime;
                    earliestIndex = i;
                }
            }
        }

        if (earliestIndex == events.size())
        {
            s = integ.step(system, t, s, remaining);
            t += remaining;
            break;
        }

        if (earliestTime > 0.0) {
            s = integ.step(system, t, s, earliestTime);
            t += earliestTime;
            remaining -= earliestTime;
        }

        auto& event = events[earliestIndex];
        ++event.triggersThisStep;
        event.effect(s);
        if (event.destroyAfter) {
            events.erase(events.begin() + static_cast<std::ptrdiff_t>(earliestIndex));
        }
    }

    if (remaining > 0.0) {
        s = integ.step(system, t, s, remaining);
        t += remaining;
    }
}

template <class Integrator, FirstOrderSystem System>
void stepWithIndependentEvents(
    const Integrator& integ,
    System& system,
    SimulationData& d,
    State& s,
    double& t,
    double h,
    std::vector<IndEvent>& events)
{
    double start = t;
    double remaining = h;

    while (!events.empty()) {
        const auto& next = events.front();
        const double eventTime = next.value;

        if (eventTime >= t + remaining) {
            break; // no event in the remaining interval
        }

        const double beforeEvent = eventTime - t;
        if (beforeEvent > 0.0) {
            s = integ.step(system, t, s, beforeEvent);
        }

        //AddReportEntry(report, next.title, eventTime);
        next.effect(s, d);      // apply the event
        events.erase(events.begin()); // remove processed event
        t = eventTime;
        remaining -= beforeEvent;
    }

    if (remaining > 0.0) {
        s = integ.step(system, t, s, remaining);
        t += remaining;
    }
}

template <class Integrator, class F>
void stepWithEvents(
    const Integrator& integ,
    F& system,
    SimulationData& d,
    State& s,
    double& t,
    double h,
    std::vector<IndEvent>& independent,
    std::vector<DepEvent>& dependent,
    std::vector<ConditionEvent>& conditions)
{
    for (auto& event : dependent)
    {
        event.triggersThisStep = 0;
    }
    for (auto& event : conditions)
    {
        event.triggersThisStep = 0;
    }

    const auto stepRemaining = [&](double dt) {
        return integ.step(system, t, s, dt);
    };

    double remaining = h;
    while (remaining > 0.0)
    {
        double nextIndependent = remaining;
        if (!independent.empty())
        {
            const double target = independent.front().value;
            if (target > t && target < t + remaining)
            {
                nextIndependent = target - t;
            }
        }

        const State endState = stepRemaining(remaining);

        double nextDependent = remaining;
        std::size_t dependentIndex = dependent.size();
        for (std::size_t i = 0; i < dependent.size(); ++i)
        {
            auto& evt = dependent[i];
            if (evt.triggersThisStep >= evt.maxTriggersPerStep)
            {
                continue;
            }

            const double startValue = evt.condition(s);
            const double endValue = evt.condition(endState);

            if (startValue == 0.0 || endValue == 0.0 ||
                (startValue < 0.0 && endValue > 0.0) ||
                (startValue > 0.0 && endValue < 0.0) ||
                (evt.direction == Direction::Positive && startValue <= 0.0 && endValue >= 0.0) ||
                (evt.direction == Direction::Negative && startValue >= 0.0 && endValue <= 0.0))
            {
                Direction actualDirection = evt.direction;
                if (evt.direction == Direction::Both)
                {
                    if (startValue == 0.0) actualDirection = Direction::Positive;
                    else if (endValue == 0.0) actualDirection = Direction::Negative;
                    else if (startValue < 0.0 && endValue > 0.0) actualDirection = Direction::Positive;
                    else actualDirection = Direction::Negative;
                }

                const double eventTime = FindZero(0.0, remaining, actualDirection,
                    evt.condition,
                    [&](double x) { return integ.step(system, t, s, x); }
                );

                if (eventTime < nextDependent)
                {
                    nextDependent = eventTime;
                    dependentIndex = i;
                }
            }
        }

        double nextCondition = remaining;
        std::size_t conditionIndex = conditions.size();
        for (std::size_t i = 0; i < conditions.size(); ++i)
        {
            auto& evt = conditions[i];
            if (evt.triggersThisStep >= evt.maxTriggersPerStep)
            {
                continue;
            }

            const double startValue = evt.condition(s);
            if (startValue < 0.0)
            {
                nextCondition = 0.0;
                conditionIndex = i;
                break;
            }

            const double endValue = evt.condition(endState);
            if (endValue < 0.0)
            {
                const double eventTime = FindZero(0.0, remaining, Direction::Negative,
                    evt.condition,
                    [&](double x) { return integ.step(system, t, s, x); }
                );
                if (eventTime < nextCondition)
                {
                    nextCondition = eventTime;
                    conditionIndex = i;
                }
            }
        }

        const bool independentWins = nextIndependent <= nextDependent && nextIndependent <= nextCondition;
        const bool dependentWins = !independentWins && nextDependent <= nextCondition;

        if (independentWins)
        {
            if (nextIndependent > 0.0)
            {
                s = stepRemaining(nextIndependent);
                t += nextIndependent;
                remaining -= nextIndependent;
            }

            if (!independent.empty() && independent.front().value == t)
            {
                auto next = independent.front();
                next.effect(s, d);
                independent.erase(independent.begin());
            }
            continue;
        }

        if (dependentWins && dependentIndex != dependent.size())
        {
            if (nextDependent > 0.0)
            {
                s = stepRemaining(nextDependent);
                t += nextDependent;
                remaining -= nextDependent;
            }

            auto& event = dependent[dependentIndex];
            ++event.triggersThisStep;
            event.effect(s);
            if (event.destroyAfter)
            {
                dependent.erase(dependent.begin() + static_cast<std::ptrdiff_t>(dependentIndex));
            }
            continue;
        }

        if (conditionIndex != conditions.size())
        {
            if (nextCondition > 0.0)
            {
                s = stepRemaining(nextCondition);
                t += nextCondition;
                remaining -= nextCondition;
            }

            auto& event = conditions[conditionIndex];
            ++event.triggersThisStep;
            event.effect(s);
            if (event.destroyAfter)
            {
                conditions.erase(conditions.begin() + static_cast<std::ptrdiff_t>(conditionIndex));
            }
            continue;
        }

        s = endState;
        t += remaining;
        break;
    }
}